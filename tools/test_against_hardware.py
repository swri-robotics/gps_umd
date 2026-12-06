#!/usr/bin/env python3
# Copyright (c) 2026, Southwest Research Institute® (SwRI®)
#
# Redistribution and use in source and binary forms, with or without
# modification, are permitted provided that the following conditions are met:
#     * Redistributions of source code must retain the above copyright
#       notice, this list of conditions and the following disclaimer.
#     * Redistributions in binary form must reproduce the above copyright
#       notice, this list of conditions and the following disclaimer in the
#       documentation and/or other materials provided with the distribution.
#     * Neither the name of the Southwest Research Institute® (SwRI®) nor the
#       names of its contributors may be used to endorse or promote products
#       derived from this software without specific prior written permission.
#
# THIS SOFTWARE IS PROVIDED BY THE COPYRIGHT HOLDERS AND CONTRIBUTORS "AS IS"
# AND ANY EXPRESS OR IMPLIED WARRANTIES, INCLUDING, BUT NOT LIMITED TO, THE
# IMPLIED WARRANTIES OF MERCHANTABILITY AND FITNESS FOR A PARTICULAR PURPOSE
# ARE DISCLAIMED. IN NO EVENT SHALL THE COPYRIGHT HOLDER OR CONTRIBUTORS BE LIABLE FOR ANY
# DIRECT, INDIRECT, INCIDENTAL, SPECIAL, EXEMPLARY, OR CONSEQUENTIAL DAMAGES
# (INCLUDING, BUT NOT LIMITED TO, PROCUREMENT OF SUBSTITUTE GOODS OR SERVICES;
# LOSS OF USE, DATA, OR PROFITS; OR BUSINESS INTERRUPTION) HOWEVER CAUSED AND
# ON ANY THEORY OF LIABILITY, WHETHER IN CONTRACT, STRICT LIABILITY, OR TORT
# (INCLUDING NEGLIGENCE OR OTHERWISE) ARISING IN ANY WAY OUT OF THE USE OF THIS
# SOFTWARE, EVEN IF ADVISED OF THE POSSIBILITY OF SUCH DAMAGE.

r"""
Run gpsd_client against a live GPS receiver through every cached GPSd build.

The other multi-version tests stop short of real hardware: the gtests hand
libgps JSON, and the gpsfake suite replays short recorded logs. Neither sends
the volume of data a modern multi-band receiver does, and a libgps bug that
only shows under that load passes both -- GPSd 3.28 dropping buffered data
whenever its receive buffer filled exactly is the case that motivated this
script (docs/gpsd-quirks.md).

For each GPSd version this script:

  1. starts that version's own daemon, read-only, on the receiver;
  2. runs the gpsd_client built against that version's libgps, on a ROS domain
     of its own;
  3. waits for a fix, captures /fix, /extended_fix, /gpsd_raw and /gpsd_json
     for a window, and
  4. checks the node's output against GPSd's own JSON from the same window.

There is no recorded ground truth for a live receiver, so GPSd's reports are
the ground truth: every published position and altitude must be one GPSd
reported, every satellite count one GPSd reported, and the raw topic must carry
the GPSDRaw<MAJOR>v<MINOR> for that version's API pair.

Prerequisites
-------------

Full GPSd builds -- daemon included -- and a gpsd_client built against each,
which is what tools/test_against_gpsd.sh leaves behind with GPSD_FULL_BUILD::

    GPSD_FULL_BUILD=1 src/gps_umd/tools/test_against_gpsd.sh 3.27.5 3.28

Then, with the receiver attached and no other GPSd using it::

    source /opt/ros/<distro>/setup.bash
    source .gpsd_versions/msgs/install/setup.bash
    src/gps_umd/tools/test_against_hardware.py --device /dev/ttyACM0

With no versions named, every version with a full build is tested, in API
order. Name some to test only those.

The daemon always runs read-only (gpsd -b). GPSd otherwise reconfigures the
receiver -- on a u-blox ZED-F9P reached through a udev alias, it moves UART1 to
9600 baud, and the F9P then drops its large satellite messages on every port,
so every later run sees an unhealthy receiver. A test should not change the
hardware it tests.

Per-version daemon and node logs, and a results.json covering the whole run,
are written under --out.
"""

import argparse
import importlib
import json
import math
import os
import re
import socket
import subprocess
import sys
import time

TOPICS = ('/fix', '/extended_fix', '/gpsd_raw', '/gpsd_json')

# Seconds trimmed from each end of the capture window before comparing. A
# message published just inside the window can come from a report GPSd sent
# just before it, which the JSON capture never saw.
EDGE = 2.0

# Pause between versions, so one daemon has released the device before the
# next opens it.
SETTLE = 2.0

_HERE = os.path.dirname(os.path.abspath(__file__))
# <workspace>/src/<repo>/tools/this_file -> <workspace>, as test_against_gpsd.sh
_WORKSPACE = os.path.dirname(os.path.dirname(os.path.dirname(_HERE)))


def api_pair(prefix):
    """Return the (major, minor) libgps API pair a GPSd install declares."""
    with open(os.path.join(prefix, 'include', 'gps.h')) as handle:
        text = handle.read()
    major = re.search(r'#define\s+GPSD_API_MAJOR_VERSION\s+(\d+)', text).group(1)
    minor = re.search(r'#define\s+GPSD_API_MINOR_VERSION\s+(\d+)', text).group(1)
    return int(major), int(minor)


def cached_versions(cache):
    """Every version with both a full GPSd build and a gpsd_client built against it."""
    found = []
    install = os.path.join(cache, 'install')
    for name in os.listdir(install) if os.path.isdir(install) else ():
        if not name.endswith('-full'):
            continue
        ver = name[:-len('-full')]
        prefix = os.path.join(install, name)
        if (os.path.isfile(os.path.join(prefix, 'include', 'gps.h')) and
                os.path.isdir(os.path.join(cache, 'colcon', ver, 'install'))):
            found.append((api_pair(prefix), ver))
    return [ver for _, ver in sorted(found)]


def free_port():
    with socket.socket() as sock:
        sock.bind(('127.0.0.1', 0))
        return sock.getsockname()[1]


def wait_for_port(port, seconds):
    deadline = time.time() + seconds
    while time.time() < deadline:
        try:
            with socket.create_connection(('127.0.0.1', port), timeout=1):
                return True
        except OSError:
            time.sleep(0.2)
    return False


def stop_process(proc):
    if proc is None or proc.poll() is not None:
        return
    try:
        os.killpg(os.getpgid(proc.pid), 15)
        proc.wait(timeout=15)
    except (OSError, subprocess.TimeoutExpired):
        try:
            os.killpg(os.getpgid(proc.pid), 9)
        except OSError:
            pass


def rounded_position(value):
    # 6 places is ~10 cm: catches a swapped lat/lon or a unit error, not
    # disagreements in GPSd's arithmetic. Same rule as the gpsfake suite.
    return round(value, 6)


def rounded_altitude(value):
    return round(value, 3)  # GPSd prints altitudes to 3 decimals


class VersionRun:
    """One GPSd version: its daemon, a gpsd_client built against it, and the capture."""

    def __init__(self, args, ver, domain):
        self.args = args
        self.ver = ver
        self.domain = domain
        self.prefix = os.path.join(args.cache, 'install', f'{ver}-full')
        self.install = os.path.join(args.cache, 'colcon', ver, 'install')
        self.pair = None
        self.port = free_port()
        self.gpsd = None
        self.node = None
        self.messages = {topic: [] for topic in TOPICS}  # (arrival time, msg)
        self.types = {}
        self.first_fix_after = None
        self.window = (0.0, 0.0)
        self.stats = {}
        self.problems = []
        self.notes = []
        self.unhealthy = False
        self.logdir = os.path.join(args.out, ver)
        os.makedirs(self.logdir, exist_ok=True)

    # -- processes ---------------------------------------------------------

    def env(self):
        env = os.environ.copy()
        env['ROS_DOMAIN_ID'] = str(self.domain)
        env['LD_LIBRARY_PATH'] = (os.path.join(self.prefix, 'lib') + os.pathsep +
                                  env.get('LD_LIBRARY_PATH', ''))
        return env

    def start(self):
        daemon = os.path.join(self.prefix, 'sbin', 'gpsd')
        if not os.access(daemon, os.X_OK):
            raise RuntimeError(f'no daemon at {daemon}; build it with GPSD_FULL_BUILD=1 '
                               'tools/test_against_gpsd.sh')
        if not os.path.isdir(self.install):
            raise RuntimeError(f'no gpsd_client build at {self.install}')
        self.pair = api_pair(self.prefix)

        # -N foreground, -n poll without waiting for a client, -b read-only.
        self.gpsd = subprocess.Popen(
            [daemon, '-N', '-n', '-b', '-S', str(self.port), self.args.device],
            env=self.env(), stdout=open(os.path.join(self.logdir, 'gpsd.log'), 'w'),
            stderr=subprocess.STDOUT, start_new_session=True)
        if not wait_for_port(self.port, 30):
            raise RuntimeError(f'GPSd {self.ver} never listened on port {self.port}')

        params = ['-p', 'host:=127.0.0.1', '-p', f'port:={self.port}',
                  '-p', 'publish_gpsd_raw:=true', '-p', 'publish_gpsd_json:=true',
                  # Off by default on Rolling, where GNSSFix replaces it.
                  '-p', 'publish_extended_fix:=true',
                  '-p', 'publish_rate:=10', '-p', 'frame_id:=gps',
                  '-p', 'use_gps_time:=false', '-p', 'check_fix_by_variance:=false',
                  '-p', 'override_augmentation_source:=false']
        # Source this version's install in a child shell, so its gpsd_client
        # (and only its) is the one ros2 component standalone finds.
        command = ('. "$GPSD_CLIENT_INSTALL/setup.bash" && exec ros2 component standalone '
                   'gpsd_client gpsd_client::GPSDClientComponent ' + ' '.join(params))
        env = self.env()
        env['GPSD_CLIENT_INSTALL'] = self.install
        self.node = subprocess.Popen(
            ['bash', '-c', command], env=env,
            stdout=open(os.path.join(self.logdir, 'node.log'), 'w'),
            stderr=subprocess.STDOUT, start_new_session=True)

    def stop(self):
        stop_process(self.node)
        stop_process(self.gpsd)

    # -- capture -----------------------------------------------------------

    def record(self, topic, msg):
        self.messages[topic].append((time.time(), msg))

    def capture(self):
        """Wait for a fix, then record every topic for --seconds."""
        import rclpy
        from rclpy.executors import SingleThreadedExecutor
        from rclpy.node import Node

        # A context per version, on the version's own domain: nothing from a
        # previous version's node can linger in this one's graph.
        context = rclpy.Context()
        rclpy.init(context=context, domain_id=self.domain)
        executor = SingleThreadedExecutor(context=context)
        listener = Node('gpsd_hardware_listener', context=context)
        executor.add_node(listener)
        try:
            subscriptions = {}
            start = time.time()
            capture_end = None
            while True:
                now = time.time()
                if capture_end is None:
                    if any(m.status.status >= 0 for _, m in self.messages['/fix']):
                        # The fix starts the window; discard what came before.
                        self.first_fix_after = now - start
                        self.messages = {topic: [] for topic in TOPICS}
                        capture_end = now + self.args.seconds
                        self.window = (now, capture_end)
                    elif now > start + self.args.fix_timeout:
                        break
                elif now > capture_end:
                    break
                # The raw topic's type is discovered, not assumed: which
                # GPSDRaw<M>v<m> the node advertises is itself under test.
                for name, types in listener.get_topic_names_and_types():
                    if name not in TOPICS or name in subscriptions:
                        continue
                    self.types[name] = types[0]
                    package, _, message = types[0].split('/')
                    cls = getattr(importlib.import_module(package + '.msg'), message, None)
                    if cls is None:
                        raise RuntimeError(f'{types[0]} is not importable here; is the '
                                           "cache's gps_msgs install out of date?")
                    subscriptions[name] = listener.create_subscription(
                        cls, name, lambda m, topic=name: self.record(topic, m), 50)
                executor.spin_once(timeout_sec=0.1)
        finally:
            executor.remove_node(listener)
            listener.destroy_node()
            executor.shutdown()
            rclpy.shutdown(context=context)

    # -- checks ------------------------------------------------------------

    def inner(self, topic):
        """Messages on a topic, less the window's edges."""
        low, high = self.window
        return [m for t, m in self.messages[topic] if low + EDGE <= t <= high - EDGE]

    def check(self):
        if self.first_fix_after is None:
            self.problems.append(f'no fix on /fix within {self.args.fix_timeout:.0f} s')
            return

        for topic in TOPICS:
            if not self.messages[topic]:
                self.problems.append(f'nothing published on {topic}')

        want = f'gps_msgs/msg/GPSDRaw{self.pair[0]}v{self.pair[1]}'
        if self.types.get('/gpsd_raw') != want:
            self.problems.append(f'/gpsd_raw is {self.types.get("/gpsd_raw")}, want {want}')

        reports, broken = [], []
        for _, msg in self.messages['/gpsd_json']:
            try:
                reports.append(json.loads(msg.json))
            except ValueError:
                broken.append(msg.json)
        if broken:
            # Lines that are not whole JSON objects: libgps lost data between
            # reports (see the GPSd 3.28 entry in docs/gpsd-quirks.md).
            examples = '; '.join(repr(line[:50]) for line in broken[:3])
            self.problems.append(
                f'/gpsd_json: {len(broken)} of {len(self.messages["/gpsd_json"])} lines '
                f'are not whole JSON reports, e.g. {examples}')

        tpv = [r for r in reports if r.get('class') == 'TPV']
        sky = [r for r in reports if r.get('class') == 'SKY']
        full_sky = [r for r in sky if r.get('satellites')]
        self.stats = {
            'tpv': len(tpv), 'sky': len(sky), 'sky_with_satellites': len(full_sky),
            'fix': len(self.messages['/fix']),
            'extended_fix': len(self.messages['/extended_fix']),
            'raw': len(self.messages['/gpsd_raw']),
            'json': len(self.messages['/gpsd_json']),
        }

        # A receiver sending no satellite lists at all is a receiver problem,
        # not a GPSd or gpsd_client one: stop rather than fail every version.
        # Unless lines arrived broken: then libgps lost the lists on the way
        # (GPSd 3.28 can lose every one from a ZED-F9P), so the receiver is fine
        # and later versions are still worth testing.
        if sky and not full_sky:
            if not broken:
                self.problems.append('receiver sent no satellite lists (every SKY was DOP-only); '
                                     'check its configuration before testing further')
                self.unhealthy = True
                return
            self.problems.append('no SKY report arrived whole with its satellite list; '
                                 'libgps lost them with the broken lines above')

        self.check_positions(tpv)
        self.check_satellites(full_sky)

    def check_positions(self, tpv):
        truth = {(rounded_position(r['lat']), rounded_position(r['lon']))
                 for r in tpv if 'lat' in r and 'lon' in r}
        for topic in ('/fix', '/extended_fix'):
            seen = {(rounded_position(m.latitude), rounded_position(m.longitude))
                    for m in self.inner(topic) if not math.isnan(m.latitude)}
            if not seen:
                self.problems.append(f'{topic}: no position in the window')
            elif seen - truth:
                self.problems.append(
                    f'{topic}: {len(seen - truth)} of {len(seen)} positions are not in any TPV')

        # NavSatFix and GPSFix altitudes are against the ellipsoid: altHAE.
        hae = {rounded_altitude(r['altHAE']) for r in tpv if 'altHAE' in r}
        if not hae:
            self.notes.append('no TPV carried altHAE; altitudes not checked')
            return
        for topic in ('/fix', '/extended_fix'):
            seen = {rounded_altitude(m.altitude) for m in self.inner(topic)
                    if not math.isnan(m.altitude)}
            if seen - hae:
                self.problems.append(
                    f'{topic}: {len(seen - hae)} altitudes are not a TPV altHAE')

    def check_satellites(self, full_sky):
        counts = {len(r['satellites']) for r in full_sky} | {0}
        raws = self.inner('/gpsd_raw')
        mismatched = [m for m in raws if len(m.skyview_prn) != m.satellites_visible]
        if mismatched:
            self.problems.append(
                f'/gpsd_raw: {len(mismatched)} messages whose skyview length is not the count')
        stray = {m.satellites_visible for m in raws} - counts
        if stray:
            self.problems.append(
                f'/gpsd_raw: satellite counts GPSd never reported: {sorted(stray)}')

        # DOP-only SKY reports must not empty extended_fix's satellite list.
        extended = self.inner('/extended_fix')
        empty = [m for m in extended if m.status.satellites_visible == 0]
        if full_sky and empty:
            self.problems.append(
                f'/extended_fix: {len(empty)} of {len(extended)} messages have no satellites')
        mismatched = [m for m in extended
                      if len(m.status.satellite_visible_prn) != m.status.satellites_visible]
        if mismatched:
            self.problems.append(
                f'/extended_fix: {len(mismatched)} messages whose PRN list is not the count')

        self.stats['satellites'] = max((m.status.satellites_visible for m in extended),
                                       default=0)
        self.stats['gpsd_satellites'] = max(counts)
        fixes = self.inner('/fix')
        fixed = [m for m in fixes if m.status.status >= 0]
        self.stats['fixed_percent'] = round(100 * len(fixed) / max(1, len(fixes)))


def summary_row(result):
    api = '.'.join(map(str, result['api'])) if result['api'] else '?'
    stats = result['stats']
    satellites = f'{stats.get("satellites", "-")}/{stats.get("gpsd_satellites", "-")}'
    first_fix = result['first_fix_s']
    first_fix = f'{first_fix:.1f}' if first_fix is not None else '-'
    return (f'{result["version"]:12} {api:6} {result["verdict"]:7} {first_fix:>6} '
            f'{satellites:>9} {stats.get("fixed_percent", "-"):>6}')


def main(argv=None):
    parser = argparse.ArgumentParser(
        description=__doc__.strip().split('\n')[0],
        formatter_class=argparse.RawDescriptionHelpFormatter)
    parser.add_argument('versions', nargs='*',
                        help='GPSd versions to test (default: every full build in the cache)')
    parser.add_argument('--device', required=True,
                        help='the receiver, e.g. /dev/ttyACM0')
    parser.add_argument('--cache', default=os.environ.get(
        'GPSD_TEST_CACHE', os.path.join(_WORKSPACE, '.gpsd_versions')),
        help='the tools/test_against_gpsd.sh cache (default: %(default)s)')
    parser.add_argument('--seconds', type=float, default=30.0,
                        help='capture window after the first fix (default: %(default)s)')
    parser.add_argument('--fix-timeout', type=float, default=90.0,
                        help='how long to wait for a fix (default: %(default)s)')
    parser.add_argument('--domain-base', type=int, default=60,
                        help='ROS domain of the first version; each next one adds 1 '
                             '(default: %(default)s)')
    parser.add_argument('--out', default=None,
                        help='where logs and results.json go (default: <cache>/hardware)')
    args = parser.parse_args(argv)
    args.out = args.out or os.path.join(args.cache, 'hardware')

    # The gps_msgs this listener imports must be the cache's, which carries
    # every GPSDRaw<M>v<m>. A distro-installed gps_msgs imports fine but can
    # predate GPSDJson and the newer raw types.
    msgs_setup = os.path.join(args.cache, 'msgs', 'install', 'setup.bash')
    try:
        import rclpy  # noqa: F401
        import gps_msgs.msg
    except ImportError as exc:
        parser.error(f'{exc}. Source your ROS 2 setup and {msgs_setup} first.')
    if not hasattr(gps_msgs.msg, 'GPSDJson'):
        parser.error(f'the gps_msgs at {os.path.dirname(gps_msgs.__file__)} has no GPSDJson; '
                     f'source {msgs_setup} after your ROS 2 setup.')
    if not os.path.exists(args.device):
        parser.error(f'no device at {args.device}')
    versions = args.versions or cached_versions(args.cache)
    if not versions:
        parser.error(f'no full GPSd builds in {args.cache}; run '
                     'GPSD_FULL_BUILD=1 tools/test_against_gpsd.sh first')
    os.makedirs(args.out, exist_ok=True)

    results = []
    for index, ver in enumerate(versions):
        run = VersionRun(args, ver, args.domain_base + index)
        print(f'=== GPSd {ver}', flush=True)
        harness_failed = False
        try:
            run.start()
            run.capture()
        except RuntimeError as exc:
            run.problems.append(str(exc))
            harness_failed = True
        finally:
            run.stop()
        if not harness_failed:
            run.check()
        verdict = 'FAIL' if run.problems else 'PASS'
        print(f'GPSd {ver}: {verdict} {run.stats}', flush=True)
        for problem in run.problems:
            print(f'  - {problem}', flush=True)
        for note in run.notes:
            print(f'  . {note}', flush=True)
        results.append({'version': ver, 'api': run.pair, 'verdict': verdict,
                        'first_fix_s': run.first_fix_after, 'stats': run.stats,
                        'problems': run.problems, 'notes': run.notes})
        with open(os.path.join(args.out, 'results.json'), 'w') as handle:
            json.dump(results, handle, indent=2)
        if run.unhealthy:
            print('!! stopping: the receiver is not sending satellite data', flush=True)
            break
        time.sleep(SETTLE)

    print('\n=== Summary')
    print(f'{"GPSD":12} {"API":6} {"RESULT":7} {"FIX s":>6} {"SATS":>9} {"FIXED%":>6}')
    for result in results:
        print(summary_row(result))
    print(f'\nLogs and results.json: {args.out}')
    return 0 if all(r['verdict'] == 'PASS' for r in results) else 1


if __name__ == '__main__':
    sys.exit(main())
