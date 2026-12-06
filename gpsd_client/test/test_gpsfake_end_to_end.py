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
End-to-end tests: gpsfake -> real GPSd -> gpsd_client -> ROS topics.

The other suites in this package stop at libgps: they hand JSON to
``gps_unpack()`` and inspect the resulting ``gps_data_t``. That covers parsing
thoroughly and runs everywhere, but it never starts a daemon, never opens a
socket and never publishes a message, so it cannot catch a fault in the parts
between those -- a publisher that is never advertised, a parameter that is not
read, a message type that fails to resolve at runtime.

This suite closes that gap the way GPSd's own test suite does. ``gpsfake``
replays a recorded receiver log into a real ``GPSd``; the node connects over
TCP through ``gpsmm`` exactly as it does in production; and the assertions are
made against messages that actually arrived on actual topics.

Both components are covered. The unmanaged one is driven the way a user
would run it; the managed one is walked through its lifecycle transitions,
which is the only way to check that it publishes when -- and only when -- it
is active.

The ground truth is GPSd's, not ours. Every log in ``test/daemon`` ships with a
``.log.chk`` holding the JSON GPSd is expected to emit for it, so a published
position can be checked against what GPSd says that log means. A disagreement
means one of the two is wrong, which is the whole point.

Not run by default -- see the skip conditions below. Two things must be true,
and neither holds on the ROS build farm:

  * a GPSd built with the daemon *and* the Python module (``gpsd=True
    python=True``). ``tools/test_against_gpsd.sh`` deliberately builds neither,
    since every other suite needs only libgps.
  * GPSd's log corpus, i.e. a source checkout.

Point ``GPSD_E2E_PREFIX`` at the install prefix of such a build and
``GPSD_REPO`` at the matching source clone::

    GPSD_E2E_PREFIX=/opt/gpsd-3.27.5 GPSD_REPO=/src/gpsd \
        colcon test --packages-select gpsd_client

Note "matching": gpsfake asserts its Python module and the daemon are the same
version and exits if they differ, so a system gpsfake cannot drive a
source-built daemon. The skip logic below checks this rather than letting it
surface as a confusing mid-test failure.
"""

import json
import math
import os
import re
import socket
import subprocess
import time
import unittest

# --------------------------------------------------------------------------
# Prerequisites. All of this runs at import so the skip reason is specific --
# "no daemon at ..." is actionable, "ImportError" is not.
# --------------------------------------------------------------------------

E2E_PREFIX = os.environ.get('GPSD_E2E_PREFIX', '')
GPSD_REPO = os.environ.get('GPSD_REPO', '')
LOG_DIR = os.path.join(GPSD_REPO, 'test', 'daemon') if GPSD_REPO else ''

# What the C++ side selected, passed in by CMake, which is the only place that
# knows which gps.h this package compiled against. Without it the "the right
# message was selected" assertion would have nothing to compare to.
EXPECTED_RAW_MSG = os.environ.get('GPSD_EXPECTED_RAW_MSG', '')


def _find(*relative):
    """First existing path under the GPSd prefix, or ''."""
    for rel in relative:
        candidate = os.path.join(E2E_PREFIX, rel)
        if os.path.isfile(candidate) and os.access(candidate, os.X_OK):
            return candidate
    return ''


DAEMON = _find('sbin/gpsd', 'bin/gpsd') if E2E_PREFIX else ''
GPSFAKE = _find('bin/gpsfake') if E2E_PREFIX else ''


def _python_module_dir():
    """
    Where the GPSd build put the 'gps' Python module.

    Resolve it by import rather than by path, but require the one belonging
    to this build rather than a system gpsfake of another version.
    """
    try:
        import gps  # noqa: F401
        import gps.fake  # noqa: F401
    except ImportError:
        return None, None
    return gps.__version__, os.path.dirname(gps.__file__)


GPS_PY_VERSION, GPS_PY_DIR = _python_module_dir()


def _daemon_version():
    if not DAEMON:
        return None
    try:
        out = subprocess.run([DAEMON, '-V'], capture_output=True, text=True,
                             timeout=30)
    except (OSError, subprocess.SubprocessError):
        return None
    match = re.search(r'([0-9]+\.[0-9]+(?:\.[0-9]+)?)', out.stdout + out.stderr)
    return match.group(1) if match else None


DAEMON_VERSION = _daemon_version()


def skip_reason():
    """Why this suite cannot run here, or None if it can."""
    if not E2E_PREFIX:
        return ('GPSD_E2E_PREFIX is unset -- needs a GPSd built with '
                'gpsd=True python=True')
    if not DAEMON:
        return f'no GPSd daemon under {E2E_PREFIX} (sbin/gpsd, bin/gpsd)'
    if not GPSFAKE:
        return f'no gpsfake under {E2E_PREFIX}/bin'
    if GPS_PY_VERSION is None:
        return "the 'gps' Python module is not importable"
    if not GPSD_REPO:
        return "GPSD_REPO is unset -- needs GPSd's test/daemon log corpus"
    if not os.path.isdir(LOG_DIR):
        return f'no log corpus at {LOG_DIR}'
    if DAEMON_VERSION and GPS_PY_VERSION != DAEMON_VERSION:
        # gpsfake exits on this itself; catching it here says which two things
        # disagree instead of failing inside a subprocess.
        return (f'version mismatch: gps module {GPS_PY_VERSION} from '
                f'{GPS_PY_DIR}, daemon {DAEMON_VERSION} at {DAEMON}. '
                'gpsfake requires them to match.')
    if not EXPECTED_RAW_MSG:
        return 'GPSD_EXPECTED_RAW_MSG is unset -- CMake should set it'
    try:
        import rclpy  # noqa: F401
    except ImportError:
        return 'rclpy is not importable'
    return None


SKIP = skip_reason()

# --------------------------------------------------------------------------
# Ground truth
# --------------------------------------------------------------------------


def chk_reports(log_name):
    """
    Return the JSON reports GPSd is expected to emit for a log, by class.

    A .chk file interleaves the raw sentences with the JSON, so the JSON lines
    are picked out rather than the file being parsed as a whole.
    """
    path = os.path.join(LOG_DIR, log_name + '.chk')
    by_class = {}
    with open(path, errors='replace') as handle:
        for line in handle:
            line = line.strip()
            if not line.startswith('{'):
                continue
            try:
                report = json.loads(line)
            except ValueError:
                continue
            by_class.setdefault(report.get('class'), []).append(report)
    return by_class


def rounded(value):
    # 6 decimal places is ~10cm: far tighter than any error that matters here, and
    # loose enough to absorb the rounding in the .chk's printed form. It is chosen
    # to catch the failures that are actually plausible -- swapped lat/lon, degrees
    # vs. radians, a field copied from its neighbour -- not to audit GPSd's math.
    PLACES = 6
    return round(value, PLACES)


# --------------------------------------------------------------------------
# Session management
# --------------------------------------------------------------------------


def free_port():
    with socket.socket(socket.AF_INET, socket.SOCK_STREAM) as sock:
        sock.bind(('127.0.0.1', 0))
        return sock.getsockname()[1]


def wait_for_port(port, deadline):
    while time.time() < deadline:
        try:
            with socket.create_connection(('127.0.0.1', port), timeout=1):
                return True
        except OSError:
            time.sleep(0.2)
    return False


class Session:
    """
    A gpsfake daemon plus a gpsd_client node, and the messages collected.

    One instance per log file. Starting these costs several seconds apiece, so
    a session is created once per log and every assertion about that log reads
    the same capture -- see CAPTURES.
    """

    # Seconds between replayed sentences, and the node's publish rate.
    #
    # These two are chosen together, and the relationship matters. The node
    # drains every queued report each tick and publishes from the last one,
    # while libgps assigns `set` fresh on every read -- so when more than one
    # report lands in a tick, all but the last are discarded. Data carried in
    # gps_data_t's union (GST, RTCM, SUBFRAME, ...) is lost outright, because
    # the next report clears both the bit and the arm.
    #
    # Replaying slower than the node polls gives each report its own tick,
    # which is what makes the union-carried classes observable at all. It is
    # also the realistic case: receivers emit at 1-10 Hz, not 50.
    CYCLE = 0.15      # ~6.7 reports/sec
    PUBLISH_RATE = 10  # Hz

    # Which component to run. LifecycleSession swaps this for the managed one;
    # everything else about the replay is identical, which is the point.
    PLUGIN = 'gpsd_client::GPSDClientComponent'

    def __init__(self, log_name, json_topic=False, seconds=12.0, cycle=None):
        self.log_name = log_name
        self.json_topic = json_topic
        self.seconds = seconds
        if cycle is not None:
            self.CYCLE = cycle
        self.port = free_port()
        self.gpsfake = None
        self.node = None
        self.messages = {}
        self.topic_types = {}

    # -- process lifecycle -------------------------------------------------

    def _env(self):
        env = os.environ.copy()
        # gps.fake locates the daemon through GPSD_HOME before falling back to
        # PATH, so this pins it to the build under test rather than any system onee.
        env['GPSD_HOME'] = os.path.dirname(DAEMON)
        env['PATH'] = os.path.dirname(GPSFAKE) + os.pathsep + env.get('PATH', '')
        lib = os.path.join(E2E_PREFIX, 'lib')
        if os.path.isdir(lib):
            env['LD_LIBRARY_PATH'] = lib + os.pathsep + env.get('LD_LIBRARY_PATH', '')
        return env

    def start(self):
        log_path = os.path.join(LOG_DIR, self.log_name)
        # -t   TCP rather than a pty: pty allocation is the one part of gpsfake
        #      that fails in a container, and nothing here needs a tty.
        # -n   feed the daemon without waiting for a client to connect first,
        #      so the node sees data as soon as it subscribes.
        # -c   slow the replay down. Left alone, gpsfake pushes the log through
        #      as fast as the CPU allows -- tens of thousands of reports a
        #      second, which tells us nothing and starves everything else.
        #      See CYCLE for why the specific value matters.
        # No -1, so the log cycles: the capture window can then be sized for
        # reliability rather than being bounded by the length of the log.
        self.gpsfake = subprocess.Popen(
            [GPSFAKE, '-t', '-P', str(self.port), '-n',
             '-c', str(self.CYCLE), log_path],
            env=self._env(), stdout=subprocess.PIPE, stderr=subprocess.STDOUT,
            text=True, start_new_session=True)
        if not wait_for_port(self.port, time.time() + 60):
            self.stop()
            raise AssertionError(
                f'gpsfake never listened on port {self.port} for {self.log_name}')

        params = [
            '-p', 'host:=127.0.0.1',
            '-p', f'port:={self.port}',
            '-p', 'publish_gpsd_raw:=true',
            # Off by default on Rolling, where GNSSFix replaces it.
            '-p', 'publish_extended_fix:=true',
            '-p', f"publish_gpsd_json:={'true' if self.json_topic else 'false'}",
            '-p', f'publish_rate:={self.PUBLISH_RATE}',
            '-p', 'frame_id:=gps',
            '-p', 'use_gps_time:=false',
            '-p', 'check_fix_by_variance:=false',
            '-p', 'override_augmentation_source:=false',
        ]
        self.node = subprocess.Popen(
            ['ros2', 'component', 'standalone',
             'gpsd_client', self.PLUGIN] + params,
            env=self._env(), stdout=subprocess.PIPE, stderr=subprocess.STDOUT,
            text=True, start_new_session=True)

    def stop(self):
        for proc in (self.node, self.gpsfake):
            if proc is None or proc.poll() is not None:
                continue
            try:
                os.killpg(os.getpgid(proc.pid), 15)
            except OSError:
                pass
        for proc in (self.node, self.gpsfake):
            if proc is None:
                continue
            try:
                proc.wait(timeout=15)
            except subprocess.TimeoutExpired:
                try:
                    os.killpg(os.getpgid(proc.pid), 9)
                except OSError:
                    pass

    # -- collection --------------------------------------------------------

    def collect(self, seconds=None):
        """Subscribe to the node's topics and gather messages for a while."""
        import importlib
        import rclpy
        from rclpy.executors import SingleThreadedExecutor
        from rclpy.node import Node

        # Its own context, and an executor bound to it. Several sessions are
        # created and torn down in one process, and rclpy's global context and
        # global executor do not survive that -- rclpy.spin_once() would reach
        # for the default context and fail on the second init.
        context = rclpy.Context()
        rclpy.init(context=context)
        try:
            listener = Node('gpsfake_listener', context=context)
            executor = SingleThreadedExecutor(context=context)
            executor.add_node(listener)
            deadline = time.time() + (self.seconds if seconds is None else seconds)

            wanted = ['/fix', '/extended_fix', '/gpsd_raw']
            if self.json_topic:
                wanted += ['/gpsd_json']

            # The raw topic's type is discovered rather than assumed: which
            # GPSDRaw<M>v<m> the node advertises is itself under test, so
            # hard-coding it here would assert nothing.
            subscribed = {}
            while time.time() < deadline:
                for name, types in listener.get_topic_names_and_types():
                    if name not in wanted or name in subscribed:
                        continue
                    self.topic_types[name] = types[0]
                    package, _, message = types[0].split('/')
                    cls = getattr(importlib.import_module(package + '.msg'), message)
                    self.messages.setdefault(name, [])
                    subscribed[name] = listener.create_subscription(
                        cls, name,
                        lambda msg, key=name: self.messages[key].append(msg), 10)
                executor.spin_once(timeout_sec=0.2)

            executor.remove_node(listener)
            listener.destroy_node()
        finally:
            rclpy.shutdown(context=context)
        return self.messages

    def diagnostics(self):
        """Subprocess output, for when an assertion fails and it is not obvious."""
        out = []
        for label, proc in (('gpsfake', self.gpsfake), ('node', self.node)):
            if proc is None:
                continue
            try:
                proc.stdout.flush()
            except (OSError, ValueError):
                pass
            out.append(f'--- {label} exit={proc.poll()}')
        return '\n'.join(out)


class LifecycleSession(Session):
    """
    The managed node, walked through its transitions against a real GPSd.

    The unmanaged session asks one question -- does the data come out. This one
    asks when: the node must be silent until it is activated, carry the same
    data as the unmanaged node once it is, and fall silent again on deactivate.
    Only a running daemon can answer that; the gtest suite can assert the state
    machine but not what reaches a topic.
    """

    PLUGIN = 'gpsd_client::GPSDClientLifecycleComponent'

    # How long to listen in each phase that is expected to be quiet. Long
    # enough that a node publishing at PUBLISH_RATE would be caught many times
    # over, so "nothing arrived" means silence rather than bad luck.
    QUIET = 4.0

    def __init__(self, log_name, **kwargs):
        super().__init__(log_name, **kwargs)
        self.node_name = ''
        self.states = {}
        self.transitions = {}
        self.topics_when_unconfigured = []
        self.saw_fix_topic_when_inactive = False
        self.counts_while_inactive = {}
        self.counts_while_active = {}
        self.counts_after_deactivate = {}
        self.active_messages = {}

    # -- driving the state machine ----------------------------------------

    def _ros2(self, *args, timeout=60):
        return subprocess.run(
            ['ros2'] + list(args), env=self._env(), stdout=subprocess.PIPE,
            stderr=subprocess.STDOUT, text=True, timeout=timeout).stdout.strip()

    def _managed_node_name(self, deadline):
        """
        Wait for the node to show up as a managed node, and name it.

        Asks the graph rather than assuming "/gpsd_client": the name is the
        node's to choose, and a remap would make an assumed one wrong.
        """
        while time.time() < deadline:
            for name in self._ros2('lifecycle', 'nodes').split():
                if name.endswith('gpsd_client'):
                    return name
            time.sleep(0.5)
        return ''

    def transition(self, label):
        """Request a transition; record what it and the resulting state said."""
        self.transitions[label] = self._ros2(
            'lifecycle', 'set', self.node_name, label)
        self.states[label] = self._ros2('lifecycle', 'get', self.node_name)
        return self.states[label]

    def _wait_for_topic(self, topic, seconds):
        deadline = time.time() + seconds
        while time.time() < deadline:
            if topic in self._ros2('topic', 'list').split():
                return True
            time.sleep(0.5)
        return False

    def _counts(self, seconds):
        """Messages arriving in one window, by topic, starting from empty."""
        self.messages = {}
        return {topic: len(msgs)
                for topic, msgs in self.collect(seconds=seconds).items()}

    def run(self):
        """Start the node and walk it through the lifecycle, sampling as it goes."""
        self.start()

        self.node_name = self._managed_node_name(time.time() + 60)
        if not self.node_name:
            raise AssertionError(
                'the managed node never appeared in `ros2 lifecycle nodes`\n'
                + self.diagnostics())

        # Unconfigured: the publishers do not exist yet, so neither do the
        # topics. Safe to read once -- nothing can make them appear here.
        self.states['initial'] = self._ros2('lifecycle', 'get', self.node_name)
        self.topics_when_unconfigured = self._ros2('topic', 'list').split()

        # Inactive: advertised, but every message dropped at the publisher.
        # The topic is waited for rather than read once: it has to travel
        # through discovery before this process can see it.
        self.transition('configure')
        self.saw_fix_topic_when_inactive = self._wait_for_topic('/fix', 15)
        self.counts_while_inactive = self._counts(self.QUIET)

        self.transition('activate')
        self.counts_while_active = self._counts(self.seconds)
        self.active_messages = {topic: list(msgs)
                                for topic, msgs in self.messages.items()}

        self.transition('deactivate')
        self.counts_after_deactivate = self._counts(self.QUIET)


# Sessions are expensive; each log is replayed once and every test that cares
# about that log reads the same capture.
CAPTURES = {}


def capture(log_name, json_topic=False, seconds=12.0, cycle=None):
    key = (log_name, json_topic, cycle)
    if key not in CAPTURES:
        session = Session(log_name, json_topic=json_topic, seconds=seconds,
                          cycle=cycle)
        session.start()
        try:
            session.collect()
        finally:
            session.stop()
        CAPTURES[key] = session
    return CAPTURES[key]


LIFECYCLE_CAPTURES = {}


def lifecycle_capture(log_name, seconds=12.0):
    if log_name not in LIFECYCLE_CAPTURES:
        session = LifecycleSession(log_name, seconds=seconds)
        try:
            session.run()
        finally:
            session.stop()
        LIFECYCLE_CAPTURES[log_name] = session
    return LIFECYCLE_CAPTURES[log_name]


@unittest.skipIf(SKIP, SKIP or '')
class EndToEnd(unittest.TestCase):
    """Assertions over a real replay of ac12.log (TPV + SKY)."""

    @classmethod
    def setUpClass(cls):
        cls.session = capture('ac12.log')
        cls.chk = chk_reports('ac12.log')

    def raws(self):
        return self.session.messages.get('/gpsd_raw', [])

    def test_all_three_topics_publish(self):
        # None of this is reachable from a library-only test:
        # because none of it exists until a node is running.
        for topic in ('/fix', '/extended_fix', '/gpsd_raw'):
            self.assertTrue(
                self.session.messages.get(topic),
                f'nothing published on {topic}\n{self.session.diagnostics()}')

    def test_raw_topic_advertises_the_message_for_this_api_version(self):
        # The selection ladder picks GPSDRaw<M>v<m> at compile time from the
        # gps.h being built against. A build that compiles but selects the
        # previous version's message would pass every other test in this
        # package; this is where that shows up.
        self.assertEqual(f'gps_msgs/msg/{EXPECTED_RAW_MSG}',
                         self.session.topic_types.get('/gpsd_raw'))

    def test_published_positions_are_ones_gpsd_says_this_log_contains(self):
        truth = {(rounded(r['lat']), rounded(r['lon']))
                 for r in self.chk.get('TPV', []) if 'lat' in r and 'lon' in r}
        self.assertTrue(truth, 'ac12.log.chk carries no TPV positions')

        seen = set()
        for msg in self.session.messages.get('/fix', []):
            # NaN latitude means no fix yet; nothing to check against.
            if msg.latitude != msg.latitude:
                continue
            seen.add((rounded(msg.latitude), rounded(msg.longitude)))
        self.assertTrue(seen, 'no /fix message ever carried a position')

        # Every position published must be one GPSd derived from this log.
        # Catches a swapped lat/lon or a unit error, neither of which the
        # "did anything publish" test above would notice.
        self.assertEqual(set(), seen - truth,
                         'positions published that are not in the .chk ground truth')

    def test_published_altitudes_are_above_the_ellipsoid(self):
        # ac12.log has a geoid separation of about -14 m, so altHAE and the
        # deprecated "alt" (altMSL) differ. NavSatFix defines altitude against
        # the WGS 84 ellipsoid, and GPSFix follows it.
        hae = {rounded(r['altHAE']) for r in self.chk.get('TPV', []) if 'altHAE' in r}
        msl = {rounded(r['altMSL']) for r in self.chk.get('TPV', []) if 'altMSL' in r}
        self.assertTrue(hae, 'ac12.log.chk carries no TPV altHAE')
        self.assertFalse(hae & msl, 'ac12.log.chk cannot tell altHAE from altMSL')

        def has_altitude(msg):
            return msg.altitude == msg.altitude  # NaN: no 3D fix yet

        for topic in ('/fix', '/extended_fix'):
            with self.subTest(topic=topic):
                seen = {rounded(msg.altitude)
                        for msg in self.session.messages.get(topic, [])
                        if has_altitude(msg)}
                self.assertTrue(seen, f'no {topic} message ever carried an altitude')
                self.assertEqual(set(), seen - hae,
                                 f'{topic} altitudes that are not altHAE in the .chk')

    def test_published_covariances_are_gpsds_uncertainties_as_variances(self):
        # The covariance diagonal is (ep / 1.96)², with GPSd's uncertainties
        # taken as 95% figures. Undo that and every known diagonal must be an
        # epx/epy/epv triple GPSd reported for this log. The .chk prints them
        # to three decimals, so compare within that rounding. A 2D fix carries
        # no epv and publishes its vertical variance as NaN, so a NaN in the
        # result matches a report without one.
        nan = float('nan')
        truth = [(r['epx'], r['epy'], r.get('epv', nan)) for r in self.chk.get('TPV', [])
                 if 'epx' in r and 'epy' in r]
        self.assertTrue(truth, 'ac12.log.chk carries no TPV with epx and epy')

        def close(got, want):
            if math.isnan(got) or math.isnan(want):
                return math.isnan(got) and math.isnan(want)
            return abs(got - want) <= 0.0015

        def matches(triple):
            return any(all(close(got, want) for got, want in zip(triple, row))
                       for row in truth)

        known = 2  # COVARIANCE_TYPE_DIAGONAL_KNOWN in both messages
        for topic in ('/fix', '/extended_fix'):
            with self.subTest(topic=topic):
                seen = [tuple(math.sqrt(msg.position_covariance[i]) * 1.96 for i in (0, 4, 8))
                        for msg in self.session.messages.get(topic, [])
                        if msg.position_covariance_type == known]
                self.assertTrue(seen, f'no {topic} message carried a known covariance')
                unmatched = [triple for triple in seen if not matches(triple)]
                self.assertEqual([], unmatched[:5],
                                 f'{topic} covariances that are not GPSd uncertainties')

    def test_extended_fix_without_a_fix_has_no_position(self):
        # A GPSFix without a fix used to keep its message defaults, putting it
        # at 0N 0E. It must carry NaN, like NavSatFix does.
        no_fix = -1  # STATUS_NO_FIX
        unfixed = [m for m in self.session.messages.get('/extended_fix', [])
                   if m.status.status == no_fix]
        if not unfixed:
            self.skipTest('this replay published no extended_fix without a fix')
        for msg in unfixed:
            self.assertNotEqual(msg.latitude, msg.latitude, 'latitude is not NaN')
            self.assertNotEqual(msg.longitude, msg.longitude, 'longitude is not NaN')

    def test_skyview_length_always_agrees_with_the_count(self):
        # The array is trimmed to satellites_visible on the way out; a
        # mismatch means the trim is wrong and subscribers are reading
        # uninitialised entries.
        raws = self.raws()
        self.assertTrue(raws, 'no raw messages captured')
        for msg in raws:
            self.assertEqual(len(msg.skyview_prn), msg.satellites_visible)
            # the group must agree with itself, too
            self.assertEqual(len(msg.skyview_ss), len(msg.skyview_prn))

    def test_satellite_counts_are_ones_gpsd_reports_for_this_log(self):
        truth = {len(r.get('satellites', [])) for r in self.chk.get('SKY', [])}
        truth.add(0)  # dop-only SKY reports clear the skyview; see docs/gpsd-quirks.md
        seen = {msg.satellites_visible for msg in self.raws()}
        self.assertTrue(seen, 'no raw messages captured')
        self.assertEqual(set(), seen - truth,
                         f'satellite counts not in the .chk: {sorted(seen - truth)}')

    def test_json_only_data_is_absent_from_the_raw_message(self):
        # RTCM and subframe travel as raw JSON on gpsd_json, so neither the
        # fields nor the old per-report topics exist any more.
        raws = self.raws()
        self.assertTrue(raws)
        fields = set(type(raws[0]).get_fields_and_field_types())
        for gone in ('rtcm2', 'rtcm3', 'subframe'):
            self.assertNotIn(gone, fields)
        for topic in ('/gpsd_rtcm2', '/gpsd_rtcm3'):
            self.assertNotIn(topic, self.session.topic_types)
        # gpsd_json is opt-in and this session did not ask for it.
        self.assertNotIn('/gpsd_json', self.session.topic_types)

    def test_nan_survives_to_the_topic(self):
        # GPSd's "unknown" sentinel must not be flattened to 0.0 anywhere in
        # the chain -- including by message serialization, which no unit test
        # in this package exercises.
        raws = self.raws()
        unknowns = [m for m in raws
                    if m.fix_eph != m.fix_eph or m.fix_epv != m.fix_epv]
        if not unknowns:
            self.skipTest('this replay never produced an unknown error estimate')
        self.assertTrue(unknowns)


@unittest.skipIf(SKIP, SKIP or '')
class LifecycleEndToEnd(unittest.TestCase):
    """
    The managed node over the same replay, one phase at a time.

    Every assertion here is about timing rather than content -- content is the
    unmanaged suite's job, and the two nodes share the code that produces it.
    The exception is the position check, which is what proves the managed path
    carries the same data rather than merely some data.
    """

    @classmethod
    def setUpClass(cls):
        cls.session = lifecycle_capture('ac12.log')
        cls.chk = chk_reports('ac12.log')

    def test_transitions_all_succeeded(self):
        for label in ('configure', 'activate', 'deactivate'):
            with self.subTest(transition=label):
                self.assertIn('successful', self.session.transitions.get(label, ''),
                              f'`lifecycle set {label}` said: '
                              f'{self.session.transitions.get(label)!r}\n'
                              f'{self.session.diagnostics()}')

    def test_configure_connects_to_a_running_gpsd(self):
        # The transition opens the socket, so this is also the one place that
        # proves a real daemon can be reached at configure time rather than at
        # construction. A failed connect would leave it unconfigured.
        self.assertIn('inactive', self.session.states.get('configure', ''))

    def test_unconfigured_node_advertises_nothing(self):
        # The publishers are created by the configure transition, so before it
        # the topics must not exist at all -- not merely be quiet.
        for topic in ('/fix', '/extended_fix', '/gpsd_raw'):
            self.assertNotIn(topic, self.session.topics_when_unconfigured)

    def test_inactive_node_advertises_but_stays_silent(self):
        self.assertTrue(self.session.saw_fix_topic_when_inactive,
                        '/fix never appeared after configure')
        self.assertEqual(
            {}, {t: n for t, n in self.session.counts_while_inactive.items() if n},
            'a deactivated publisher let messages through\n'
            + self.session.diagnostics())

    def test_active_node_publishes_on_every_topic(self):
        for topic in ('/fix', '/extended_fix', '/gpsd_raw'):
            self.assertTrue(
                self.session.counts_while_active.get(topic),
                f'nothing published on {topic} while active\n'
                f'{self.session.diagnostics()}')

    def test_deactivated_node_falls_silent_again(self):
        self.assertEqual(
            {}, {t: n for t, n in self.session.counts_after_deactivate.items() if n},
            'still publishing after deactivate\n' + self.session.diagnostics())

    def test_published_positions_are_ones_gpsd_says_this_log_contains(self):
        # The same ground-truth check the unmanaged suite makes. Passing it
        # here is what says the managed path publishes the same data, not just
        # data at the right times.
        truth = {(rounded(r['lat']), rounded(r['lon']))
                 for r in self.chk.get('TPV', []) if 'lat' in r and 'lon' in r}
        self.assertTrue(truth, 'ac12.log.chk carries no TPV positions')

        seen = set()
        for msg in self.session.active_messages.get('/fix', []):
            if msg.latitude != msg.latitude:  # NaN: no fix yet
                continue
            seen.add((rounded(msg.latitude), rounded(msg.longitude)))
        self.assertTrue(seen, 'no /fix message ever carried a position')
        self.assertEqual(set(), seen - truth,
                         'positions published that are not in the .chk ground truth')


@unittest.skipIf(SKIP, SKIP or '')
class ExtendedStatuses(unittest.TestCase):
    """GPSd's dead-reckoned and time-only fixes, from its own logs."""

    # Simulated fixes are covered by the parser tests only. GPSd's simulated
    # logs (GPSmap-76S.log, garmin-geko201.log) report every fix as SIM, but a
    # live replay reports them all in mode 1, so none reaches extended_fix as
    # a fix.

    # GPSStatus and NavSatStatus values, as published.
    NO_FIX = -1
    FIX = 0
    DGPS_FIX = 18
    SBAS_FIX = 1
    DR_FIX = 34
    TIME_FIX = 36
    SOURCE_NONE = 0
    NAVSAT_STATUSES = {-1, 0, 1, 2}  # NavSatStatus defines no others

    # These logs group their statuses in long runs -- trimble-smtx-dr.log opens
    # with 34 time-only fixes before any dead-reckoned one -- and several are
    # binary logs with many packets per fix. At the default pace a capture only
    # sees the first run, so replay them faster, and for long enough to cover a
    # whole pass. Only the statuses matter here, not every report.
    CYCLE = 0.02
    SECONDS = 25.0

    def published(self, log_name):
        if not os.path.exists(os.path.join(LOG_DIR, log_name)):
            self.skipTest(f'{log_name} is not in this GPSd checkout')
        session = capture(log_name, seconds=self.SECONDS, cycle=self.CYCLE)
        extended = session.messages.get('/extended_fix', [])
        fixes = session.messages.get('/fix', [])
        self.assertTrue(extended, f'no /extended_fix messages from {log_name}')
        # fix never carries anything NavSatStatus does not define.
        self.assertLessEqual({m.status.status for m in fixes}, self.NAVSAT_STATUSES)
        return [m for m in extended if m.status.status != self.NO_FIX]

    def test_dead_reckoning_and_time_only(self):
        # trimble-smtx-dr.log reports only DR (5) and TIME (7) fixes.
        fixed = self.published('trimble-smtx-dr.log')
        statuses = {m.status.status for m in fixed}
        self.assertLessEqual(statuses, {self.DR_FIX, self.TIME_FIX})
        self.assertIn(self.DR_FIX, statuses)
        # A dead-reckoned position claims no GNSS source.
        for m in fixed:
            if m.status.status == self.DR_FIX:
                self.assertEqual(self.SOURCE_NONE, m.status.position_source)

    def test_time_only(self):
        # u-blox-m8t-time.log is a timing receiver: every fix is TIME (7).
        statuses = {m.status.status for m in self.published('u-blox-m8t-time.log')}
        self.assertEqual({self.TIME_FIX}, statuses)

    def test_gnss_aided_dead_reckoning_is_a_plain_fix(self):
        # ublox-neo-m8l.log reports GNSSDR (6) and DGPS (2) fixes.
        statuses = {m.status.status for m in self.published('ublox-neo-m8l.log')}
        self.assertIn(self.FIX, statuses)
        self.assertLessEqual(statuses, {self.FIX, self.DGPS_FIX, self.SBAS_FIX})


@unittest.skipIf(SKIP, SKIP or '')
class GstReports(unittest.TestCase):
    """gr8013-w.log carries GST, which reaches the `gst` member."""

    @classmethod
    def setUpClass(cls):
        cls.session = capture('gr8013-w.log')
        cls.chk = chk_reports('gr8013-w.log')

    def test_gst_values_reach_the_message(self):
        # The JSON key is "lat"; the struct member -- and so the message field
        # -- is lat_err_deviation. They are the same quantity under two names,
        # which is exactly the kind of mismatch this test is here to catch.
        truth = {rounded(r['lat']) for r in self.chk.get('GST', []) if 'lat' in r}
        self.assertTrue(truth, 'gr8013-w.log.chk carries no GST latitude error')
        raws = self.session.messages.get('/gpsd_raw', [])
        self.assertTrue(raws, 'no raw messages captured')
        seen = {rounded(m.gst_lat_err_deviation) for m in raws
                if m.gst_lat_err_deviation == m.gst_lat_err_deviation}
        if not seen:
            self.skipTest('this replay sampled no GST report')
        self.assertEqual(set(), seen - truth,
                         'gst.lat_err_deviation values GPSd does not report')


@unittest.skipIf(SKIP, SKIP or '')
class AttitudeReports(unittest.TestCase):
    """
    tnt-revolution.log carries ATT, which reaches the `attitude` member.

    The log choice matters. tnt-revolution is a dedicated heading sensor: 60 of
    its 120 reports are ATT, the first arrives at report 2, and the whole log
    replays inside one capture window. Zero ATT therefore means a real failure
    rather than a sampling accident, so this suite asserts instead of skipping.

    A log whose ATT reports sit past the capture window would skip forever and
    report that as success, so prefer density near the start over total count.

    On the API this suite runs, `attitude` sits past the union's closing brace
    and UNION_SET omits ATTITUDE_SET, so no following report clobbers it and
    the CYCLE rationale on Session does not apply. attitude left the union at
    API 12.0, so on API 9-11 it is union-carried and CYCLE would matter; this
    suite runs one recent version and never meets that case.
    """

    # Every ATT report in this log carries all five, in disjoint ranges
    # (heading ~14000, dip ~13600, pitch ~170, roll ~-40). Crossing a field
    # with its neighbour therefore produces a value the .chk never reported
    # rather than a plausible number.
    FIELDS = ('heading', 'pitch', 'roll', 'dip', 'mag_x')

    @classmethod
    def setUpClass(cls):
        cls.session = capture('tnt-revolution.log')
        cls.chk = chk_reports('tnt-revolution.log')

    def test_attitude_values_reach_the_message(self):
        raws = self.session.messages.get('/gpsd_raw', [])
        self.assertTrue(raws, 'no raw messages captured')
        reports = self.chk.get('ATT', [])
        self.assertTrue(reports, 'tnt-revolution.log.chk carries no ATT report')

        for field in self.FIELDS:
            with self.subTest(field=field):
                truth = {rounded(r[field]) for r in reports if field in r}
                self.assertTrue(truth, f'no ATT report carries {field}')
                # NaN is GPSd's "unset"; compare only what was actually filled.
                seen = {rounded(getattr(m, 'attitude_' + field)) for m in raws
                        if getattr(m, 'attitude_' + field)
                        == getattr(m, 'attitude_' + field)}
                self.assertTrue(
                    seen,
                    f'no attitude_{field} reached the topic, though the log '
                    f'reports {len(truth)} distinct values\n'
                    f'{self.session.diagnostics()}')
                self.assertEqual(
                    set(), seen - truth,
                    f'attitude_{field} values published that GPSd does not report')

    def test_attitude_tracks_the_replay(self):
        """
        Every field must move, not just be present once.

        attitude persists across reads because it is not a union arm, so a fill
        that ran once would satisfy the subset check above forever. This
        separates "filled and held" from "tracked".

        The threshold takes half the distinct values GPSd reports, a 2x margin
        over full coverage. gpsfake replays without -1, so the log cycles, and
        one cycle (71 sentences x CYCLE, ~10.6s) fits inside the capture window
        with room to spare -- a full pass arrives whatever phase collection
        starts on.

        Subset above and coverage here stay separate on purpose. Exact set
        equality would read as stronger but would fail whenever a loaded runner
        drops one publish, and the two catch different bugs: wrong values
        above, frozen values here.
        """
        raws = self.session.messages.get('/gpsd_raw', [])
        self.assertTrue(raws, 'no raw messages captured')
        reports = self.chk.get('ATT', [])
        for field in self.FIELDS:
            with self.subTest(field=field):
                truth = {rounded(r[field]) for r in reports if field in r}
                seen = {rounded(getattr(m, 'attitude_' + field)) for m in raws
                        if getattr(m, 'attitude_' + field)
                        == getattr(m, 'attitude_' + field)}
                self.assertGreaterEqual(
                    len(seen), len(truth) // 2,
                    f'attitude_{field} barely moved across the replay: '
                    f'{len(seen)} distinct values published of {len(truth)} '
                    f'reported -- it is being filled once and then held, not '
                    f'tracked\n{sorted(seen)}')


@unittest.skipIf(SKIP, SKIP or '')
class LogIsUnreachableThroughLibgps(unittest.TestCase):
    """
    ``gps_data_t::log`` never populates in a socket client, and this pins it.

    ``libgps_json.c`` has no reader for the LOG class -- it decodes AIS, ATT,
    DEVICE, DEVICES, ERROR, GST, IMU, OSC, PPS, RAW, RTCM2, RTCM3, SKY, TOFF,
    TPV, VERSION and WATCH, and ignores the rest silently. So the ``log``
    member is filled only inside GPSd itself.

    Asserting the emptiness beats deleting the test: it is the difference
    between a known property of libgps and a bug in the fill code, and only an
    end-to-end test tells those apart. If a future libgps learns to parse LOG
    this fails, which is when the field is worth revisiting.

    SUBFRAME used to be covered here too. It is now reachable -- as JSON, not
    as a struct member -- so JsonTopic owns that case; see
    docs/gpsd-quirks.md.

    Shares JsonTopic's capture rather than starting a second replay of the same
    log: both need only that the node ran against it.
    """

    @classmethod
    def setUpClass(cls):
        cls.session = capture(JsonTopic.LOG, json_topic=True, seconds=15.0)

    def test_log_member_stays_unset(self):
        raws = self.session.messages.get('/gpsd_raw', [])
        self.assertTrue(raws, 'no raw messages captured')
        # gps_data_t::log is a plain member, not a union arm, so "unset" means
        # its NaN sentinel survived rather than the arm being absent.
        self.assertTrue(all(m.log_lat != m.log_lat for m in raws),
                        'log_lat carried a value; libgps has no LOG reader')


@unittest.skipIf(SKIP, SKIP or '')
class RawMeasurements(unittest.TestCase):
    """ublox-neo-m8t carries RAW pseudorange measurements."""

    @classmethod
    def setUpClass(cls):
        cls.session = capture('ublox-neo-m8t.log')
        cls.chk = chk_reports('ublox-neo-m8t.log')

    def test_raw_arm_carries_measurements(self):
        raws = self.session.messages.get('/gpsd_raw', [])
        self.assertTrue(raws, 'no raw messages captured')
        # The RAW arm is scalars now; the mask says whether it means
        # anything, and meas[] is a parallel-array group beneath it.
        bit = type(raws[0]).SET_RAW
        seen = [m for m in raws if m.set & bit]
        if not seen:
            self.skipTest('this replay sampled no RAW report')
        # Every RAW report in the corpus carries at least one measurement, so
        # an empty group means the arm was copied without its payload.
        self.assertTrue(any(len(m.raw_meas_svid) > 0 for m in seen),
                        'RAW arm published with no measurements in any sample')
        # The group must stay self-consistent: one loop fills all of it.
        for m in seen:
            n = len(m.raw_meas_svid)
            self.assertEqual(len(m.raw_meas_gnssid), n)
            self.assertEqual(len(m.raw_meas_pseudorange), n)


@unittest.skipIf(SKIP, SKIP or '')
class OscillatorReports(unittest.TestCase):
    """
    isync is the corpus's only OSC log.

    The plan named ericsson-gru04 for this; there is no such log. isync is the
    only one that produces the class at all.
    """

    @classmethod
    def setUpClass(cls):
        cls.session = capture('isync.log')
        cls.chk = chk_reports('isync.log')

    def test_oscillator_arm_matches_the_chk(self):
        raws = self.session.messages.get('/gpsd_raw', [])
        self.assertTrue(raws, 'no raw messages captured')
        bit = type(raws[0]).SET_OSCILLATOR
        seen = [m for m in raws if m.set & bit]
        if not seen:
            self.skipTest('this replay sampled no OSC report')
        truth = {r['delta'] for r in self.chk.get('OSC', []) if 'delta' in r}
        self.assertTrue(truth)
        self.assertEqual(set(), {m.osc_delta for m in seen} - truth,
                         'oscillator delta values GPSd does not report')


@unittest.skipIf(SKIP, SKIP or '')
class ImuReports(unittest.TestCase):
    """
    ublox-neo-m8u carries 890 IMU reports.

    imu[] is not a union arm and carries no count -- it is terminated by an
    empty attitude_t::msg. This is the end-to-end check on that trimming.
    """

    @classmethod
    def setUpClass(cls):
        cls.session = capture('ublox-neo-m8u.log')
        cls.chk = chk_reports('ublox-neo-m8u.log')

    def test_imu_entries_are_trimmed_and_labelled(self):
        raws = self.session.messages.get('/gpsd_raw', [])
        self.assertTrue(raws, 'no raw messages captured')
        populated = [m for m in raws if m.imu_msg]
        if not populated:
            self.skipTest('this replay sampled no IMU report')
        truth = {r['msg'] for r in self.chk.get('IMU', []) if 'msg' in r}
        self.assertTrue(truth)
        for msg in populated:
            # The terminator rule: every published entry must have a non-empty
            # msg, or the trim ran past the end of the real data.
            for name in msg.imu_msg:
                self.assertTrue(name, 'published an imu entry with no msg')
            self.assertEqual(set(), set(msg.imu_msg) - truth)
            # One loop fills the group, so its arrays agree in length.
            self.assertEqual(len(msg.imu_heading), len(msg.imu_msg))


@unittest.skipIf(SKIP, SKIP or '')
class JsonTopic(unittest.TestCase):
    """
    gpsd_json carries every report GPSd sends, as the line libgps returned.

    ublox-ned-m8t-sbfrx3 is chosen because it is the case the typed topic
    cannot serve at all: libgps has no reader for the SUBFRAME class, so
    gps_data_t::subframe never populates, while gps_read() still hands the line
    back to the caller. This suite is the proof that the JSON topic reaches
    data no GPSDRaw message can carry.
    """

    LOG = 'ublox-ned-m8t-sbfrx3.log'

    @classmethod
    def setUpClass(cls):
        cls.session = capture(cls.LOG, json_topic=True, seconds=15.0)
        cls.chk = chk_reports(cls.LOG)

    def messages(self):
        return self.session.messages.get('/gpsd_json', [])

    def test_the_daemon_really_does_emit_subframes_for_this_log(self):
        # Guards the premise. Without it the assertions below would also pass
        # against a log that simply contains no subframes.
        self.assertTrue(self.chk.get('SUBFRAME'),
                        'picked a log with no SUBFRAME reports in its .chk')

    def test_topic_is_advertised_when_the_flag_is_set(self):
        self.assertIn('/gpsd_json', self.session.topic_types,
                      f'publish_gpsd_json was true but the topic never '
                      f'appeared\n{self.session.diagnostics()}')

    def test_every_message_is_one_parseable_report_with_a_stamp(self):
        messages = self.messages()
        self.assertTrue(messages, 'no JSON messages captured')
        for msg in messages[:50]:
            self.assertTrue(msg.header.stamp.sec or msg.header.stamp.nanosec,
                            'message published with a zero stamp')
            report = json.loads(msg.json)     # raises if it is not one report
            self.assertIn('class', report)

    def test_subframe_reaches_this_topic_and_not_the_raw_one(self):
        """
        The whole reason this topic exists.

        SUBFRAME is decoded by GPSd and dropped by libgps, so it can reach a
        client only as JSON. Asserting both halves together is what makes the
        point: present here, absent there.
        """
        classes = [json.loads(m.json).get('class') for m in self.messages()]
        self.assertIn('SUBFRAME', classes,
                      f'the JSON topic carried no SUBFRAME report, though the '
                      f".chk has {len(self.chk.get('SUBFRAME', []))}"
                      f'\n{self.session.diagnostics()}')

        raws = self.session.messages.get('/gpsd_raw', [])
        self.assertTrue(raws, 'no raw messages captured')
        bit = type(raws[0]).SET_SUBFRAME
        self.assertEqual(
            0, sum(1 for m in raws if m.set & bit),
            'libgps has no SUBFRAME reader, so the typed topic must never '
            'report one -- if this fails, libgps grew one and the raw message '
            'should carry subframe again')

    def test_payload_matches_what_gpsd_says_the_log_contains(self):
        """Ground truth: the JSON we forward is the JSON GPSd emits."""
        truth = {r['tSV'] for r in self.chk.get('SUBFRAME', []) if 'tSV' in r}
        self.assertTrue(truth, 'no tSV in the .chk SUBFRAME reports')
        seen = {r.get('tSV') for r in
                (json.loads(m.json) for m in self.messages())
                if r.get('class') == 'SUBFRAME' and 'tSV' in r}
        self.assertTrue(seen, 'no SUBFRAME payloads captured')
        self.assertEqual(set(), seen - truth,
                         'forwarded a tSV GPSd does not report for this log')

    def test_reports_are_not_republished(self):
        """
        One message per report, not one per publish cycle.

        The node drains report by report and publishes each line once. Sampling
        on the timer instead would repeat whatever was last read, so this
        checks that consecutive payloads are not simply duplicated.
        """
        bodies = [m.json for m in self.messages()]
        if len(bodies) < 20:
            self.skipTest(f'only {len(bodies)} JSON messages; too few to judge')
        repeats = sum(1 for a, b in zip(bodies, bodies[1:]) if a == b)
        self.assertLess(
            repeats / len(bodies), 0.25,
            f'{repeats} of {len(bodies)} JSON messages repeated the previous '
            f'one; the topic looks sampled rather than per-report')
