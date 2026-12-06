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

"""fix_translator turns gpsd_client's extended_fix into the fix gpsd_client publishes."""

# gpsd_client publishes every report twice: as a GPSFix on extended_fix and as
# a NavSatFix on fix. gps_tools' gps_message_converter, which fix_translator
# and bag_converter use, maps GPSFix to NavSatFix with a status table of its
# own. Two tables for one mapping drift apart the first time a status is added
# to only one of them, so this feeds every GPSd fix status to the real node
# and checks the converter agrees with it.
#
# Needs no GPSd: a loopback socket plays the daemon, as FakeGpsd does for the
# gtests.
#
# Deliberately not compared: NavSatStatus.service. gpsd_client reads each
# constellation from the skyview, which GPSFix does not carry, so the
# converter can only ever report SERVICE_GPS.

import json
import math
import os
import socket
import threading
import time
import unittest

from gps_msgs.msg import GPSFix
from gps_msgs.msg import GPSStatus
from gps_tools.gps_message_converter import gpsfix_to_navsatfix
import launch
from launch_ros.actions import ComposableNodeContainer
from launch_ros.descriptions import ComposableNode
import launch_testing
import launch_testing.actions
import launch_testing.asserts
import pytest
import rclpy
from sensor_msgs.msg import NavSatFix
from sensor_msgs.msg import NavSatStatus

# GPSd's STATUS_* values. Its names changed across releases (STATUS_FIX became
# STATUS_GPS, STATUS_DGPS_FIX became STATUS_DGPS) but the values never did.
GPSD_STATUSES = {
    'unknown': 0, 'gps': 1, 'dgps': 2, 'rtk_fix': 3, 'rtk_float': 4,
    'dead_reckoning': 5, 'gnss_dead_reckoning': 6, 'time': 7, 'simulated': 8,
    'pps': 9,
}
MODE_NO_FIX = 1
MODE_2D = 2
MODE_3D = 3
GNSSID_GPS = 0
GNSSID_SBAS = 1

# From CMake, which read it from the gps.h this package was built against.
# libgps from API 13 on drops every satellite in a SKY report without nSat,
# while API 9 and 10 reject the key outright. See skyJson() in
# gpsd_json_fixture.cpp.
API_MAJOR = int(os.environ.get('GPSD_API_MAJOR_VERSION', '16'))


class FakeGpsd:
    """A loopback socket that libgps can connect to and that sends what it is given."""

    def __init__(self):
        self._listener = socket.socket(socket.AF_INET, socket.SOCK_STREAM)
        self._listener.setsockopt(socket.SOL_SOCKET, socket.SO_REUSEADDR, 1)
        self._listener.bind(('127.0.0.1', 0))
        self._listener.listen(1)
        self.port = self._listener.getsockname()[1]
        self._client = None
        self._connected = threading.Event()
        threading.Thread(target=self._accept, daemon=True).start()

    def _accept(self):
        self._client, _ = self._listener.accept()
        self._connected.set()
        # Read and discard what the node sends, ?WATCH and all.
        while True:
            try:
                if not self._client.recv(4096):
                    return
            except OSError:
                return

    def send(self, *reports):
        """Send reports in one write, so they are read in one cycle."""
        assert self._connected.wait(30.0), 'gpsd_client never connected'
        # Compact, as GPSd writes it: libgps's parser does not skip whitespace
        # after a separator, and drops a report written with it.
        lines = (json.dumps(r, separators=(',', ':')) + '\r\n' for r in reports)
        self._client.sendall(''.join(lines).encode())


def tpv(mode, status, latitude=None):
    """Render a TPV report; without a latitude, as GPSd sends one without a fix."""
    report = {'class': 'TPV', 'device': '/dev/ttyS0', 'mode': mode,
              'time': '2023-11-14T22:13:20.500Z'}
    if latitude is not None:
        report.update({'lat': latitude, 'lon': -98.61, 'epx': 1.5, 'epy': 2.5})
        if mode == MODE_3D:
            # A 2D fix has no altitude, and GPSd gives it no vertical uncertainty.
            report.update({'altHAE': 250.0, 'epv': 3.5})
    if status is not None:
        report['status'] = status
    return report


def sky(gnssid):
    report = {'class': 'SKY', 'device': '/dev/ttyS0'}
    satellites = [{'PRN': 120 + i, 'el': 45.0, 'az': 90.0, 'ss': 40.0, 'used': True,
                   'gnssid': gnssid, 'svid': 120 + i} for i in range(4)]
    if API_MAJOR >= 11:
        report['nSat'] = len(satellites)
    report['satellites'] = satellites
    return report


@pytest.mark.launch_test
def generate_test_description():
    gpsd = FakeGpsd()
    container = ComposableNodeContainer(
        name='agreement_container',
        namespace='',
        package='rclcpp_components',
        executable='component_container',
        composable_node_descriptions=[ComposableNode(
            package='gpsd_client',
            plugin='gpsd_client::GPSDClientComponent',
            name='gpsd_client',
            # extended_fix is off by default on Rolling, where GNSSFix replaces it.
            parameters=[{'host': '127.0.0.1', 'port': gpsd.port, 'use_gps_time': False,
                         'publish_extended_fix': True}])],
        output='screen')
    return (launch.LaunchDescription([container, launch_testing.actions.ReadyToTest()]),
            {'gpsd': gpsd})


class FixTranslatorAgreesWithGpsdClient(unittest.TestCase):

    @classmethod
    def setUpClass(cls):
        rclpy.init()
        cls.node = rclpy.create_node('test_fix_translator_agreement')
        cls.fixes = []
        cls.extended_fixes = []
        cls.node.create_subscription(NavSatFix, '/fix', cls.fixes.append, 100)
        cls.node.create_subscription(GPSFix, '/extended_fix', cls.extended_fixes.append, 100)

    @classmethod
    def tearDownClass(cls):
        cls.node.destroy_node()
        rclpy.shutdown()

    def spin_until(self, predicate, timeout=10.0):
        deadline = time.monotonic() + timeout
        while not predicate() and time.monotonic() < deadline:
            rclpy.spin_once(self.node, timeout_sec=0.1)
        return predicate()

    def wait_for_discovery(self):
        self.assertTrue(self.spin_until(
            lambda: self.node.count_publishers('/fix') > 0 and
            self.node.count_publishers('/extended_fix') > 0, timeout=30.0),
            'gpsd_client never advertised fix and extended_fix')

    def both_for(self, matches):
        """Return the latest fix and extended_fix that satisfy matches(), once both arrive."""
        def found():
            return (any(matches(m) for m in self.fixes) and
                    any(matches(m) for m in self.extended_fixes))
        self.assertTrue(
            self.spin_until(found),
            'gpsd_client did not publish the report; it published '
            f'{len(self.fixes)} fix and {len(self.extended_fixes)} extended_fix, the last at '
            f'{[m.latitude for m in self.fixes[-1:]]} and '
            f'{[m.latitude for m in self.extended_fixes[-1:]]}')
        fix = [m for m in self.fixes if matches(m)][-1]
        extended_fix = [m for m in self.extended_fixes if matches(m)][-1]
        return fix, extended_fix

    def assert_agree(self, fix, extended_fix):
        translated = gpsfix_to_navsatfix(extended_fix)
        self.assertEqual(fix.status.status, translated.status.status,
                         f'extended_fix status {extended_fix.status.status}')
        self.assertEqual(fix.header.frame_id, translated.header.frame_id)
        self.assertEqual(fix.header.stamp, translated.header.stamp)
        self.assertEqual(fix.position_covariance_type, translated.position_covariance_type)
        # NaN-aware: a 2D fix's vertical variance is NaN on both.
        pairs = [(f'position_covariance[{i}]', a, b) for i, (a, b) in
                 enumerate(zip(fix.position_covariance, translated.position_covariance))]
        pairs += [(field, getattr(fix, field), getattr(translated, field))
                  for field in ('latitude', 'longitude', 'altitude')]
        for name, a, b in pairs:
            self.assertTrue(a == b or (math.isnan(a) and math.isnan(b)),
                            f'{name}: fix {a}, translated {b}')

    def test_every_gpsd_status_maps_the_same_way(self, gpsd):
        self.wait_for_discovery()
        cases = [(name, status, GNSSID_GPS, MODE_3D) for name, status in GPSD_STATUSES.items()]
        # DGPS is SBAS when an SBAS satellite is in the solution.
        cases.append(('dgps_with_sbas', GPSD_STATUSES['dgps'], GNSSID_SBAS, MODE_3D))
        cases.append(('no_status', None, GNSSID_GPS, MODE_3D))
        # No altitude and no vertical uncertainty, but a known horizontal one.
        cases.append(('2d', GPSD_STATUSES['gps'], GNSSID_GPS, MODE_2D))

        for i, (name, status, gnssid, mode) in enumerate(cases):
            with self.subTest(case=name):
                # Each report gets a latitude of its own to find it by.
                latitude = round(29.0 + 0.01 * i, 6)
                gpsd.send(sky(gnssid), tpv(mode, status, latitude))
                fix, extended_fix = self.both_for(
                    lambda m, lat=latitude: abs(m.latitude - lat) < 1e-9)
                self.assert_agree(fix, extended_fix)
                if gnssid == GNSSID_SBAS:
                    # Agreement alone would also pass if the SKY report were
                    # dropped and both said GBAS.
                    self.assertEqual(NavSatStatus.STATUS_SBAS_FIX, fix.status.status)

    def test_zz_no_fix_maps_the_same_way(self, gpsd):
        # Runs last (unittest orders by name): the first messages without a fix.
        self.wait_for_discovery()
        gpsd.send(tpv(MODE_NO_FIX, None))
        # NavSatStatus and GPSStatus both spell "no fix" as -1.
        fix, extended_fix = self.both_for(
            lambda m: m.status.status == NavSatStatus.STATUS_NO_FIX)
        self.assertEqual(GPSStatus.STATUS_NO_FIX, extended_fix.status.status)
        self.assert_agree(fix, extended_fix)


@launch_testing.post_shutdown_test()
class Shutdown(unittest.TestCase):

    def test_container_exits_cleanly(self, proc_info):
        launch_testing.asserts.assertExitCodes(
            proc_info, allowable_exit_codes=[0, -2, -15])
