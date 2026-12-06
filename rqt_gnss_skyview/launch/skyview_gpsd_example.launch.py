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

"""
Example launch file starting gpsd, gpsd_client, and rqt_gnss_skyview.

Examples
--------
Start gpsd on /dev/ttyACM0, launch gpsd_client, and open skyview::

    ros2 launch rqt_gnss_skyview skyview_gpsd_example.launch.py device:=/dev/ttyACM0

Connect to an already-running gpsd daemon::

    ros2 launch rqt_gnss_skyview skyview_gpsd_example.launch.py

"""

import os
import shutil

from ament_index_python.packages import get_package_share_directory
import launch
from launch.actions import DeclareLaunchArgument
from launch.actions import EmitEvent
from launch.actions import ExecuteProcess
from launch.actions import IncludeLaunchDescription
from launch.actions import OpaqueFunction
from launch.actions import RegisterEventHandler
from launch.conditions import IfCondition
from launch.event_handlers import OnProcessExit
from launch.events import Shutdown
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def _default_gpsd_executable():
    """Locate gpsd on PATH or in /usr/sbin."""
    found = shutil.which('gpsd')
    if found:
        return found
    if os.path.exists('/usr/sbin/gpsd'):
        return '/usr/sbin/gpsd'
    return 'gpsd'


def _launch_gpsd(context):
    """Build the gpsd ExecuteProcess action when a device path is provided."""
    device = LaunchConfiguration('device').perform(context).strip()
    if not device:
        return []

    cmd = [
        LaunchConfiguration('gpsd_executable').perform(context),
        '-N',
        '-n',
    ]
    passive = LaunchConfiguration('gpsd_passive').perform(context).lower()
    if passive in ('true', '1', 'yes'):
        cmd.append('-p')

    speed = LaunchConfiguration('gpsd_speed').perform(context).strip()
    if speed:
        cmd.extend(['-s', speed])

    cmd.extend([
        '-S',
        LaunchConfiguration('port').perform(context),
        device,
    ])
    return [ExecuteProcess(cmd=cmd, output='screen')]


def generate_launch_description():
    """Generate launch description for gpsd, gpsd_client, and rqt_gnss_skyview."""
    topic = LaunchConfiguration('topic')
    launch_gpsd_client = LaunchConfiguration('launch_gpsd_client')

    gpsd_proc = OpaqueFunction(function=_launch_gpsd)

    # The skyview shows each signal of a multi-band receiver from gnss_fix, so
    # ask gpsd_client for it: released distros publish only extended_fix by
    # default.
    gpsd_client_launch = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            os.path.join(
                get_package_share_directory('gpsd_client'),
                'launch',
                'gpsd_client-launch.py',
            )
        ),
        launch_arguments={'publish_gnss': 'true'}.items(),
        condition=IfCondition(launch_gpsd_client),
    )

    skyview_node = Node(
        package='rqt_gnss_skyview',
        executable='rqt_gnss_skyview',
        name='rqt_gnss_skyview',
        arguments=['--topic', topic],
        output='screen',
    )

    # Closing the skyview window ends the whole launch, stopping gpsd and the
    # gpsd_client container too. launch_ros raises "Cannot shutdown a ROS
    # adapter that is not running" on a second Shutdown event, so skip it when
    # launch is already shutting down (e.g. after Ctrl-C).
    def _shutdown_on_skyview_exit(event, context):
        if context.is_shutdown:
            return None
        return [EmitEvent(event=Shutdown(reason='rqt_gnss_skyview closed'))]

    shutdown_on_skyview_exit = RegisterEventHandler(
        OnProcessExit(
            target_action=skyview_node,
            on_exit=_shutdown_on_skyview_exit,
        ),
    )

    return launch.LaunchDescription([
        DeclareLaunchArgument(
            'device',
            default_value='',
            description=(
                'Serial GPS device path (e.g. /dev/ttyACM0). When set, '
                'launches gpsd in the foreground on this device; when empty, '
                'assumes gpsd is already running.'
            ),
        ),
        DeclareLaunchArgument(
            'gpsd_executable',
            default_value=_default_gpsd_executable(),
            description='Path to the gpsd executable (used when device is set).',
        ),
        DeclareLaunchArgument(
            'gpsd_passive',
            default_value='true',
            description=(
                'Pass -p (passive) to gpsd so it does not automatically '
                'reconfigure the receiver port or baud rate (avoids u-blox '
                'UART1 misdetection on non-/dev/ttyACM* udev symlinks).'
            ),
        ),
        DeclareLaunchArgument(
            'gpsd_speed',
            default_value='',
            description='Optional fixed serial baud rate passed via -s to gpsd.',
        ),
        DeclareLaunchArgument(
            'port',
            default_value='2947',
            description='TCP port for gpsd when launching gpsd via the device argument.',
        ),
        DeclareLaunchArgument(
            'topic',
            default_value='/gnss_fix',
            description=(
                'GNSSFix, GPSFix, GNSSStatus or GPSStatus topic to visualize in '
                'rqt_gnss_skyview. gpsd_client, launched here, publishes GNSSFix '
                'on /gnss_fix, which shows each signal of a multi-band receiver.'
            ),
        ),
        DeclareLaunchArgument(
            'launch_gpsd_client',
            default_value='true',
            description='Whether to launch gpsd_client alongside rqt_gnss_skyview.',
        ),
        gpsd_proc,
        gpsd_client_launch,
        skyview_node,
        shutdown_on_skyview_exit,
    ])
