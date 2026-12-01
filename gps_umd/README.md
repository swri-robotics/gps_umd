gps_umd
=======

Metapackage that installs the packages of [gps_umd](https://github.com/swri-robotics/gps_umd), which publish GPS receivers' data in ROS 2 using [GPSd](https://gpsd.io/) to read from them.

Package | Description
:------ | :----------
[`gpsd_client`](https://github.com/swri-robotics/gps_umd/blob/ros2-devel/gpsd_client/README.md) | Connects to a GPSd server and publishes its fixes as `sensor_msgs/NavSatFix` and `gps_msgs/GPSFix`, and optionally everything else GPSd reports. Runs as a plain or a managed (lifecycle) node.
[`gps_msgs`](https://github.com/swri-robotics/gps_umd/blob/ros2-devel/gps_msgs/README.md) | `GPSFix` and `GPSStatus`, and messages mirroring GPSd's data for each version of its API.
[`gps_tools`](https://github.com/swri-robotics/gps_umd/blob/ros2-devel/gps_tools/README.md) | Translates between `NavSatFix` and `GPSFix`, live or in recorded bags, and converts fixes to and from UTM odometry.

To get started:

```bash
ros2 launch gpsd_client gpsd_client-launch.py
```

In ROS 1, `gps_msgs` and `gps_tools` were a single package, `gps_common`.
