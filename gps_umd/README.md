gps_umd
=======

Metapackage that installs the non-GUI packages of [gps_umd](https://github.com/swri-robotics/gps_umd), which publish GNSS receiver data in ROS 2 using [GPSd](https://gpsd.io/). `rqt_gnss_skyview` is intentionally excluded so headless systems do not pull in Qt or `rqt` dependencies.

Package | Description
:------ | :----------
[`gpsd_client`](https://github.com/swri-robotics/gps_umd/blob/ros2-devel/gpsd_client/README.md) | Connects to a GPSd server and publishes fixes as `sensor_msgs/NavSatFix` alongside `gps_msgs/GNSSFix`/`GNSSStatus` or `gps_msgs/GPSFix`, and optionally everything else GPSd reports. Runs as a plain or managed (lifecycle) node.
[`gps_msgs`](https://github.com/swri-robotics/gps_umd/blob/ros2-devel/gps_msgs/README.md) | `GNSSFix`, `GNSSStatus`, `GNSSSignal`, `GPSFix`, `GPSStatus`, and messages mirroring GPSd's data for each API version.
[`gps_tools`](https://github.com/swri-robotics/gps_umd/blob/ros2-devel/gps_tools/README.md) | Translates between `NavSatFix` and `GPSFix`, live or in recorded bags, and converts fixes to and from UTM odometry.

To get started:

```bash
ros2 launch gpsd_client gpsd_client-launch.py
```

In ROS 1, `gps_msgs` and `gps_tools` were a single package, `gps_common`.
