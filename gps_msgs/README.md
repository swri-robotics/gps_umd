gps_msgs
========

Messages for GPS drivers, and messages mirroring everything [GPSd](https://gpsd.io/) produces for each version of its API. It is part of [gps_umd](https://github.com/swri-robotics/gps_umd).

**Please note the GNSSFix, GNSSStatus, and GNSSSignal messages are new in 4.1.0. They are published by default in ROS 2 `rolling` and optionally in other distributions. These should be considered experimental and the format may change before being released as defaults for stable distributions.**

Fix Messages
------------

Message | Description
:------ | :----------
[`GNSSFix`](https://github.com/swri-robotics/gps_umd/blob/ros2-devel/gps_msgs/msg/GNSSFix.msg) | A more complete fix than `sensor_msgs/NavSatFix`: position and covariance, course and speed over ground, vertical speed, orientation, the dilutions of precision, uncertainty estimates, the receiver's time, and a `GNSSStatus`. Units follow REP 103 (SI, angles in radians), except latitude and longitude, which are in degrees as in `NavSatFix`. Supersedes `GPSFix`.
[`GNSSStatus`](https://github.com/swri-robotics/gps_umd/blob/ros2-devel/gps_msgs/msg/GNSSStatus.msg) | The kind of fix, its sources, the number of satellites used and visible, and every signal the receiver tracks as a `GNSSSignal`. Supersedes `GPSStatus`.
[`GNSSSignal`](https://github.com/swri-robotics/gps_umd/blob/ros2-devel/gps_msgs/msg/GNSSSignal.msg) | One signal from one satellite: its PRN, constellation and signal identifiers, elevation and azimuth in radians, C/N0, and whether it is used. A multi-band receiver tracks several signals per satellite (such as GPS L1 C/A and L2 CL), each with its own entry.
[`GPSFix`](https://github.com/swri-robotics/gps_umd/blob/ros2-devel/gps_msgs/msg/GPSFix.msg) | A more complete fix than `sensor_msgs/NavSatFix`. Besides the position and its covariance, it carries track, speed and climb, the dilutions of precision, GPSd's uncertainty estimates, the receiver's time, and a `GPSStatus`.
[`GPSStatus`](https://github.com/swri-robotics/gps_umd/blob/ros2-devel/gps_msgs/msg/GPSStatus.msg) | The kind of fix, such as DGPS, RTK, dead-reckoned or time-only, the sources of the position, motion and orientation, and the satellites used and visible, one entry per satellite.

`GPSFix` and `GPSStatus` will be deprecated in a future release in favor of the GNSS messages. Changing them in place would break recorded bags, so new messages were added: `GPSStatus` has no way to identify which signal an entry represents, and their units predate REP 103.

`gpsd_client` publishes `NavSatFix` on `fix`, alongside `GNSSFix` on `gnss_fix` and `GNSSStatus` on `gnss_status` by default on ROS 2 Rolling, or `GPSFix` on `extended_fix` by default on released distros. `gps_tools`' `fix_translator` and `bag_converter` convert between `NavSatFix` and `GPSFix`.

In ROS 1 these messages were in the `gps_common` package. `ros1_ros2_mapping.yaml` maps `gps_common`'s messages to these for `ros1_bridge`.

Raw GPSd Messages
-----------------

`gpsd_client` can also publish everything GPSd reports, as close to verbatim as a ROS message allows.

Message | Description
:------ | :----------
`GPSDRaw<MAJOR>v<MINOR>` | A mirror of GPSd's `gps_data_t` for one libgps API version, such as `GPSDRaw16v1` for API 16.1 (GPSd 3.27.5). `gpsd_client` publishes the one for the libgps it was built against.
[`GPSDJson`](https://github.com/swri-robotics/gps_umd/blob/ros2-devel/gps_msgs/msg/GPSDJson.msg) | One GPSd JSON report exactly as libgps handed it back, including report classes libgps cannot decode.

The raw messages are generated from GPSd's headers by `tools/generate_raw_msgs.py` and should not be edited by hand. For which API versions there are, how the messages are laid out, and what to know before subscribing, see:

* [The supported GPSd versions](https://github.com/swri-robotics/gps_umd/blob/ros2-devel/README.md#gpsd-parsers)
* [docs/gpsd-raw-message-structure.md](https://github.com/swri-robotics/gps_umd/blob/ros2-devel/docs/gpsd-raw-message-structure.md): message layout and what changes between API versions
* [docs/gpsd-quirks.md](https://github.com/swri-robotics/gps_umd/blob/ros2-devel/docs/gpsd-quirks.md): GPSd behaviors worth knowing before subscribing
* [docs/adding-a-gpsd-api-version.md](https://github.com/swri-robotics/gps_umd/blob/ros2-devel/docs/adding-a-gpsd-api-version.md): adding a message for a new API version
