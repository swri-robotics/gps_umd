gps_msgs
========

Messages for GPS drivers, and messages mirroring everything [GPSd](https://gpsd.io/) produces for each version of its API. It is part of [gps_umd](https://github.com/swri-robotics/gps_umd).

Fix Messages
------------

Message | Description
:------ | :----------
[`GPSFix`](https://github.com/swri-robotics/gps_umd/blob/ros2-devel/gps_msgs/msg/GPSFix.msg) | A more complete fix than `sensor_msgs/NavSatFix`. Besides the position and its covariance, it carries track, speed and climb, the dilutions of precision, GPSd's uncertainty estimates, the receiver's time, and a `GPSStatus`.
[`GPSStatus`](https://github.com/swri-robotics/gps_umd/blob/ros2-devel/gps_msgs/msg/GPSStatus.msg) | The kind of fix, such as DGPS, RTK, dead-reckoned or time-only, the sources of the position, motion and orientation, and the satellites used and visible.

`gpsd_client` publishes `GPSFix` on `extended_fix`, alongside a `NavSatFix` on `fix`. `gps_tools`' `fix_translator` and `bag_converter` convert between the two.

In ROS 1 these messages were in the `gps_common` package. `ros1_ros2_mapping.yaml` maps `gps_common`'s messages to these for `ros1_bridge`.

Raw GPSd Messages
-----------------

`gpsd_client` can also publish everything GPSd reports, as close to verbatim as a ROS message allows.

Message | Description
:------ | :----------
`GPSDRaw<MAJOR>v<MINOR>` | A mirror of GPSd's `gps_data_t` for one libgps API version, such as `GPSDRaw16v1` for API 16.1 (GPSd 3.27.5). `gpsd_client` publishes the one for the libgps it was built against. Every version is built, so a recording can be read on a machine with a different GPSd.
[`GPSDJson`](https://github.com/swri-robotics/gps_umd/blob/ros2-devel/gps_msgs/msg/GPSDJson.msg) | One GPSd JSON report exactly as libgps handed it back, including report classes libgps cannot decode.

The raw messages are generated from GPSd's headers by `tools/generate_raw_msgs.py` and should not be edited by hand. For which API versions there are, how the messages are laid out, and what to know before subscribing, see:

* [The supported GPSd versions](https://github.com/swri-robotics/gps_umd/blob/ros2-devel/README.md#gpsd-parsers)
* [docs/gpsd-raw-message-structure.md](https://github.com/swri-robotics/gps_umd/blob/ros2-devel/docs/gpsd-raw-message-structure.md): message layout and what changes between API versions
* [docs/gpsd-quirks.md](https://github.com/swri-robotics/gps_umd/blob/ros2-devel/docs/gpsd-quirks.md): GPSd behaviours worth knowing before subscribing
* [docs/adding-a-gpsd-api-version.md](https://github.com/swri-robotics/gps_umd/blob/ros2-devel/docs/adding-a-gpsd-api-version.md): adding a message for a new API version
