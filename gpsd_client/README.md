gpsd_client
===========

`gpsd_client` connects to a [GPSd](https://gpsd.io/) server and publishes fixes as `sensor_msgs/NavSatFix` alongside [`gps_msgs/GNSSFix`](https://github.com/swri-robotics/gps_umd/blob/ros2-devel/gps_msgs/msg/GNSSFix.msg)/[`GNSSStatus`](https://github.com/swri-robotics/gps_umd/blob/ros2-devel/gps_msgs/msg/GNSSStatus.msg) or [`gps_msgs/GPSFix`](https://github.com/swri-robotics/gps_umd/blob/ros2-devel/gps_msgs/msg/GPSFix.msg) messages. It can also publish everything GPSd reports, decoded into a `gps_msgs/GPSDRaw<MAJOR>v<MINOR>` message or as GPSd's raw JSON.

By default it is built against the libgps shipped with the Linux distribution, but it can be built against other GPSd releases as well. The [gps_umd README](https://github.com/swri-robotics/gps_umd/blob/ros2-devel/README.md#gpsd-parsers) lists the GPSd versions it is built and tested against.

```bash
ros2 launch gpsd_client gpsd_client-launch.py
```

The launch file loads the parameters in `config/gpsd_client.yaml`. It runs the client in a component container alongside `gps_tools::UtmOdometryComponent`, which converts `fix` into UTM odometry on `odom`.

Components
----------

`gpsd_client` ships two components. They are the same client, take the same parameters and publish the same topics. The only difference is when the node connects to GPSd and starts publishing.

Component | Node type | Behavior
:-------- | :-------- | :----------
`gpsd_client::GPSDClientComponent` | `rclcpp::Node` | Connects and publishes as soon as it is constructed, until it is destroyed. This is the default behavior.
`gpsd_client::GPSDClientLifecycleComponent` | `rclcpp_lifecycle::LifecycleNode` | Starts unconfigured and does nothing until something drives it through the [managed node](https://design.ros2.org/articles/node_lifecycle.html) transitions.

The launch file picks one:

```bash
ros2 launch gpsd_client gpsd_client-launch.py                      # unmanaged
ros2 launch gpsd_client gpsd_client-launch.py use_lifecycle:=true  # managed lifecycle
```

### Managed (lifecycle) node

A managed node publishes nothing until it is transitioned by a lifecycle manager or manually via the CLI:

```bash
ros2 lifecycle set /gpsd_client configure
ros2 lifecycle set /gpsd_client activate
```

The transitions follow libgps's two-step lifecycle: one call to connect, and another to start streaming reports.

Transition | What it does
:--------- | :-----------
`configure` | Reads the parameters, creates the parsers and publishers, and connects to GPSd (`gps_open`). An unreachable daemon fails this transition and leaves the node unconfigured, rather than leaving a node that exists but never publishes.
`activate` | Asks GPSd to stream (`gps_stream(WATCH_ENABLE)`) and starts polling it. The publishers, which drop messages while inactive, begin publishing. While active, a lost connection is retried every `reconnect_interval` rather than failing the node. If the connection was lost while inactive, activating reconnects.
`deactivate` | Stops polling and stops the stream, but holds the connection open so reactivating it does not force a reconnect.
`cleanup` | Destroys the publishers and parsers and closes the connection (`gps_close`), returning the node to unconfigured.
`shutdown` | Deactivates and cleans up, from whatever state the node is in.

Parameters are declared when the node is constructed but read during `configure`, so a parameter changed on a running node takes effect on the next `cleanup` / `configure` cycle.

Published Topics
----------------

Topic | Type | Description
:---- | :--- | :----------
`fix` | `sensor_msgs/NavSatFix` | The current fix, with its position covariance.
`gnss_fix` | `gps_msgs/GNSSFix` | With `publish_gnss`, the default on ROS 2 Rolling. The current fix, with what `NavSatFix` cannot carry: course and speed over ground, vertical speed, the dilutions of precision, GPSd's uncertainty estimates, the receiver's time, and the fix's `GNSSStatus`. In REP 103 units: radians for angles, except latitude and longitude in degrees, as in `NavSatFix`. Unknown values are `NaN`.
`gnss_status` | `gps_msgs/GNSSStatus` | With `publish_gnss`. The status from `gnss_fix` published on its own: the kind of fix, its sources, the satellites used and visible, and every signal GPSd reports with its constellation and signal ID (keeping multi-band signals such as L1 and L2 separate).
`extended_fix` | `gps_msgs/GPSFix` | With `publish_extended_fix`, the default on every distro but Rolling. Will be deprecated in a future release in favor of `gnss_fix` and `gnss_status`, and warns when published. The current fix, with what `NavSatFix` cannot carry: track, speed and climb, the dilutions of precision, GPSd's uncertainty estimates, the receiver's time, and the satellites used and visible. A multi-band receiver's signals are merged into one entry per satellite, with the strongest signal's SNR.
`gpsd_raw` | `gps_msgs/GPSDRaw<MAJOR>v<MINOR>` | Only with `publish_gpsd_raw`. A near-verbatim mirror of GPSd's `gps_data_t`, in the message for the libgps API the package was built against.
`gpsd_json` | `gps_msgs/GPSDJson` | Only with `publish_gpsd_json`. Every report GPSd sends, as the raw JSON line.

Parameters
----------

Both components accept the following parameters. Some are used to configure GPSd, and others are used to work around quirks of GPSd with certain hardware. In general, `gpsd_client` attempts to retain the behavior of GPSd as much as possible, and deviate only to match ROS 2 conventions and robot needs.

Parameter | Type | Default | Description
:-------- | :--- | :------ | :----------
`host` | string | `localhost` | Hostname or address of the GPSd server to connect to.
`port` | int | `2947` | TCP port of the GPSd server.
`reconnect_interval` | double | `1.0` | Seconds between attempts to reconnect when GPSd is unreachable or goes away, as when it restarts. The node keeps retrying at this interval and resumes publishing once GPSd is back. A managed node retries only while active. `0` or less disables reconnecting, as in earlier releases.
`frame_id` | string | `gps` | `frame_id` set on the header of all published messages (`fix`, `gnss_fix`, `gnss_status`, `extended_fix`, `gpsd_raw`, and `gpsd_json`).
`publish_rate` | int | `10` | How often, in Hz, to poll GPSd and publish. Values `<= 0` fall back to 1 Hz, and values above `1000` to 1000 Hz, with a warning.
`use_gps_time` | bool | `true` | Stamp `NavSatFix` messages (`fix`) with the time reported by the GPS receiver instead of the current ROS time. Only `fix` is affected: `gnss_fix`, `gnss_status`, `extended_fix`, `gpsd_raw`, and `gpsd_json` headers are always stamped with the ROS time the report was read, while `GNSSFix.time` and `GPSFix.time` carry the receiver's time.
`check_fix_by_variance` | bool | `false` | Discard fixes whose reported uncertainties are not finite: `epx` and `epy` for a 2D fix, and `epv` as well for a 3D one. GPSd reports a status of OK even when there is no current fix, as long as there was one previously, and this rejects those stale results. Whether or not this is set, a fix whose covariance is published as known carries every uncertainty it needs. The one exception is a 2D fix's vertical variance, which is `NaN`, like its altitude.
`override_augmentation_source` | bool | `false` | When GPSd reports a DGPS fix, always report it as an SBAS fix, whether or not a satellite with an SBAS ID was used in the solution. Useful for receivers that apply SBAS corrections without listing the SBAS satellite in their skyview. Affects `NavSatFix`, `GNSSFix`/`GNSSStatus`, and `GPSFix` status.
`uncertainty_to_sigma` | double | `1.96` | Divisor applied to GPSd's position uncertainties (`epx`/`epy`/`epv`, in meters) to obtain a standard deviation, which is then squared into the position covariance of `fix`, `gnss_fix`, and `extended_fix`. GPSd does not specify the confidence level of its uncertainties: its own estimates are intended as 95% figures (matching the default of `1.96`), while some drivers pass through the receiver's figure unscaled. Use `1.0` for a receiver that reports standard deviations, or for a conservative covariance. Non-finite or non-positive values fall back to `1.96` with a warning.
`legacy_fix_semantics` | bool | `false` | Publish as releases before `v4.0.0` did: `fix`'s position covariance holds GPSd's uncertainties in meters instead of variances, and `extended_fix` reports dead-reckoned, simulated, and time-only fixes as `STATUS_FIX` with a GPS source (instead of `STATUS_DR_FIX`, `STATUS_SIM_FIX`, and `STATUS_TIME_FIX`) and puts `eph` in `err` instead of `err_horz`. `extended_fix`'s covariance and `gnss_fix` are unaffected. Logs a warning, and will be removed in a future release.
`publish_gnss` | bool | `true` on Rolling, else `false` | Publish `gps_msgs/GNSSFix` on `gnss_fix` and `gps_msgs/GNSSStatus` on `gnss_status`. They replace `extended_fix`: multi-band receivers, such as the u-blox F9P, report each signal they track separately, and `GPSStatus` can't say which signal an entry is, so `extended_fix` merges them, while `gnss_status` keeps them. The default is set when the package is built, from `ROS_DISTRO`, so a released distro never changes what it publishes.
`publish_extended_fix` | bool | `false` on Rolling, else `true` | Publish `gps_msgs/GPSFix` on `extended_fix`, which will be deprecated in a future release in favor of `gnss_fix` and `gnss_status`. Logs a warning saying so when set. Both this and `publish_gnss` can be set at once, to move subscribers over one at a time.
`publish_gpsd_raw` | bool | `false` | Also publish a near-verbatim mirror of GPSd's `gps_data_t` on `gpsd_raw`, in a message named after the libgps API this package was built against. Off by default: the message is much larger than `GPSFix`, and neither the publisher nor its parser is created unless this is set.
`publish_gpsd_json` | bool | `false` | Publish every report GPSd sends on `gpsd_json`, as the raw JSON line. This contains much more than the information published on `gpsd_raw`, such as RTCM and SUBFRAME data. Only AIS information from GPSd is intentionally omitted.

These node defaults can be overridden by setting a parameter. The file `config/gpsd_client.yaml` contains these parameters as well, with the defaults for the distro the package was built for, and the launch file `gpsd_client-launch.py` loads it. The launch file also takes `publish_gnss` and `publish_extended_fix` as arguments:

```bash
ros2 launch gpsd_client gpsd_client-launch.py publish_gnss:=true
```

Raw GPSd Details
----------------

With `publish_gpsd_raw` set, `gpsd_client` publishes everything GPSd reports on `gpsd_raw`, as close to verbatim as a ROS message allows. The type is named after the GPSd C API the package compiled against, `gps_msgs/GPSDRaw<MAJOR>v<MINOR>`. `publish_gpsd_json` adds `gpsd_json`, carrying every report as the raw JSON line generated by GPSd, including the RTCM and SUBFRAME information.

These messages are complex due to the volume of information contained within them and how C structs and unions are mapped to ROS 2 message datatypes. There are also bugs and quirks in different GPSd versions that further complicate this translation. For more information, see:

* [docs/gpsd-raw-message-structure.md](https://github.com/swri-robotics/gps_umd/blob/ros2-devel/docs/gpsd-raw-message-structure.md): message layout and what changes between API versions
* [docs/gpsd-quirks.md](https://github.com/swri-robotics/gps_umd/blob/ros2-devel/docs/gpsd-quirks.md): GPSd behaviors worth knowing before subscribing

Disclaimer
----------

This project is not affiliated with the GPSd project. `gpsd_client` uses the GPSd library as an interface to GPS receivers but is not a part of the GPSd project itself.
