gps_tools
=========

Nodes and libraries for working with GPS fixes: translating between `sensor_msgs/NavSatFix` and [`gps_msgs/GPSFix`](https://github.com/swri-robotics/gps_umd/blob/ros2-devel/gps_msgs/msg/GPSFix.msg), live or in recorded bags, and converting fixes to and from UTM odometry.

It is part of [gps_umd](https://github.com/swri-robotics/gps_umd). In ROS 1 this functionality was in the `gps_common` package.

NavSatFix vs. GPSFix
--------------------

The node `fix_translator` converts [sensor_msgs/NavSatFix](https://docs.ros.org/en/rolling/p/sensor_msgs/msg/NavSatFix.html) messages to `gps_msgs/GPSFix` messages and vice versa. It reads NavSatFix on `navsat_fix_in` and publishes GPSFix on `gps_fix_out`, and reads GPSFix on `gps_fix_in` and publishes NavSatFix on `navsat_fix_out`. Remap whichever direction you need.

### Translate from NavSatFix to GPSFix

```bash
ros2 run gps_tools fix_translator --ros-args \
  -r navsat_fix_in:=YOUR_NAVSATFIX_TOPIC -r gps_fix_out:=YOUR_GPSFIX_TOPIC
```

### Translate from GPSFix to NavSatFix

```bash
ros2 run gps_tools fix_translator --ros-args \
  -r gps_fix_in:=YOUR_GPSFIX_TOPIC -r navsat_fix_out:=YOUR_NAVSATFIX_TOPIC
```

### From a launch file

`fix_translator.launch.py` takes one launch argument per topic. By default it translates NavSatFix on `fix` to GPSFix on `gps_fix`:

```bash
ros2 launch gps_tools fix_translator.launch.py navsat_fix_in:=fix gps_fix_out:=gps_fix
```

### Converting recorded bags

`bag_converter` does the same conversion offline. It writes a copy of a bag in which every NavSatFix topic is a GPSFix topic and every GPSFix topic a NavSatFix one, at the same timestamps. Every other topic is copied unchanged, and the input bag is never modified.

```bash
ros2 run gps_tools bag_converter INPUT_BAG OUTPUT_BAG
```

`--topics` converts only the named topics, and `--storage-id` (`sqlite3` or `mcap`) picks the output format, which otherwise matches the input's.

The conversions themselves are in the Python module `gps_tools.gps_message_converter`, as `navsatfix_to_gpsfix()` and `gpsfix_to_navsatfix()`.

UTM Odometry
------------

Two components convert between fixes and `nav_msgs/Odometry` in UTM coordinates. Load them into a container, or run one on its own:

```bash
ros2 component standalone gps_tools gps_tools::UtmOdometryComponent
```

### gps_tools::UtmOdometryComponent

Subscribes to `fix` (`sensor_msgs/NavSatFix`) and publishes the position as UTM easting, northing and altitude on `odom` (`nav_msgs/Odometry`). Fixes with no fix status, no position or a zero stamp are skipped. The position covariance is copied into the odometry's. A covariance the fix marks as unknown becomes `NaN` rather than zeros, which a filter would read as a perfectly known position. A 2D fix keeps its horizontal variances and its `NaN` vertical one.

Parameter | Type | Default | Description
:-------- | :--- | :------ | :----------
`frame_id` | string | `""` | `frame_id` of the odometry. Empty copies the fix's.
`child_frame_id` | string | `""` | `child_frame_id` of the odometry.
`append_zone` | bool | `false` | Append the UTM zone to the `frame_id`, as `<frame_id>/utm_<zone>`.
`rot_covariance` | double | `99999.0` | Variance given to the roll, pitch and yaw, which a fix does not measure.

### gps_tools::UtmOdometryToNavSatFixComponent

The reverse: subscribes to `odom` (`nav_msgs/Odometry`) and publishes the position as a `fix` (`sensor_msgs/NavSatFix`) with `STATUS_FIX`. The covariance type is worked out from the odometry's position covariance. All `NaN` is unknown, a diagonal matrix is `COVARIANCE_TYPE_DIAGONAL_KNOWN`, and anything else is `COVARIANCE_TYPE_KNOWN`.

Parameter | Type | Default | Description
:-------- | :--- | :------ | :----------
`zone` | string or int | unset | UTM zone of the odometry, such as `"14R"`. A zone number alone defaults to the northern hemisphere. When unset, the zone is read from a `frame_id` ending in `/utm_<zone>` (as `append_zone` writes it), and that suffix is stripped from the fix's `frame_id`.
`frame_id` | string | `""` | `frame_id` of the fix. Empty uses the odometry's.

C++ Library
-----------

`gps_tools/conversions.hpp` provides the UTM conversions in the `gps_tools` namespace, `LLtoUTM()` and `UTMtoLL()`, in the `gps_tools_conversions` library. `gps_tools/conversions.h` is deprecated and includes `conversions.hpp`.
