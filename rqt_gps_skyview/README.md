# rqt_gps_skyview

An `rqt` GUI plugin that renders a polar GNSS satellite skyview, signal-to-noise ratio (SNR) bar chart, and sortable satellite status table from `gps_msgs/msg/GPSFix` and `gps_msgs/msg/GPSStatus` topics.

![rqt_gps_skyview screenshot](doc/skyview_screenshot.png)

> **Note:** `sensor_msgs/msg/NavSatFix` does not carry per-satellite positions or SNRs, so this plugin subscribes to `gps_msgs/msg/GPSFix` (published by `gpsd_client` on `/extended_fix` by default) and `gps_msgs/msg/GPSStatus`.

This package is intentionally kept outside the `gps_umd` metapackage so headless robots installing `gps_umd` do not pull in Qt/rqt GUI dependencies.

## Features

- **Polar skyplot**: Equidistant projection with 0°/30°/60°/90° elevation rings and 30° azimuth spokes (North up, clockwise). Filled circular markers denote satellites used in the fix; smaller outlined rounded-square markers denote visible but unused satellites.
- **SNR bar chart**: Live C/N0 bar chart synchronized with skyplot and table selection.
- **Satellite table**: Sortable table showing PRN, inferred constellation (from NMEA/GPSd PRN ranges), used flag, elevation, azimuth, and SNR.
- **Color modes**: Switch between SNR signal-strength bands and inferred GNSS constellation colors.
- **Light/dark theming & high-DPI**: Supports `System`, `Light`, and `Dark` themes, adapts live to OS color scheme and host `rqt` palette changes, and rescales layout, skyplot, SNR chart, and table metrics dynamically on DPI and font changes.
- **Sky tracks**: Optional historical trail overlay showing satellite paths across the sky.
- **Fix summary**: Displays fix status badge, used/visible counts, message rate/age, and (for `GPSFix`) position, HDOP/VDOP/PDOP, and reported GPS time (UTC).
- **Flexible topic discovery & QoS**: Automatically discovers `GPSFix` and `GPSStatus` topics, connects to both `RELIABLE` and `BEST_EFFORT` publishers, and waits automatically if a topic passed on the command line starts publishing later.

## Usage

Run standalone:

```bash
ros2 run rqt_gps_skyview rqt_gps_skyview
```

Or pre-select a topic (such as `gpsd_client`'s default `/extended_fix`):

```bash
ros2 run rqt_gps_skyview rqt_gps_skyview --topic /extended_fix
```

Or open inside `rqt` via **Plugins → Visualization → GPS Skyview**.

### Example Launch with `gpsd` and `gpsd_client`

Launch `gpsd` on a serial receiver, start `gpsd_client`, and open the skyview together:

```bash
ros2 launch rqt_gps_skyview skyview_gpsd_example.launch.py device:=/dev/ttyACM0
```

If `gpsd` is already running, omit `device`:

```bash
ros2 launch rqt_gps_skyview skyview_gpsd_example.launch.py
```
