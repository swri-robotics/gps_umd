rqt_gnss_skyview
================

An `rqt` GUI plugin that renders a polar GNSS satellite skyview, signal-to-noise ratio (SNR) bar chart, and sortable satellite status table from `GNSSFix` and `GPSFix` topics.

![rqt_gnss_skyview screenshot](doc/skyview_screenshot.png)

> **Note:** `NavSatFix` does not carry per-satellite positions or SNRs, so this plugin subscribes to `GNSSFix` (published by `gpsd_client` on `/gnss_fix`, by default on Rolling or with `publish_gnss` set) or `GPSFix` (on `/extended_fix`, by default on released distros). It doesn't subscribe to `GNSSStatus` or `GPSStatus` topics such as `/gnss_status`: a status on its own has no position, DOPs or time for the summary, and the fix carries the same status. Choosing one shows a message saying so.

Features
--------

- **Polar skyplot**: Equidistant projection with 0°/30°/60°/90° elevation rings and 30° azimuth spokes (North up, clockwise). Filled circular markers denote satellites used in the fix; smaller outlined rounded-square markers denote visible but unused satellites.
- **SNR bar chart**: Live C/N0 bar chart synchronized with skyplot and table selection.
- **Satellite table**: Sortable table showing PRN, constellation (inferred from NMEA/GPSd PRN ranges unless the topic says), used flag, elevation, azimuth, and SNR.
- **Multi-band signals**: On a `GNSSFix` topic (`gpsd_client`'s `/gnss_fix`), each signal a satellite is tracked on gets its own table row, named in a Signal column (L1 C/A, L2 CL, E5b I, ...), and its own bar in the SNR chart, grouped under the satellite's PRN; the skyplot keeps one marker per satellite, whose tooltip lists its signals. `GPSFix` can't tell signals apart, so a PRN it lists more than once is shown once, with its strongest SNR.
- **Color modes**: Switch between SNR signal-strength bands and inferred GNSS constellation colors.
- **Sky tracks**: Optional historical trail overlay showing satellite paths across the sky.
- **Fix summary**: Displays fix status badge, used/visible counts, message rate/age, position, HDOP/VDOP/PDOP, and reported GPS time (UTC).
- **Flexible topic discovery & QoS**: Automatically discovers `GNSSFix` and `GPSFix` topics (preferring `GNSSFix`), connects to both `RELIABLE` and `BEST_EFFORT` publishers, and waits automatically if a topic passed on the command line starts publishing later.

Usage
-----

Run standalone:

```bash
ros2 run rqt_gnss_skyview rqt_gnss_skyview
```

Or pre-select a topic, such as `gpsd_client`'s `/gnss_fix`, which has the fix and shows a multi-band receiver's signals separately:

```bash
ros2 run rqt_gnss_skyview rqt_gnss_skyview --topic /gnss_fix
```

Or open inside `rqt` via **Plugins → Visualization → GNSS Skyview**.

### Example Launch with `gpsd` and `gpsd_client`

Launch `gpsd` on a serial receiver, start `gpsd_client`, and open the skyview together. The launch file asks `gpsd_client` for the GNSS messages (`publish_gnss`), whatever the distro's default, and opens the skyview on `/gnss_fix`:

```bash
ros2 launch rqt_gnss_skyview skyview_gpsd_example.launch.py device:=/dev/ttyACM0
```

If `gpsd` is already running, omit `device`:

```bash
ros2 launch rqt_gnss_skyview skyview_gpsd_example.launch.py
```

The launch file also accepts `topic` (default `/gnss_fix`), `launch_gpsd_client` (default `true`), and `gpsd` options when `device` is set: `port` (default `2947`), `gpsd_passive` (default `true`), `gpsd_speed` (default empty), and `gpsd_executable`.
