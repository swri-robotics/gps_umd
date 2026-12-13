# Structure of the raw GPSd messages

`gpsd_client` mirrors GPSd's `struct gps_data_t` into ROS 2 messages. This
document describes the layout of those messages and how they vary across GPSd C
API versions. For the GPSd behaviors that shape this mapping, see
[gpsd-quirks.md](gpsd-quirks.md).

## One message type per API version

GPSd changes `gps_data_t` between API versions by moving members between
structs, renaming them, and changing field signedness. Because a single ROS
message cannot represent all of those layouts, `gps_msgs` provides one message
type per API `(MAJOR, MINOR)` pair, named `GPSDRaw<MAJOR>v<MINOR>`.

`gpsd_client` selects the type matching the `gps.h` it was compiled against and
publishes `gps_msgs/GPSDRaw<MAJOR>v<MINOR>`. For example, building against GPSd
3.27.5 publishes `GPSDRaw16v1`, and building against GPSd 3.20 publishes
`GPSDRaw9v0`.

Eleven pairs are supported, from 9.0 through 17.0. `GPSD_API_MAJOR_VERSION`
skips 15 (no GPSd revision ever used it), so there is no `GPSDRaw15v0`.

Using distinct types per version also prevents silent type mismatches across API
changes. For example, `satellites_visible` and `devices_ndevices` are `int32`
through API 16.1 and `uint32` from API 17.0. Separate message types ensure a
subscriber built for one API version cannot misread messages from another.

## Top-level layout

Each `GPSDRaw<MAJOR>v<MINOR>` message is flat: it contains a `std_msgs/Header`,
the `set` report mask, and every reachable field from `gps_data_t` at the top
level. No project-defined sub-messages are nested inside it (only `std_msgs` and
`builtin_interfaces` types).

It mirrors the parts of `gps_data_t` that a socket client can populate via
`libgps`. Report classes that `libgps` cannot decode are published on
`gpsd_json` instead.

Message size ranges from 166 fields at API 9.0 to 277 fields at API 17.0. Keeping
each API version in a single flat message avoids generating hundreds of nested
sub-message types per version.

```mermaid
graph LR
  RAW["GPSDRaw&lt;M&gt;v&lt;N&gt;<br/>one flat message"]

  RAW --> SCA["scalars<br/>fix_latitude, dop_hdop,<br/>gst_lat_err_deviation, toff_real"]
  RAW --> GRP["parallel-array groups<br/>skyview_*, devices_list_*,<br/>imu_*, raw_meas_*"]
  RAW --> UNI["union arms, scalars<br/>gated by set<br/>version_*, osc_*, error"]
  RAW --> MASK["set<br/>the report mask"]

  JSON["gpsd_json<br/>GPSDJson: Header + string<br/>every report, unversioned"]
```

The boxes under `GPSDRaw` represent field groups on the message itself rather
than separate nested message types.

### Field naming

Each field name is the path of C **member names** from `gps_data_t` to the leaf,
joined with `_` and converted to `snake_case`. Struct type names and array
subscripts are omitted:

| Read from `gps_data_t in` | Field |
|---|---|
| `in.fix.time` | `fix_time` |
| `in.skyview[i].elevation` | `skyview_elevation` |
| `in.raw.meas[i].svid` | `raw_meas_svid` |
| `in.attitude.timeTag` | `attitude_time_tag` |

Because names come from member paths rather than struct types, `fix_` comes from
`gps_data_t::fix` (not `gps_fix_t`), and two members of the same struct type
produce distinct prefixes: `attitude` and `imu[]` are both `attitude_t`, so
their leaves become `attitude_*` and `imu_*`.

Path prefixes are required to avoid collisions: flattening to bare leaf names
produces 63 name collisions in a single API version (fields such as `time`,
`status`, `temp`, and `alt_hae` appear in multiple structs).

### Arrays of structs become parallel arrays

Each array of structs in `gps_data_t` is flattened into parallel scalar arrays,
one per struct member. There are four groups:

| Group | Length |
|---|---|
| `skyview_*` | `satellites_visible` |
| `devices_list_*` | `devices_ndevices` |
| `imu_*` | entries before the first empty `imu_msg` |
| `raw_meas_*` | `meas[]` entries with a usable `svid` |

Every array within a group has the same length, and index `i` refers to the same
satellite, device, or measurement across all arrays in the group. The generated
fill code resizes and populates each group in a single loop so lengths stay
aligned.

```cpp
for (size_t i = 0; i < msg.skyview_prn.size(); ++i) {
  use(msg.skyview_prn[i], msg.skyview_elevation[i], msg.skyview_used[i]);
}
```

GPSd sizes `skyview` as a fixed array of 140, 184, or 230 entries and reports
the valid count separately; only the valid entries are published.

Note that `skyview_time` is not part of the `skyview_*` parallel-array group. It
maps to `gps_data_t::skyview_time`, a scalar timestamp for the report, whereas
the array fields come from `skyview[]`.

### Union arms are scalar fields gated by `set`

`gps_data_t` contains an anonymous union where each report populates at most one
arm. Those members are represented as ordinary scalar fields (`version_release`,
`osc_delta`, `error`, etc.) instead of 0-or-1 arrays, since the `set` mask
already indicates which arm is active.

These are the only fields whose validity depends on the `set` mask; all other
fields are populated on every report:

| Prefix | Read only when | Fields | Gated on |
|---|---|---|---|
| `raw_*` (incl. `raw_meas_*`) | `SET_RAW` | 17 | every version |
| `version_*` | `SET_VERSION` | 5 | every version |
| `osc_*` | `SET_OSCILLATOR` | 4 | every version |
| `error` | `SET_ERROR` | 1 | every version |
| `gst_*` | `SET_GST` | 8 | **API 9.0 – 13.0 only** |
| `attitude_*` | `SET_ATTITUDE` | 22 | **API 9.0 – 11.0 only** |

That totals 57 gated fields at API 9.0, 35 from API 12.0, and 27 from API 14.0
onward.

```cpp
if (msg.set & gps_msgs::msg::GPSDRaw16v1::SET_OSCILLATOR) {
  use(msg.osc_delta);  // valid only when SET_OSCILLATOR is set
}
```

The parser constructs a fresh message for each report and only copies a union
arm when its mask bit is set, so reading an inactive arm yields default values
(`0` or `""`) rather than stale data from an earlier report. The parser must
guard these reads because accessing an inactive C union member is undefined
behavior.

#### Version-dependent union membership

Two members moved out of the union in later GPSd versions without changing field
names:

* **`attitude_*`** is inside the union on API 9.0 – 11.0 and a standalone member
  from API 12.0 onward.
* **`gst_*`** is inside the union on API 9.0 – 13.0 and a standalone member from
  API 14.0 onward.

On newer versions these fields are populated on every report and do not require
a mask check. Subscribers that support multiple versions can always check the
mask bit, since GPSd still sets it when the data is present.

The generator determines union membership directly from `gps.h` at each
revision, and a unit test re-scans `gps_data_t`'s union to verify that every
published arm is guarded.

`ais` and `navdata` are union arms that `gps_umd` does not publish. `SET_AIS` is
still defined in the mask constants so subscribers can detect when GPSd decoded
AIS data.

### RTCM and subframe travel as raw JSON

`GPSDRaw` omits `rtcm2`, `rtcm3`, and `subframe`. Generating typed messages for
those three unions previously accounted for 684 of roughly 905 generated types
(76% of the package). When `publish_gpsd_json` is enabled, `gpsd_client` instead
publishes every GPSd report as a raw JSON line on `gpsd_json`.

This also provides more coverage than the typed path. `libgps` decodes 17 report
classes and drops the rest, so `gps_data_t::subframe` is never populated in a
client. Because `gps_read()` copies the JSON line into the caller's buffer
before `gps_unpack()` runs, `SUBFRAME` reports still arrive on `gpsd_json`. In
testing against `ublox-ned-m8t-sbfrx3`, 438 of 443 forwarded lines were
`SUBFRAME` reports while `SET_SUBFRAME` was never set on typed reports.

`GPSDRaw` still copies the `set` mask verbatim, so `msg.set & SET_RTCM3`
indicates that GPSd decoded an RTCM3 correction even though the payload is
omitted.

### `GPSDJson` is unversioned

```
std_msgs/Header header   # stamped when gps_read() returned the line
string json              # one GPSd report, verbatim
```

Because `GPSDJson` carries an opaque JSON string rather than a versioned struct
layout, a single unversioned message type works across all GPSd versions. Each
report is published once and stamped when it is read, rather than sampled once
per publish cycle.

### AIS is omitted

`struct ais_t` is out of scope and no message carries it. `SET_AIS` remains
defined so `msg.set & SET_AIS` indicates when GPSd decoded AIS data.

## Changes across API versions

| API | 9.0 | 9.1 | 10.0 | 10.1 | 11.0 | 12.0 | 13.0 | 14.0 | 16.0 | 16.1 | 17.0 |
|---|---|---|---|---|---|---|---|---|---|---|---|
| Fields | 166 | 191 | 198 | 198 | 198 | 228 | 249 | 270 | 274 | 274 | 277 |

New fields appear as GPSd adds struct members (for example, `log_*` at 9.1,
`imu_*` at 12.0, `fix_base_*` at 13.0, `source_spec` at 14.0, and
`fix_magnetic_dev` and `dev_path_obf` at 17.0). Because field names encode their
member path, a member moving between structs renames its field and surfaces as a
compile-time error when upgrading API versions.

## Fields that move between versions

| Member | 9.0 – 9.1 | 10.0+ |
|---|---|---|
| Fix status | `status` | `fix_status` |

| Member | 9.0 – 11.0 | 12.0+ |
|---|---|---|
| `attitude` | union arm (`attitude_*`, gated by `set`) | standalone member, plus the `imu_*` group |

## Reading the `set` mask

`set` is GPSd's report mask copied verbatim. Test it against the `SET_*`
constants defined on the message:

```cpp
if (msg.set & gps_msgs::msg::GPSDRaw16v1::SET_LATLON) {
  // fix.latitude and fix.longitude belong to this report
}
```

The constant names reverse GPSd's spellings (`LATLON_SET` becomes `SET_LATLON`)
because `gps.h` defines the original names as preprocessor macros, which would
collide with generated message constants whenever both headers are included.
GPSd assigns mask bits append-only, so mask checks port across versions even
when the message type changes. See [gpsd-quirks.md](gpsd-quirks.md) for the
caveat regarding stale union bits in `set`.

Bitmask constants are written in hexadecimal with their bit position in comments
because `rosidl` only accepts numeric literals (expressions such as `1 << 4` are
not valid in `.msg` files). `SET_HIGHEST_BIT` is written in decimal because it
is the bit index rather than a mask.

## Enumerated and bitfield constants

Four fields hold values that GPSd defines as macros. The generated message
exports matching constants so subscribers do not need to include `gps.h`:

| Field | Constants | Kind |
|---|---|---|
| `fix_mode` | `FIX_MODE_NOT_SEEN`, `FIX_MODE_NO_FIX`, `FIX_MODE_2D`, `FIX_MODE_3D` | enumeration |
| `fix_status` | `FIX_STATUS_*` (`GPS`, `DGPS`, `RTK_FIX`, `RTK_FLT`, `DR`, `GNSSDR`, `TIME`, `SIM`, `PPS_FIX`, `UNK`) | enumeration |
| `fix_ant_stat` | `FIX_ANT_UNK/OK/OPEN/SHORT`, and `FIX_ANT_PWR_UNK/OFF/ON` | two enumerations |
| `dev_flags`, `devices_list_flags` | `DEV_FLAG_GPS`, `DEV_FLAG_RTCM2`, `DEV_FLAG_RTCM3`, `DEV_FLAG_AIS` | **bitfield** |

```cpp
if (msg.dev_flags & gps_msgs::msg::GPSDRaw16v1::DEV_FLAG_RTCM3) {
  // this device has produced RTCM3
}
if (msg.fix_mode == gps_msgs::msg::GPSDRaw16v1::FIX_MODE_3D) {
  // 3D fix
}
```

`DEV_FLAG_*` constants are hexadecimal bitmasks; the enumerations are decimal.

The `FIX_` and `DEV_FLAG_` prefixes avoid colliding with `gps.h` macros
(`STATUS_GPS`, `MODE_3D`, `SEEN_GPS`, `ANT_OK`) in translation units that
include both headers.

Available constants depend on the API version: `ANT_*` arrived during API 14,
`ANT_PWR_*` arrived during API 16, and API 9–11 use GPSd's older status names
(`FIX_STATUS_FIX`, `FIX_STATUS_DGPS_FIX`, `FIX_STATUS_NO_FIX`) where API 12+
uses `FIX_STATUS_GPS`, `FIX_STATUS_DGPS`, and `FIX_STATUS_UNK` (with the same
numeric values). Generated `static_assert` checks verify every constant against
its `gps.h` macro at compile time.

## Generation

`tools/generate_raw_msgs.py` reads GPSd's `gps.h` at one pinned revision per API
pair and writes the `.msg` files, C++ fill code, and CI workflows. Run it with
`--check` to verify the checked-in files match what it generates.

* [adding-a-gpsd-api-version.md](adding-a-gpsd-api-version.md): procedure when
  GPSd bumps its API
