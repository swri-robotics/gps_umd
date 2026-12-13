# GPSd quirks and how `gpsd_client` handles them

GPSd and `libgps` have several behaviors that affect how `gpsd_client` is
implemented and how subscribers should interpret its messages. Each section
below describes what GPSd does and how this repository handles it.

For the resulting `GPSDRaw` message layout, see
[gpsd-raw-message-structure.md](gpsd-raw-message-structure.md).

---

## An API version pair covers multiple header layouts

**GPSd:** `GPSD_API_MAJOR_VERSION` and `GPSD_API_MINOR_VERSION` change less
often than `gps.h` does, so multiple releases can share an API pair while having
different struct definitions. For example, GPSd 3.24, 3.25, and 3.26.1 all
report API 14.0, yet 3.24 has neither `gps_data_t::source` nor the `rtcm3_4076`
union arm, 3.25 adds `source`, and 3.26.1 adds `rtcm3_4076` and `gps_clear_gst()`.

**Here:** `gpsd_client` does not use version comparisons to test whether a
struct member exists. Generated fill code uses `if constexpr` with
`GPSD_DEFINE_HAS_MEMBER` traits, and CMake uses `check_struct_has_member` or
`check_cxx_symbol_exists` when preprocessor conditionals are needed for tests.
CI also builds against GPSd 3.24 and 3.25 in addition to the reference revisions
to verify compatibility across intra-version header changes.

## `libgps` decodes fewer report classes than GPSd emits

**GPSd:** `libgps_json.c` decodes `AIS`, `ATT`, `DEVICE`, `DEVICES`, `ERROR`,
`GST`, `IMU`, `OSC`, `PPS`, `RAW`, `RTCM2`, `RTCM3`, `SKY`, `TOFF`, `TPV`,
`VERSION`, and `WATCH`. Through 3.27.5, it silently ignores any other report
class (such as `SUBFRAME`).

Starting in 3.28 (API 17), `gps_unpack()` returns `-1` for any line it cannot
decode (an unknown class or a rejected JSON report), and `gps_read()` propagates
that `-1` to the caller. This is the same `-1` return value used when GPSd
closes the connection.

**Here:** The `gpsd_json` topic preserves every report. `gps_read()` copies the
JSON line into the caller's buffer before `gps_unpack()` runs, so reports reach
`gpsd_json` even when `libgps` cannot decode them into `gps_data_t`. For
example, replaying `ublox-ned-m8t-sbfrx3` produced 438 `SUBFRAME` lines out of
443 forwarded messages on `gpsd_json`, while `SUBFRAME_SET` was never set on
typed reports.

Because `libgps` does not populate `subframe`, `GPSDRaw` omits it and
`gps_data_t::log` remains unpopulated. An end-to-end test checks both sides:
`SUBFRAME` present on `gpsd_json` and absent from the typed mask.

To handle GPSd 3.28's `-1` return value without treating undecodable reports as
disconnects, `gpsd_client` clears its line buffer before each `gps_read()`.
Because `libgps` only copies into that buffer when a complete line has been
read (after all disconnect paths), `-1` with an empty buffer indicates a
disconnect, while `-1` with a populated buffer is treated as a normal undecoded
report.

## `libgps` decodes `TOFF` into `pps` on GPSd <= 3.24

**GPSd:** Through 3.24, the `TOFF` branch of `libgps_json_unpack()` calls
`json_pps_read()` instead of `json_toff_read()`. As a result, `TOFF` reports are
written into `gps_data_t::pps`, `gps_data_t::toff` stays zeroed, and `TOFF_SET`
is still set. A `PPS` report immediately followed by a `TOFF` report overwrites
`::pps` while both `PPS_SET` and `TOFF_SET` appear set. GPSd 3.25 fixed this.

**Here:** The `TOFF` unit tests populate `gps_data_t` directly to verify the
fill code instead of round-tripping through `libgps`'s JSON parser. The `PPS`
tests continue to test the JSON path. Because 3.24 and 3.25 share API 14.0 and
both define `toff` and `pps`, neither version checks nor struct probes can
distinguish this behavior at compile time.

## `set` retains union bits across later reports

**GPSd:** The `TPV` handler overwrites `set` (clearing old bits), whereas the
`SKY` handler only ORs its own bits into `set`. After an `RTCM3` report,
`SET_RTCM3` and its union arm remain set across subsequent `SKY` reports until a
later report clears `set`. This can produce combinations that no single report
emits, such as `SET_RTCM3` and `SET_SATELLITE` together.

**Here:** `gpsd_client` publishes `gpsd_json` once per report directly from
`gps_read()`'s buffer, independent of `set`. `GPSDRaw` copies `set` verbatim so
the raw topic matches `libgps` directly; subscribers checking union bits on
`GPSDRaw` should account for this behavior. Non-union bits (`SET_LATLON`,
`SET_ALTITUDE`, `SET_SATELLITE`, etc.) are unaffected.

## Union membership differs from `UNION_SET` and changes by version

**GPSd:** Two issues affect `gps_data_t`'s anonymous union:

1. `UNION_SET` includes `TOFF_SET` and `PPS_SET`, even though `toff` and `pps`
   are ordinary struct members outside the union.
2. Members move out of the union across versions without changing name or type:
   `attitude` is in the union through API 11.0 and outside from API 12.0; `gst`
   is in the union through API 13.0 and outside from API 14.0.

Reading an inactive union member is undefined behavior in C++, so which fields
require a `set` mask check depends on the API version.

**Here:** The generator determines union membership by parsing `gps.h` at each
reference revision rather than using `UNION_SET` or a hard-coded list. Generated
fill code guards only the actual union arms on `gps_data_t::set`, and a unit
test re-scans `gps.h` to ensure no published union arm is copied unguarded. See
[gpsd-raw-message-structure.md](gpsd-raw-message-structure.md) for the list of
gated fields.

## `gps_read()` ignores the caller's buffer length

**GPSd:** `gps_read(gpsdata, message, message_len)` overwrites `message_len`
with the length of the JSON line it found and `memcpy`s that many bytes into
`message`, without bounding the copy to the caller's buffer size.

**Here:** `gpsd_client` allocates its message buffer from
`GPS_JSON_RESPONSE_MAX` with headroom rather than relying on `message_len` for
bounds checking.

## `libgps` 3.28 drops buffered data when its receive buffer fills

**GPSd:** In 3.28, after extracting one line from its receive buffer,
`gps_sock_read()` clears the remaining buffered data if the buffer was full
before that line was removed (`sizeof(buffer) <= waiting + response_length`,
from GPSd commit `59efffe0`). Because `recv()` requests the exact free space, a
large burst fills the 20480-byte buffer completely and discards queued reports,
causing the next read to start mid-line. Versions 3.27.5 and earlier only clear
an empty buffer. GPSd master fixed this in commit `35f77a2f` (2026-12-05, GPSd
issue 437), which is not yet in a tagged release.

Receivers that emit large bursts hit this frequently. For example, a u-blox
ZED-F9P sends multiple `SKY` reports per epoch with ~50 satellites each; in a
30-second capture through 3.28, only 14 of ~200 `SKY` reports carrying
satellites arrived, alongside 30 partial lines. The `gpsfake` replays are too
small to trigger this bug.

**Here:** `gpsd_client` cannot recover reports dropped inside `libgps`, but it
stays connected through them. Partial lines return from `gps_read()` either as
an ignored line or as `-1` with the fragment in the buffer, neither of which
triggers a disconnect (see above). The skyview cache retains the last complete
satellite list across most gaps. Partial lines still appear on `gpsd_json`, so
JSON subscribers should handle malformed lines. `tools/test_against_hardware.py`
is the test that exposes this issue.

## Empty `skyview` with non-zero `satellites_used`

**GPSd:** Some receivers send DOP-only updates without a satellite list. GPSd
forwards these as a `SKY` report containing `hdop`/`uSat` and no `satellites`
array. `libgps` clears its `skyview` array and drops `SATELLITE_SET`, while
parsing `uSat` into `satellites_used` (GPSd 3.26.1+).

**Here:** `GPSDRaw` mirrors this state directly:

```
satellites_visible : 0
satellites_used    : 12
skyview            : []
set & SET_SATELLITE: false
```

Check `SET_SATELLITE` before assuming a `GPSDRaw` message includes a skyview:

```cpp
if (msg.set & gps_msgs::msg::GPSDRaw16v1::SET_SATELLITE) {
  // skyview and satellites_visible describe this report
}
```

On older GPSd versions without `uSat`, `libgps` returns before resetting
`satellites_used`, so that count may be stale.

## Multi-band receivers report per-signal entries

**GPSd:** Multi-band receivers (such as a u-blox ZED-F9P tracking GPS L1 C/A and
L2 CL) report each tracked signal as its own `SKY` entry with the same `PRN`,
`el`, and `az` but different `sigid` and `ss`. For example, a report with 11
entries may represent 7 satellites. `libgps` sets `satellites_visible` and
`satellites_used` to signal counts rather than satellite counts. When `svid` is
0, `gnssid` and `sigid` are undefined.

**Here:** Because `GPSStatus` has no signal identifier field, `extended_fix`
merges entries with the same PRN into one entry using the strongest SNR (marked
used if any signal is used) and reports satellite counts. `gnss_fix` and
`gnss_status` (`GNSSStatus`) keep each signal as a `GNSSSignal` with its
`gnss_id` and `signal_id` (setting `GNSS_ID_UNKNOWN` and `SIGNAL_ID_UNKNOWN`
when `svid` is 0), while also counting unique satellites. `gpsd_raw` mirrors the
entries as GPSd reported them.

## Arrays without explicit counts

**GPSd:** `rawdata_t::meas[]` and `gps_data_t::imu[]` have no companion length
field. GPSd marks unused `meas[]` entries with `svid` equal to 0 or 255, and
terminates `imu[]` at the first entry with an empty `msg` string.

**Here:** The raw parser applies the same conventions: filtering `meas[]` by
valid `svid` and stopping `imu[]` at the first empty `msg`.

## `gps.h` macros collide with ROS message constants

**GPSd:** `gps.h` defines report masks, status values, and constellation IDs as
preprocessor macros (`LATLON_SET`, `STATUS_FIX`, `GNSSID_GPS`, etc.). Including
`gps.h` alongside generated ROS headers would expand those macros inside the
message constant definitions.

**Here:** `GPSDRaw` reverses mask constant names (`LATLON_SET` becomes
`SET_LATLON`), and `GNSSSignal` names constellation constants `GNSS_ID_GPS`,
`GNSS_ID_SBAS`, etc. A compile-time test includes `<gps.h>` before the generated
message headers to prevent regressions.

GPSd has also renamed status macros between releases (`STATUS_FIX` and
`STATUS_DGPS_FIX` became `STATUS_GPS` and `STATUS_DGPS`). Code in `gpsd_client`
checks for them with `#ifdef` rather than version comparisons.

## `NaN` means unknown

**GPSd:** GPSd writes `NaN` into floating-point fields when a value is
unavailable.

**Here:** `gpsd_client` preserves `NaN` rather than substituting `0.0`, and unit
tests enforce this. Subscribers should check `std::isfinite` / `math.isnan`
before using numeric fields.

## Stale fix status after losing a fix

**GPSd:** Once GPSd has seen a fix, it can continue reporting an OK fix status
even after the current solution is lost, with `epx`, `epy`, and `epv` set to
`NaN`.

**Here:** Enabling `check_fix_by_variance` discards fixes where `epx` or `epy`
is non-finite (or `epv` is non-finite for a 3D fix). A 2D fix does not require a
finite `epv` because GPSd rarely provides vertical uncertainty without an
altitude. This parameter is off by default and never filters `gpsd_raw`.

## `GPSD_API_MAJOR_VERSION` skips 15

**GPSd:** The major API version jumps from 14 to 16; no release used 15.

**Here:** There is no `GPSDRaw15v0` message type.
