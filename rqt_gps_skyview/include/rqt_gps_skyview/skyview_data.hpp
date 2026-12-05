// *****************************************************************************
//
// Copyright (c) 2026, Southwest Research Institute® (SwRI®)
//
// Redistribution and use in source and binary forms, with or without
// modification, are permitted provided that the following conditions are met:
//     * Redistributions of source code must retain the above copyright
//       notice, this list of conditions and the following disclaimer.
//     * Redistributions in binary form must reproduce the above copyright
//       notice, this list of conditions and the following disclaimer in the
//       documentation and/or other materials provided with the distribution.
//     * Neither the name of the Southwest Research Institute® (SwRI®) nor the
//       names of its contributors may be used to endorse or promote products
//       derived from this software without specific prior written permission.
//
// THIS SOFTWARE IS PROVIDED BY THE COPYRIGHT HOLDERS AND CONTRIBUTORS "AS IS"
// AND ANY EXPRESS OR IMPLIED WARRANTIES, INCLUDING, BUT NOT LIMITED TO, THE
// IMPLIED WARRANTIES OF MERCHANTABILITY AND FITNESS FOR A PARTICULAR PURPOSE
// ARE DISCLAIMED. IN NO EVENT SHALL THE COPYRIGHT HOLDER OR CONTRIBUTORS BE LIABLE FOR ANY
// DIRECT, INDIRECT, INCIDENTAL, SPECIAL, EXEMPLARY, OR CONSEQUENTIAL DAMAGES
// (INCLUDING, BUT NOT LIMITED TO, PROCUREMENT OF SUBSTITUTE GOODS OR SERVICES;
// LOSS OF USE, DATA, OR PROFITS; OR BUSINESS INTERRUPTION) HOWEVER CAUSED AND
// ON ANY THEORY OF LIABILITY, WHETHER IN CONTRACT, STRICT LIABILITY, OR TORT
// (INCLUDING NEGLIGENCE OR OTHERWISE) ARISING IN ANY WAY OUT OF THE USE OF THIS
// SOFTWARE, EVEN IF ADVISED OF THE POSSIBILITY OF SUCH DAMAGE.
//
// *****************************************************************************

/// @file skyview_data.hpp
/// @brief Pure-C++ GNSS satellite data model, message parsers, polar projection,
///        and bounded sky-trail history used by rqt_gps_skyview widgets.

#ifndef RQT_GPS_SKYVIEW__SKYVIEW_DATA_HPP_
#define RQT_GPS_SKYVIEW__SKYVIEW_DATA_HPP_

#include <cstddef>
#include <cstdint>
#include <deque>
#include <map>
#include <optional>
#include <string>
#include <string_view>
#include <utility>
#include <vector>

#include <gps_msgs/msg/gps_fix.hpp>
#include <gps_msgs/msg/gps_status.hpp>

namespace rqt_gps_skyview
{

/// ROS 2 type name for gps_msgs/msg/GPSFix topics.
inline constexpr std::string_view kGpsFixMsgType = "gps_msgs/msg/GPSFix";

/// ROS 2 type name for gps_msgs/msg/GPSStatus topics.
inline constexpr std::string_view kGpsStatusMsgType = "gps_msgs/msg/GPSStatus";

/// Strategy used to color satellite markers, SNR bars, and table values.
enum class ColorMode
{
  Snr,            ///< Color by C/N0 signal-to-noise ratio quality band.
  Constellation   ///< Color by inferred GNSS constellation (GPS, GLONASS, etc.).
};

/// Lightweight sRGB color triplet (0-255 per channel) decoupled from Qt.
struct RgbColor
{
  uint8_t r{0};  ///< Red channel (0-255).
  uint8_t g{0};  ///< Green channel (0-255).
  uint8_t b{0};  ///< Blue channel (0-255).

  constexpr bool operator==(const RgbColor & other) const noexcept
  {
    return r == other.r && g == other.g && b == other.b;
  }

  constexpr bool operator!=(const RgbColor & other) const noexcept
  {
    return !(*this == other);
  }
};

// RGB tuples for SNR quality bands (dB-Hz), harmonized with Mapviz colors.
inline constexpr RgbColor kSnrColorNone{128U, 136U, 149U};    // No SNR / 0 dB
inline constexpr RgbColor kSnrColorWeak{229U, 72U, 77U};      // < 20 dB (Mapviz #e5484d)
inline constexpr RgbColor kSnrColorFair{227U, 152U, 42U};     // 20 - 29 dB
inline constexpr RgbColor kSnrColorGood{123U, 184U, 50U};     // 30 - 39 dB
inline constexpr RgbColor kSnrColorStrong{47U, 191U, 74U};    // >= 40 dB (Mapviz #2fbf4a)

/// Normalized state for a single visible GNSS satellite.
struct SatelliteInfo
{
  int32_t prn{0};                     ///< Satellite PRN identifier from GPSStatus.
  std::optional<int32_t> elevation;   ///< Elevation above horizon in degrees [0, 90].
  std::optional<int32_t> azimuth;     ///< Azimuth clockwise from North in degrees [0, 359].
  std::optional<int32_t> snr;         ///< Carrier-to-noise density ratio (dB-Hz), >= 0.
  bool used{false};                   ///< True when satellite is used in the navigation fix.
  std::string constellation;          ///< Inferred constellation name (e.g. "GPS", "Galileo").

  /// @return True when both elevation and azimuth are valid for polar skyplot rendering.
  bool has_position() const noexcept
  {
    return elevation.has_value() && azimuth.has_value();
  }
};

/// Immutable snapshot extracted from a single GPSFix or GPSStatus message.
struct SkyviewSnapshot
{
  std::string source_type;            ///< "GPSFix" or "GPSStatus".
  double stamp_sec{0.0};              ///< ROS message header timestamp in seconds.
  std::string frame_id;               ///< ROS message header frame_id.
  int16_t fix_status{0};              ///< Raw GPSStatus::status enum code.
  std::string fix_status_label;       ///< Human-readable fix status label (e.g. "RTK Fixed").
  std::string fix_status_level;       ///< Severity bucket for badge styling ("none", "good", ...).
  int satellites_used{0};             ///< Number of satellites used in the fix.
  int satellites_visible{0};          ///< Number of visible satellites reported.
  std::vector<SatelliteInfo> satellites;  ///< Per-satellite telemetry entries.
  double received_monotonic{0.0};     ///< Local steady-clock receipt time in seconds.
  std::optional<double> latitude;     ///< Latitude in degrees (GPSFix only, finite).
  std::optional<double> longitude;    ///< Longitude in degrees (GPSFix only, finite).
  std::optional<double> altitude;     ///< Altitude in meters (GPSFix only, finite).
  /// 2 or 3 for a live GNSS fix on a GPSFix topic: 3 when it has an altitude.
  std::optional<int> fix_dimension;
  std::optional<double> hdop;         ///< Horizontal DOP (GPSFix only, > 0).
  std::optional<double> vdop;         ///< Vertical DOP (GPSFix only, > 0).
  std::optional<double> pdop;         ///< Position DOP (GPSFix only, > 0).
  std::optional<double> gps_time;     ///< Receiver-reported GPS time in Unix seconds (GPSFix, > 0).
};

/// @return True when @p msg_type is a supported GPSFix or GPSStatus ROS 2 message type.
bool is_supported_msg_type(std::string_view msg_type);

/// Serialize a ColorMode to its settings key string ("snr" or "constellation").
std::string color_mode_to_string(ColorMode mode);

/// Parse a settings string into a ColorMode, defaulting to ColorMode::Snr.
ColorMode color_mode_from_string(std::string_view value);

/// @return Current steady-clock timestamp in seconds for rate and message-age tracking.
double monotonic_seconds();

/// Infer a GNSS constellation name from a GPSd / NMEA 0183 PRN number.
///
/// Because gps_msgs/GPSStatus carries integer PRNs without a separate GNSS ID
/// field, this maps conventional NMEA/GPSd PRN bands to constellation names.
std::string infer_constellation(int32_t prn);

/// @return Display RGB color for a constellation name (falls back to "Unknown" gray).
RgbColor constellation_rgb(std::string_view constellation);

/// @return Display RGB color for an optional C/N0 SNR value in dB-Hz.
RgbColor snr_to_rgb(std::optional<int32_t> snr);

/// @return Display RGB color for @p sat under the active @p color_mode.
RgbColor satellite_rgb(const SatelliteInfo & sat, ColorMode color_mode = ColorMode::Snr);

/// @return True for statuses that are a live GNSS fix (plain, augmented or RTK),
///         as opposed to no fix, dead reckoning, simulation or time-only.
bool is_gnss_fix_status(int16_t status);

/// @return Human-readable label for a gps_msgs/GPSStatus status code, prefixed
///         with "2D " or "3D " when @p fix_dimension is known for a GNSS fix
///         (e.g. "3D RTK Fixed").
std::string fix_status_label(int16_t status, std::optional<int> fix_dimension = std::nullopt);

/// @return Badge severity bucket ("none", "warn", "good", "augmented", or "rtk").
///         A 2D GNSS fix is "warn": it has no altitude.
std::string fix_status_level(int16_t status, std::optional<int> fix_dimension = std::nullopt);

/// Project (elevation, azimuth) in degrees onto 2D skyplot pixel coordinates.
///
/// Uses an equidistant polar projection:
/// - 90 deg elevation (zenith) maps to (@p center_x, @p center_y).
/// - 0 deg elevation (horizon) maps to distance @p radius from the center.
/// - 0 deg azimuth is North (up), increasing clockwise (90 deg East = right).
std::pair<double, double> polar_to_xy(
  double elevation_deg,
  double azimuth_deg,
  double center_x,
  double center_y,
  double radius);

/// Format a receiver-reported GPS Unix timestamp (seconds) as UTC text
/// ("YYYY-MM-DD HH:MM:SS UTC"), or an empty string when invalid/out of range.
std::string format_gps_time(double gps_time_sec);

/// Convert a gps_msgs/msg/GPSStatus message into a normalized SkyviewSnapshot.
///
/// @param msg Incoming GPSStatus message.
/// @param received_monotonic Optional steady-clock timestamp override (for tests).
SkyviewSnapshot snapshot_from_gps_status(
  const gps_msgs::msg::GPSStatus & msg,
  std::optional<double> received_monotonic = std::nullopt);

/// Convert a gps_msgs/msg/GPSFix message into a normalized SkyviewSnapshot.
///
/// Populates position and DOP fields when finite (and > 0 for DOPs), and inherits
/// satellite details from @c msg.status.
///
/// @param msg Incoming GPSFix message.
/// @param received_monotonic Optional steady-clock timestamp override (for tests).
SkyviewSnapshot snapshot_from_gps_fix(
  const gps_msgs::msg::GPSFix & msg,
  std::optional<double> received_monotonic = std::nullopt);

/// Default maximum number of historical sky-track samples retained per satellite PRN.
inline constexpr std::size_t kDefaultMaxTrailPoints = 120;

/// Bounded per-PRN sky path tracker for optional satellite motion trails.
class TrailHistory
{
public:
  /// (elevation_deg, azimuth_deg) sample in integer degrees.
  using TrailPoint = std::pair<int32_t, int32_t>;

  /// Copyable map from satellite PRN to its ordered historical trail points.
  using TrailMap = std::map<int32_t, std::vector<TrailPoint>>;

  /// @param max_points Maximum samples kept per PRN (clamped to at least 2).
  explicit TrailHistory(std::size_t max_points = kDefaultMaxTrailPoints);

  /// Append valid satellite positions from @p snapshot, skipping consecutive duplicates.
  void record(const SkyviewSnapshot & snapshot);

  /// Remove all recorded satellite trails.
  void clear();

  /// @return Snapshot copy of all recorded trails keyed by PRN.
  TrailMap trails() const;

private:
  std::size_t max_points_;
  std::map<int32_t, std::deque<TrailPoint>> trails_;
};

}  // namespace rqt_gps_skyview

#endif  // RQT_GPS_SKYVIEW__SKYVIEW_DATA_HPP_
