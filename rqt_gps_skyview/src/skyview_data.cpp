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

#include <rqt_gps_skyview/skyview_data.hpp>

#include <algorithm>
#include <array>
#include <chrono>
#include <cmath>
#include <ctime>
#include <unordered_set>

#include <std_msgs/msg/header.hpp>

namespace rqt_gps_skyview
{

namespace
{

constexpr double kDegToRad = M_PI / 180.0;
constexpr double kNanosecToSec = 1e-9;
constexpr double kMaxDisplayableGpsTimeSec = 253402300799.0;  // 9999-12-31 23:59:59 UTC
constexpr std::size_t kGpsTimeBufferSize = 32;

constexpr int32_t kMinElevationDeg = 0;
constexpr int32_t kMaxElevationDeg = 90;
constexpr int32_t kMinAzimuthDeg = 0;
constexpr int32_t kMaxAzimuthDeg = 360;

constexpr int32_t kSnrWeakMax = 20;
constexpr int32_t kSnrFairMax = 30;
constexpr int32_t kSnrGoodMax = 40;

// Conventional NMEA 0183 / GPSd PRN ranges.
constexpr int32_t kGpsPrnMin = 1;
constexpr int32_t kGpsPrnMax = 32;
constexpr int32_t kSbasLowPrnMin = 33;
constexpr int32_t kSbasLowPrnMax = 64;
constexpr int32_t kGlonassPrnMin = 65;
constexpr int32_t kGlonassPrnMax = 96;
constexpr int32_t kSbasHighPrnMin = 120;
constexpr int32_t kSbasHighPrnMax = 158;
constexpr int32_t kQzssPrnMin = 193;
constexpr int32_t kQzssPrnMax = 200;
constexpr int32_t kBeidouLowPrnMin = 201;
constexpr int32_t kBeidouLowPrnMax = 263;
constexpr int32_t kGalileoPrnMin = 301;
constexpr int32_t kGalileoPrnMax = 336;
constexpr int32_t kBeidouHighPrnMin = 401;
constexpr int32_t kBeidouHighPrnMax = 463;

constexpr RgbColor kConstellationGps{47U, 111U, 222U};
constexpr RgbColor kConstellationGlonass{229U, 72U, 77U};
constexpr RgbColor kConstellationGalileo{142U, 92U, 230U};
constexpr RgbColor kConstellationBeidou{227U, 148U, 42U};
constexpr RgbColor kConstellationSbas{26U, 166U, 148U};
constexpr RgbColor kConstellationQzss{227U, 179U, 65U};
constexpr RgbColor kConstellationUnknown{128U, 136U, 149U};

constexpr std::size_t kMinTrailPoints = 2;
std::optional<double> finite_or_none(double value)
{
  if (std::isfinite(value)) {
    return value;
  }
  return std::nullopt;
}

std::optional<double> positive_finite_or_none(double value)
{
  if (std::isfinite(value) && value > 0.0) {
    return value;
  }
  return std::nullopt;
}

std::optional<int32_t> valid_elevation(int32_t value)
{
  if (value >= kMinElevationDeg && value <= kMaxElevationDeg) {
    return value;
  }
  return std::nullopt;
}

std::optional<int32_t> valid_azimuth(int32_t value)
{
  if (value >= kMinAzimuthDeg && value <= kMaxAzimuthDeg) {
    return value % kMaxAzimuthDeg;
  }
  return std::nullopt;
}

std::optional<int32_t> valid_snr(int32_t value)
{
  if (value >= 0) {
    return value;
  }
  return std::nullopt;
}

double header_stamp_sec(const std_msgs::msg::Header & header)
{
  return static_cast<double>(header.stamp.sec) +
         static_cast<double>(header.stamp.nanosec) * kNanosecToSec;
}

// Normalize raw GPSStatus arrays into SatelliteInfo entries. Arrays may be
// shorter than satellite_visible_prn on some receivers; missing or out-of-range
// fields are stored as std::nullopt rather than sentinel integers.
std::vector<SatelliteInfo> parse_satellites(const gps_msgs::msg::GPSStatus & status)
{
  const std::unordered_set<int32_t> used_prns(
    status.satellite_used_prn.begin(), status.satellite_used_prn.end());

  const auto & prns = status.satellite_visible_prn;
  const auto & elevations = status.satellite_visible_z;
  const auto & azimuths = status.satellite_visible_azimuth;
  const auto & snrs = status.satellite_visible_snr;

  std::vector<SatelliteInfo> satellites;
  satellites.reserve(prns.size());
  for (std::size_t i = 0; i < prns.size(); ++i) {
    const int32_t prn = prns[i];
    SatelliteInfo info;
    info.prn = prn;
    if (i < elevations.size()) {
      info.elevation = valid_elevation(elevations[i]);
    }
    if (i < azimuths.size()) {
      info.azimuth = valid_azimuth(azimuths[i]);
    }
    if (i < snrs.size()) {
      info.snr = valid_snr(snrs[i]);
    }
    info.used = used_prns.find(prn) != used_prns.end();
    info.constellation = infer_constellation(prn);
    satellites.push_back(std::move(info));
  }
  return satellites;
}

}  // namespace

bool is_supported_msg_type(std::string_view msg_type)
{
  return msg_type == kGpsFixMsgType || msg_type == kGpsStatusMsgType;
}

std::string color_mode_to_string(ColorMode mode)
{
  return mode == ColorMode::Constellation ? "constellation" : "snr";
}

ColorMode color_mode_from_string(std::string_view value)
{
  if (value == "constellation") {
    return ColorMode::Constellation;
  }
  return ColorMode::Snr;
}

double monotonic_seconds()
{
  using Clock = std::chrono::steady_clock;
  return std::chrono::duration<double>(Clock::now().time_since_epoch()).count();
}

std::string infer_constellation(int32_t prn)
{
  if (prn >= kGpsPrnMin && prn <= kGpsPrnMax) {
    return "GPS";
  }
  if ((prn >= kSbasLowPrnMin && prn <= kSbasLowPrnMax) ||
    (prn >= kSbasHighPrnMin && prn <= kSbasHighPrnMax))
  {
    return "SBAS";
  }
  if (prn >= kGlonassPrnMin && prn <= kGlonassPrnMax) {
    return "GLONASS";
  }
  if (prn >= kQzssPrnMin && prn <= kQzssPrnMax) {
    return "QZSS";
  }
  if ((prn >= kBeidouLowPrnMin && prn <= kBeidouLowPrnMax) ||
    (prn >= kBeidouHighPrnMin && prn <= kBeidouHighPrnMax))
  {
    return "BeiDou";
  }
  if (prn >= kGalileoPrnMin && prn <= kGalileoPrnMax) {
    return "Galileo";
  }
  return "Unknown";
}

RgbColor constellation_rgb(std::string_view constellation)
{
  if (constellation == "GPS") {
    return kConstellationGps;
  }
  if (constellation == "GLONASS") {
    return kConstellationGlonass;
  }
  if (constellation == "Galileo") {
    return kConstellationGalileo;
  }
  if (constellation == "BeiDou") {
    return kConstellationBeidou;
  }
  if (constellation == "SBAS") {
    return kConstellationSbas;
  }
  if (constellation == "QZSS") {
    return kConstellationQzss;
  }
  return kConstellationUnknown;
}

RgbColor snr_to_rgb(std::optional<int32_t> snr)
{
  if (!snr.has_value() || *snr <= 0) {
    return kSnrColorNone;
  }
  if (*snr < kSnrWeakMax) {
    return kSnrColorWeak;
  }
  if (*snr < kSnrFairMax) {
    return kSnrColorFair;
  }
  if (*snr < kSnrGoodMax) {
    return kSnrColorGood;
  }
  return kSnrColorStrong;
}

RgbColor satellite_rgb(const SatelliteInfo & sat, ColorMode color_mode)
{
  if (color_mode == ColorMode::Constellation) {
    return constellation_rgb(sat.constellation);
  }
  return snr_to_rgb(sat.snr);
}

bool is_gnss_fix_status(int16_t status)
{
  using gps_msgs::msg::GPSStatus;
  switch (status) {
    case GPSStatus::STATUS_FIX:
    case GPSStatus::STATUS_SBAS_FIX:
    case GPSStatus::STATUS_GBAS_FIX:
    case GPSStatus::STATUS_DGPS_FIX:
    case GPSStatus::STATUS_RTK_FIX:
    case GPSStatus::STATUS_RTK_FLOAT:
    case GPSStatus::STATUS_WAAS_FIX:
      return true;
    default:
      return false;
  }
}

std::string fix_status_label(int16_t status, std::optional<int> fix_dimension)
{
  if (fix_dimension.has_value() && is_gnss_fix_status(status)) {
    return std::to_string(*fix_dimension) + "D " + fix_status_label(status);
  }

  using gps_msgs::msg::GPSStatus;
  switch (status) {
    case GPSStatus::STATUS_NO_FIX:
      return "No Fix";
    case GPSStatus::STATUS_FIX:
      return "Fix";
    case GPSStatus::STATUS_SBAS_FIX:
      return "SBAS Fix";
    case GPSStatus::STATUS_GBAS_FIX:
      return "GBAS Fix";
    case GPSStatus::STATUS_DGPS_FIX:
      return "DGPS Fix";
    case GPSStatus::STATUS_RTK_FIX:
      return "RTK Fixed";
    case GPSStatus::STATUS_RTK_FLOAT:
      return "RTK Float";
    case GPSStatus::STATUS_WAAS_FIX:
      return "WAAS Fix";
    case GPSStatus::STATUS_DR_FIX:
      return "Dead Reckoning";
    case GPSStatus::STATUS_SIM_FIX:
      return "Simulated";
    case GPSStatus::STATUS_TIME_FIX:
      return "Time Only";
    default:
      return "Status " + std::to_string(status);
  }
}

std::string fix_status_level(int16_t status, std::optional<int> fix_dimension)
{
  if (fix_dimension == 2 && is_gnss_fix_status(status)) {
    return "warn";
  }

  using gps_msgs::msg::GPSStatus;
  switch (status) {
    case GPSStatus::STATUS_NO_FIX:
      return "none";
    case GPSStatus::STATUS_FIX:
      return "good";
    case GPSStatus::STATUS_SBAS_FIX:
    case GPSStatus::STATUS_GBAS_FIX:
    case GPSStatus::STATUS_DGPS_FIX:
    case GPSStatus::STATUS_RTK_FLOAT:
    case GPSStatus::STATUS_WAAS_FIX:
      return "augmented";
    case GPSStatus::STATUS_RTK_FIX:
      return "rtk";
    case GPSStatus::STATUS_DR_FIX:
    case GPSStatus::STATUS_SIM_FIX:
    case GPSStatus::STATUS_TIME_FIX:
    default:
      return "warn";
  }
}

std::pair<double, double> polar_to_xy(
  double elevation_deg,
  double azimuth_deg,
  double center_x,
  double center_y,
  double radius)
{
  const double clamped_el = std::clamp(
    elevation_deg,
    static_cast<double>(kMinElevationDeg),
    static_cast<double>(kMaxElevationDeg));
  const double max_el = static_cast<double>(kMaxElevationDeg);
  const double r = radius * (max_el - clamped_el) / max_el;
  const double theta = azimuth_deg * kDegToRad;
  const double x = center_x + r * std::sin(theta);
  const double y = center_y - r * std::cos(theta);
  return {x, y};
}

std::string format_gps_time(double gps_time_sec)
{
  if (!std::isfinite(gps_time_sec) || gps_time_sec <= 0.0 ||
    gps_time_sec > kMaxDisplayableGpsTimeSec)
  {
    return {};
  }

  const auto whole_sec = static_cast<std::time_t>(std::floor(gps_time_sec));
  std::tm utc_tm{};
  if (gmtime_r(&whole_sec, &utc_tm) == nullptr) {
    return {};
  }

  std::array<char, kGpsTimeBufferSize> buffer{};
  const std::size_t written = std::strftime(
    buffer.data(), buffer.size(), "%Y-%m-%d %H:%M:%S UTC", &utc_tm);
  if (written == 0) {
    return {};
  }
  return std::string(buffer.data(), written);
}

SkyviewSnapshot snapshot_from_gps_status(
  const gps_msgs::msg::GPSStatus & msg,
  std::optional<double> received_monotonic)
{
  SkyviewSnapshot snapshot;
  snapshot.source_type = "GPSStatus";
  snapshot.stamp_sec = header_stamp_sec(msg.header);
  snapshot.frame_id = msg.header.frame_id;
  snapshot.fix_status = msg.status;
  snapshot.fix_status_label = fix_status_label(msg.status);
  snapshot.fix_status_level = fix_status_level(msg.status);
  snapshot.satellites = parse_satellites(msg);

  // Some receivers populate the PRN vectors while leaving the summary counts
  // at zero; fall back to the vector sizes when that happens.
  int used_count = static_cast<int>(msg.satellites_used);
  if (used_count == 0 && !msg.satellite_used_prn.empty()) {
    used_count = static_cast<int>(msg.satellite_used_prn.size());
  }
  int visible_count = static_cast<int>(msg.satellites_visible);
  if (visible_count == 0 && !snapshot.satellites.empty()) {
    visible_count = static_cast<int>(snapshot.satellites.size());
  }

  snapshot.satellites_used = used_count;
  snapshot.satellites_visible = visible_count;
  snapshot.received_monotonic = received_monotonic.value_or(monotonic_seconds());
  return snapshot;
}

SkyviewSnapshot snapshot_from_gps_fix(
  const gps_msgs::msg::GPSFix & msg,
  std::optional<double> received_monotonic)
{
  SkyviewSnapshot snapshot = snapshot_from_gps_status(msg.status, received_monotonic);
  snapshot.source_type = "GPSFix";
  // Prefer the outer GPSFix header stamp/frame_id when populated, falling back
  // to the nested GPSStatus header otherwise.
  const double stamp_sec = header_stamp_sec(msg.header);
  if (stamp_sec != 0.0) {
    snapshot.stamp_sec = stamp_sec;
  }
  if (!msg.header.frame_id.empty()) {
    snapshot.frame_id = msg.header.frame_id;
  }
  snapshot.latitude = finite_or_none(msg.latitude);
  snapshot.longitude = finite_or_none(msg.longitude);
  snapshot.altitude = finite_or_none(msg.altitude);

  // GPSFix has no 2D/3D field, but publishers leave the altitude NaN without
  // a 3D fix (gpsd_client fills it only for GPSd's MODE_3D), so a GNSS fix
  // with a position and no altitude is 2D.
  if (is_gnss_fix_status(msg.status.status) &&
    snapshot.latitude.has_value() && snapshot.longitude.has_value())
  {
    snapshot.fix_dimension = snapshot.altitude.has_value() ? 3 : 2;
    snapshot.fix_status_label = fix_status_label(msg.status.status, snapshot.fix_dimension);
    snapshot.fix_status_level = fix_status_level(msg.status.status, snapshot.fix_dimension);
  }

  snapshot.hdop = positive_finite_or_none(msg.hdop);
  snapshot.vdop = positive_finite_or_none(msg.vdop);
  snapshot.pdop = positive_finite_or_none(msg.pdop);
  snapshot.gps_time = positive_finite_or_none(msg.time);
  return snapshot;
}

TrailHistory::TrailHistory(std::size_t max_points)
: max_points_(std::max(kMinTrailPoints, max_points))
{
}

void TrailHistory::record(const SkyviewSnapshot & snapshot)
{
  for (const auto & sat : snapshot.satellites) {
    if (sat.prn <= 0 || !sat.has_position()) {
      continue;
    }
    const TrailPoint point{*sat.elevation, *sat.azimuth};
    auto & trail = trails_[sat.prn];
    if (trail.empty() || trail.back() != point) {
      if (trail.size() >= max_points_) {
        trail.pop_front();
      }
      trail.push_back(point);
    }
  }
}

void TrailHistory::clear()
{
  trails_.clear();
}

TrailHistory::TrailMap TrailHistory::trails() const
{
  TrailMap copy;
  for (const auto & entry : trails_) {
    copy.emplace(
      entry.first,
      std::vector<TrailPoint>(entry.second.begin(), entry.second.end()));
  }
  return copy;
}

}  // namespace rqt_gps_skyview
