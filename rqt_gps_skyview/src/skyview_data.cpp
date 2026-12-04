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
#include <chrono>
#include <cmath>
#include <unordered_set>

#include <std_msgs/msg/header.hpp>

namespace rqt_gps_skyview
{

namespace
{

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
  if (value >= 0 && value <= 90) {
    return value;
  }
  return std::nullopt;
}

std::optional<int32_t> valid_azimuth(int32_t value)
{
  if (value >= 0 && value <= 360) {
    return value % 360;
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
         static_cast<double>(header.stamp.nanosec) * 1e-9;
}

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

bool is_supported_msg_type(const std::string & msg_type)
{
  return msg_type == kGpsFixMsgType || msg_type == kGpsStatusMsgType;
}

std::string color_mode_to_string(ColorMode mode)
{
  return mode == ColorMode::Constellation ? "constellation" : "snr";
}

ColorMode color_mode_from_string(const std::string & value)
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
  if (prn >= 1 && prn <= 32) {
    return "GPS";
  }
  if ((prn >= 33 && prn <= 64) || (prn >= 120 && prn <= 158)) {
    return "SBAS";
  }
  if (prn >= 65 && prn <= 96) {
    return "GLONASS";
  }
  if (prn >= 193 && prn <= 200) {
    return "QZSS";
  }
  if ((prn >= 201 && prn <= 263) || (prn >= 401 && prn <= 463)) {
    return "BeiDou";
  }
  if (prn >= 301 && prn <= 336) {
    return "Galileo";
  }
  return "Unknown";
}

RgbColor constellation_rgb(const std::string & constellation)
{
  if (constellation == "GPS") {
    return {47, 111, 222};
  }
  if (constellation == "GLONASS") {
    return {229, 72, 77};
  }
  if (constellation == "Galileo") {
    return {142, 92, 230};
  }
  if (constellation == "BeiDou") {
    return {227, 148, 42};
  }
  if (constellation == "SBAS") {
    return {26, 166, 148};
  }
  if (constellation == "QZSS") {
    return {227, 179, 65};
  }
  return {128, 136, 149};
}

RgbColor snr_to_rgb(std::optional<int32_t> snr)
{
  if (!snr.has_value() || *snr <= 0) {
    return kSnrColorNone;
  }
  if (*snr < 20) {
    return kSnrColorWeak;
  }
  if (*snr < 30) {
    return kSnrColorFair;
  }
  if (*snr < 40) {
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

std::string fix_status_label(int16_t status)
{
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

std::string fix_status_level(int16_t status)
{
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
  const double clamped_el = std::clamp(elevation_deg, 0.0, 90.0);
  const double r = radius * (90.0 - clamped_el) / 90.0;
  const double theta = azimuth_deg * (M_PI / 180.0);
  const double x = center_x + r * std::sin(theta);
  const double y = center_y - r * std::cos(theta);
  return {x, y};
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
  snapshot.hdop = positive_finite_or_none(msg.hdop);
  snapshot.vdop = positive_finite_or_none(msg.vdop);
  snapshot.pdop = positive_finite_or_none(msg.pdop);
  return snapshot;
}

TrailHistory::TrailHistory(std::size_t max_points)
: max_points_(std::max<std::size_t>(2, max_points))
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
