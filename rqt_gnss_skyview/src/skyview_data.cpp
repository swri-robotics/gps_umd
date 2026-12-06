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

#include <rqt_gnss_skyview/skyview_data.hpp>

#include <algorithm>
#include <array>
#include <chrono>
#include <cmath>
#include <ctime>
#include <unordered_map>
#include <unordered_set>

#include <gps_msgs/msg/gnss_signal.hpp>
#include <std_msgs/msg/header.hpp>

namespace rqt_gnss_skyview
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

using gps_msgs::msg::GNSSSignal;

/// One signal's name within its constellation.
struct SignalName
{
  uint8_t sigid;
  std::string_view name;
};

// u-blox 9/10 signal identifiers, as GPSd reports them (gps.h, satellite_t).
constexpr std::array<SignalName, 5> kGpsSignals{{
  {0, "L1 C/A"}, {3, "L2 CL"}, {4, "L2 CM"}, {6, "L5 I"}, {7, "L5 Q"}}};
constexpr std::array<SignalName, 1> kSbasSignals{{{0, "L1 C/A"}}};
constexpr std::array<SignalName, 9> kGalileoSignals{{
  {0, "E1 C"}, {1, "E1 B"}, {3, "E5a I"}, {4, "E5a Q"}, {5, "E5b I"}, {6, "E5b Q"},
  {8, "E6 B"}, {9, "E6 C"}, {10, "E6 A"}}};
constexpr std::array<SignalName, 10> kBeidouSignals{{
  {0, "B1I D1"}, {1, "B1I D2"}, {2, "B2I D1"}, {3, "B2I D2"}, {4, "B3I D1"},
  {5, "B1C P"}, {6, "B1C D"}, {7, "B2a P"}, {8, "B2a D"}, {10, "B3I D2"}}};
constexpr std::array<SignalName, 7> kQzssSignals{{
  {0, "L1 C/A"}, {1, "L1 S"}, {4, "L2 CM"}, {5, "L2 CL"}, {8, "L5 I"}, {9, "L5 Q"},
  {12, "L1 C/B"}}};
constexpr std::array<SignalName, 2> kGlonassSignals{{{0, "L1 OF"}, {2, "L2 OF"}}};
constexpr std::array<SignalName, 1> kNavicSignals{{{0, "L5 A"}}};

template<std::size_t N>
std::optional<std::string_view> find_signal(
  const std::array<SignalName, N> & table, uint8_t sigid)
{
  for (const auto & entry : table) {
    if (entry.sigid == sigid) {
      return entry.name;
    }
  }
  return std::nullopt;
}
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
// shorter than satellite_visible_prn on some receivers; missing or
// out-of-range fields are stored as std::nullopt rather than sentinel
// integers.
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

/// Whole degrees from GNSSSignal's radians, or nullopt for NaN.
std::optional<int32_t> whole_degrees(double radians)
{
  if (!std::isfinite(radians)) {
    return std::nullopt;
  }
  return static_cast<int32_t>(std::lround(radians / kDegToRad));
}

// Normalize GNSSStatus signals into SatelliteInfo entries, one per signal, in
// the whole degrees and dB-Hz the widgets show.
std::vector<SatelliteInfo> parse_signals(const gps_msgs::msg::GNSSStatus & status)
{
  std::vector<SatelliteInfo> satellites;
  satellites.reserve(status.satellite_signals.size());
  for (const GNSSSignal & signal : status.satellite_signals) {
    SatelliteInfo info;
    info.prn = signal.prn;
    if (const auto elevation = whole_degrees(signal.elevation)) {
      info.elevation = valid_elevation(*elevation);
    }
    if (const auto azimuth = whole_degrees(signal.azimuth)) {
      // Any direction a publisher gives, such as -pi to pi, as 0 to 359.
      info.azimuth = valid_azimuth(((*azimuth % kMaxAzimuthDeg) + kMaxAzimuthDeg) % kMaxAzimuthDeg);
    }
    if (std::isfinite(signal.cn0)) {
      info.snr = valid_snr(static_cast<int32_t>(std::lround(signal.cn0)));
    }
    info.used = signal.used;
    // The receiver's own constellation beats one inferred from the PRN.
    info.constellation = infer_constellation(signal.prn);
    if (signal.gnss_id != GNSSSignal::GNSS_ID_UNKNOWN) {
      info.gnssid = signal.gnss_id;
      const std::string name = gnss_name(signal.gnss_id);
      if (name != "Unknown") {
        info.constellation = name;
      }
    }
    if (signal.signal_id != GNSSSignal::SIGNAL_ID_UNKNOWN) {
      info.sigid = signal.signal_id;
    }
    info.signal = signal_name(signal.gnss_id, signal.signal_id);
    satellites.push_back(std::move(info));
  }
  return satellites;
}

// The fields every status message has.
template<typename StatusT>
void fill_status_common(
  SkyviewSnapshot & snapshot, const StatusT & msg, std::optional<double> received_monotonic)
{
  snapshot.stamp_sec = header_stamp_sec(msg.header);
  snapshot.frame_id = msg.header.frame_id;
  snapshot.fix_status = msg.status;
  snapshot.fix_status_label = fix_status_label(msg.status);
  snapshot.fix_status_level = fix_status_level(msg.status);
  snapshot.received_monotonic = received_monotonic.value_or(monotonic_seconds());
}

// The fields GPSFix and GNSSFix share, onto a snapshot already holding the
// status's.
template<typename FixT>
void fill_fix_summary(SkyviewSnapshot & snapshot, const FixT & msg)
{
  // Prefer the outer fix header stamp/frame_id when populated, falling back
  // to the nested status header otherwise.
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

  // Neither fix message has a 2D/3D field, but publishers leave the altitude
  // NaN without a 3D fix (gpsd_client fills it only for GPSd's MODE_3D), so a
  // GNSS fix with a position and no altitude is 2D.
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
}

}  // namespace

bool is_supported_msg_type(std::string_view msg_type)
{
  return msg_type == kGnssFixMsgType || msg_type == kGpsFixMsgType ||
         msg_type == kGnssStatusMsgType || msg_type == kGpsStatusMsgType;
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

std::string gnss_name(uint8_t gnssid)
{
  switch (gnssid) {
    case GNSSSignal::GNSS_ID_GPS:
      return "GPS";
    case GNSSSignal::GNSS_ID_SBAS:
      return "SBAS";
    case GNSSSignal::GNSS_ID_GALILEO:
      return "Galileo";
    case GNSSSignal::GNSS_ID_BEIDOU:
      return "BeiDou";
    case GNSSSignal::GNSS_ID_IMES:
      return "IMES";
    case GNSSSignal::GNSS_ID_QZSS:
      return "QZSS";
    case GNSSSignal::GNSS_ID_GLONASS:
      return "GLONASS";
    case GNSSSignal::GNSS_ID_NAVIC:
      return "NavIC";
    default:
      return "Unknown";
  }
}

std::string signal_name(uint8_t gnssid, uint8_t sigid)
{
  if (gnssid == GNSSSignal::GNSS_ID_UNKNOWN || sigid == GNSSSignal::SIGNAL_ID_UNKNOWN) {
    return {};
  }
  std::optional<std::string_view> name;
  switch (gnssid) {
    case GNSSSignal::GNSS_ID_GPS:
      name = find_signal(kGpsSignals, sigid);
      break;
    case GNSSSignal::GNSS_ID_SBAS:
      name = find_signal(kSbasSignals, sigid);
      break;
    case GNSSSignal::GNSS_ID_GALILEO:
      name = find_signal(kGalileoSignals, sigid);
      break;
    case GNSSSignal::GNSS_ID_BEIDOU:
      name = find_signal(kBeidouSignals, sigid);
      break;
    case GNSSSignal::GNSS_ID_QZSS:
      name = find_signal(kQzssSignals, sigid);
      break;
    case GNSSSignal::GNSS_ID_GLONASS:
      name = find_signal(kGlonassSignals, sigid);
      break;
    case GNSSSignal::GNSS_ID_NAVIC:
      name = find_signal(kNavicSignals, sigid);
      break;
    default:
      break;
  }
  if (name.has_value()) {
    return std::string(*name);
  }
  return "Signal " + std::to_string(sigid);
}

std::vector<SatelliteInfo> merge_signals(const std::vector<SatelliteInfo> & satellites)
{
  // An unknown SNR is weaker than any reported one.
  const auto strength = [](const SatelliteInfo & sat) {
      return sat.snr.value_or(-1);
    };

  std::vector<SatelliteInfo> merged;
  merged.reserve(satellites.size());
  std::unordered_map<int32_t, std::size_t> by_prn;
  for (const auto & sat : satellites) {
    const auto found = sat.prn > 0 ? by_prn.find(sat.prn) : by_prn.end();
    if (found == by_prn.end()) {
      if (sat.prn > 0) {
        by_prn.emplace(sat.prn, merged.size());
      }
      merged.push_back(sat);
      continue;
    }
    SatelliteInfo & entry = merged[found->second];
    const bool used = entry.used || sat.used;
    if (strength(sat) > strength(entry)) {
      // Keep a position the stronger signal does not have.
      const auto elevation = entry.elevation;
      const auto azimuth = entry.azimuth;
      entry = sat;
      if (!entry.has_position()) {
        entry.elevation = elevation;
        entry.azimuth = azimuth;
      }
    } else if (!entry.has_position() && sat.has_position()) {
      entry.elevation = sat.elevation;
      entry.azimuth = sat.azimuth;
    }
    entry.used = used;
  }
  return merged;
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
  // A publisher that lists each signal repeats PRNs GPSStatus can't tell apart.
  const std::vector<SatelliteInfo> parsed = parse_satellites(msg);
  snapshot.satellites = merge_signals(parsed);
  fill_status_common(snapshot, msg, received_monotonic);

  if (snapshot.satellites.size() < parsed.size()) {
    // Its counts were of signals too, so count the satellites instead.
    snapshot.satellites_visible = static_cast<int>(snapshot.satellites.size());
    snapshot.satellites_used = static_cast<int>(
      std::count_if(
        snapshot.satellites.begin(), snapshot.satellites.end(),
        [](const SatelliteInfo & sat) {return sat.used;}));
    return snapshot;
  }

  // Some receivers populate the PRN vectors while leaving the summary counts
  // at zero; fall back to the vector sizes when that happens.
  snapshot.satellites_used = static_cast<int>(msg.satellites_used);
  if (snapshot.satellites_used == 0 && !msg.satellite_used_prn.empty()) {
    snapshot.satellites_used = static_cast<int>(
      std::unordered_set<int32_t>(
        msg.satellite_used_prn.begin(), msg.satellite_used_prn.end()).size());
  }
  snapshot.satellites_visible = static_cast<int>(msg.satellites_visible);
  if (snapshot.satellites_visible == 0) {
    snapshot.satellites_visible = static_cast<int>(snapshot.satellites.size());
  }
  return snapshot;
}

SkyviewSnapshot snapshot_from_gnss_status(
  const gps_msgs::msg::GNSSStatus & msg,
  std::optional<double> received_monotonic)
{
  SkyviewSnapshot snapshot;
  snapshot.source_type = "GNSSStatus";
  snapshot.per_signal = true;
  snapshot.satellites = parse_signals(msg);
  fill_status_common(snapshot, msg, received_monotonic);

  // Counts of satellites, not signals; when a publisher leaves them at zero,
  // count the satellites its signals come from.
  snapshot.satellites_used = static_cast<int>(msg.satellites_used);
  snapshot.satellites_visible = static_cast<int>(msg.satellites_visible);
  if (snapshot.satellites_used == 0 || snapshot.satellites_visible == 0) {
    const std::vector<SatelliteInfo> satellites = merge_signals(snapshot.satellites);
    if (snapshot.satellites_used == 0) {
      snapshot.satellites_used = static_cast<int>(
        std::count_if(
          satellites.begin(), satellites.end(),
          [](const SatelliteInfo & sat) {return sat.used;}));
    }
    if (snapshot.satellites_visible == 0) {
      snapshot.satellites_visible = static_cast<int>(satellites.size());
    }
  }
  return snapshot;
}

SkyviewSnapshot snapshot_from_gps_fix(
  const gps_msgs::msg::GPSFix & msg,
  std::optional<double> received_monotonic)
{
  SkyviewSnapshot snapshot = snapshot_from_gps_status(msg.status, received_monotonic);
  snapshot.source_type = "GPSFix";
  fill_fix_summary(snapshot, msg);
  return snapshot;
}

SkyviewSnapshot snapshot_from_gnss_fix(
  const gps_msgs::msg::GNSSFix & msg,
  std::optional<double> received_monotonic)
{
  SkyviewSnapshot snapshot = snapshot_from_gnss_status(msg.status, received_monotonic);
  snapshot.source_type = "GNSSFix";
  fill_fix_summary(snapshot, msg);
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

}  // namespace rqt_gnss_skyview
