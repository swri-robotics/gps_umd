// *****************************************************************************
//
// Copyright (c) 2010, Ken Tossell
// Copyright (c) 2026, Southwest Research Institute® (SwRI®)
//
// Redistribution and use in source and binary forms, with or without
// modification, are permitted provided that the following conditions are met:
//     * Redistributions of source code must retain the above copyright
//       notice, this list of conditions and the following disclaimer.
//     * Redistributions in binary form must reproduce the above copyright
//       notice, this list of conditions and the following disclaimer in the
//       documentation and/or other materials provided with the distribution.
//     * Neither the name of the copyright holder nor the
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

#include <gpsd_client/parsers/gpsd_parser_base.hpp>

#include <algorithm>
#include <array>
#include <cinttypes>
#include <cmath>
#include <cstddef>
#include <limits>
#include <optional>
#include <string>
#include <unordered_map>
#include <vector>

#include <gps_msgs/msg/gps_status.hpp>
#include <gps_msgs/msg/gnss_fix.hpp>
#include <gps_msgs/msg/gnss_signal.hpp>
#include <gps_msgs/msg/gnss_status.hpp>
#include <rclcpp/rclcpp.hpp>
#include <sensor_msgs/msg/nav_sat_status.hpp>

#include <gpsd_client/gps.hpp>
#include <gpsd_client/gpsd_parser.hpp>

namespace gpsd_client
{
namespace
{
int clampedVisibleSatellites(const gps_data_t & data)
{
  // satellites_visible is int through API 16 and unsigned from API 17. Clamp
  // in int64_t, which holds every value of both, so neither deduces a
  // mismatched std::clamp nor compares signed against unsigned.
  return static_cast<int>(std::clamp<std::int64_t>(data.satellites_visible, 0, MAXCHANNELS));
}

int32_t toSatelliteInt(double value)
{
  constexpr double kMin = static_cast<double>(std::numeric_limits<int32_t>::min());
  constexpr double kMax = static_cast<double>(std::numeric_limits<int32_t>::max());
  if (!std::isfinite(value)) {
    return 0;
  }
  return static_cast<int32_t>(std::clamp(value, kMin, kMax));
}

/// One satellite, with however many signals GPSd reported for it.
struct Satellite
{
  int strongest{0};   ///< skyview[] index of the signal with the highest SNR.
  bool used{false};   ///< True if any of its signals is used in the solution.
};

/// The visible satellites, in the order GPSd first lists them.
struct Satellites
{
  std::vector<Satellite> satellites;
  /// How many skyview[] entries are marked used but are a second or later
  /// signal of a satellite that already has one. libgps counts used signals,
  /// not satellites, so this is what satellites_used is too high by.
  int extra_used_signals{0};
};

/* Multi-band receivers -- a u-blox F9P, for one -- report each signal they
 * track as its own skyview[] entry, so a dual-band GPS satellite appears twice
 * with the same PRN: once for L1 C/A and once for L2 CL. Group the entries by
 * PRN, which GPSd keeps unique across constellations. An entry without a PRN
 * can't be matched to anything and is its own satellite.
 */
Satellites groupSignals(const gps_data_t & data, int visible)
{
  // A NaN SNR is weaker than any number, so a real one always wins.
  const auto strength = [](double ss) {
      return std::isfinite(ss) ? ss : -std::numeric_limits<double>::infinity();
    };

  Satellites result;
  result.satellites.reserve(static_cast<std::size_t>(visible));
  std::unordered_map<int, std::size_t> by_prn;
  for (int i = 0; i < visible; ++i) {
    const auto & signal = data.skyview[i];
    const int prn = signal.PRN;
    const auto found = prn > 0 ? by_prn.find(prn) : by_prn.end();
    if (found == by_prn.end()) {
      if (prn > 0) {
        by_prn.emplace(prn, result.satellites.size());
      }
      result.satellites.push_back(Satellite{i, signal.used});
      continue;
    }
    Satellite & satellite = result.satellites[found->second];
    if (signal.used) {
      if (satellite.used) {
        ++result.extra_used_signals;
      }
      satellite.used = true;
    }
    if (strength(signal.ss) > strength(data.skyview[satellite.strongest].ss)) {
      satellite.strongest = i;
    }
  }
  return result;
}

/* The satellite counts both status messages share. satellites_used starts
 * from GPSd's own count rather than from the used flags, as it always has, and
 * loses only the extra signals.
 */
template<typename StatusT>
void fillSatelliteCounts(const gps_data_t & data, const Satellites & grouped, StatusT & status)
{
  const int used = std::max(
    0, std::clamp(data.satellites_used, 0, MAXCHANNELS) - grouped.extra_used_signals);
  status.satellites_used = static_cast<uint16_t>(used);
  status.satellites_visible = static_cast<uint16_t>(grouped.satellites.size());
}

constexpr double kDegToRad = M_PI / 180.0;

/// GPSd's degrees in radians, as REP 103 has angles. NaN stays NaN.
double toRadians(double degrees)
{
  return degrees * kDegToRad;
}
}  // namespace

constexpr uint32_t NANOSECONDS_IN_SECOND = 1e9;

bool GpsdParserBase::isOnline(const gps_data_t & data) const
{
  return (data.online.tv_sec > 0) || (data.online.tv_nsec > 0);
}

bool GpsdParserBase::usedSbas(const gps_data_t & data)
{
  const int visible = clampedVisibleSatellites(data);
  for (int i = 0; i < visible; ++i) {
    if (data.skyview[i].used && data.skyview[i].gnssid == GNSSID_SBAS) {
      return true;
    }
  }
  return false;
}

bool GpsdParserBase::sbasAugmented(const gps_data_t & data) const
{
  return context_.override_augmentation_source || usedSbas(data);
}

double GpsdParserBase::ellipsoidAltitude(const gps_data_t & data)
{
  /* gps_fix_t::altitude has been "DEPRECATED, undefined" since GPSd 3.20.
   * GPSd still sends the old "alt" key, but fills it from altMSL whenever it
   * has one, so it is height above the geoid. NavSatFix defines altitude as
   * height above the WGS 84 ellipsoid, which is altHAE; the two differ by the
   * geoid separation, which can be tens of meters.
   *
   * Only a 3D fix has an altitude. Both messages use NaN for "no altitude".
   */
  if (data.fix.mode != MODE_3D) {
    return std::nan("");
  }
  return data.fix.altHAE;
}

double GpsdParserBase::variance(double uncertainty) const
{
  /* GPSd's epx, epy and epv are error estimates in meters, not variances, and
   * GPSd does not say how confident they are ("Certainty unknown", in its JSON
   * documentation). Where they come from varies:
   *
   *   - GPSd's own estimate, used when the receiver gives none, is DOP times a
   *     user range error constant labelled "95% confidence" (libgpsd_core.c).
   *   - Some drivers scale the receiver's figure toward 95%: NavCom by 1.96,
   *     Garmin and Zodiac by CEP95_SIGMA (2.45).
   *   - Others pass the receiver's own figure through: NMEA GBS "expected
   *     error", AllyStar, SiRF.
   *
   * So the uncertainty is divided by uncertainty_to_sigma to give a standard
   * deviation, and squared. The default, 1.96, follows GPSd's 95% intent. A
   * receiver known to report standard deviations wants 1.0, which is also the
   * conservative choice: it overstates the variance of a 95% figure, where
   * 1.96 would understate the variance of a 1-sigma one.
   */
  const double sigma = uncertainty / context_.uncertainty_to_sigma;
  return sigma * sigma;
}

bool GpsdParserBase::hasValidVariance(const gps_data_t & data)
{
  /* A 2D fix has no altitude, so GPSd rarely has a vertical uncertainty for
   * one, and its horizontal ones are all the fix needs. Requiring epv as well
   * would throw away the covariance of every 2D fix, and with
   * check_fix_by_variance the fix itself. Stale fixes are still caught: GPSd
   * reports all three as NaN once the solution goes away.
   */
  const bool horizontal = std::isfinite(data.fix.epx) && std::isfinite(data.fix.epy);
  if (data.fix.mode == MODE_2D) {
    return horizontal;
  }
  return horizontal && std::isfinite(data.fix.epv);
}

int16_t GpsdParserBase::mapGpsFixStatus(int gpsd_status, bool sbas_used, bool legacy)
{
  using gps_msgs::msg::GPSStatus;
  /* Dead-reckoned, simulated and time-only positions each get their own
   * GPSStatus value, so extended_fix does not pass them off as GNSS fixes.
   * All three are positive: they still carry a position, and consumers that
   * compare against STATUS_NO_FIX keep treating them as fixes, as before.
   * NavSatStatus has no room for them, so fix reports them as STATUS_FIX.
   * GNSSDR is a GNSS solution aided by dead reckoning, so it stays a fix.
   */
  switch (gpsd_status) {
    case gps_h::kStatusDgps:
      return sbas_used ? GPSStatus::STATUS_SBAS_FIX : GPSStatus::STATUS_DGPS_FIX;
    case gps_h::kStatusRtkFix:
      return GPSStatus::STATUS_RTK_FIX;
    case gps_h::kStatusRtkFloat:
      return GPSStatus::STATUS_RTK_FLOAT;
    case gps_h::kStatusDr:
      return legacy ? GPSStatus::STATUS_FIX : GPSStatus::STATUS_DR_FIX;
    case gps_h::kStatusSim:
      return legacy ? GPSStatus::STATUS_FIX : GPSStatus::STATUS_SIM_FIX;
    case gps_h::kStatusTime:
      return legacy ? GPSStatus::STATUS_FIX : GPSStatus::STATUS_TIME_FIX;
    default:
      return GPSStatus::STATUS_FIX;
  }
}

int8_t GpsdParserBase::mapNavSatStatus(int gpsd_status, bool sbas_used)
{
  using sensor_msgs::msg::NavSatStatus;
  switch (gpsd_status) {
    case gps_h::kStatusDgps:
      return sbas_used ? NavSatStatus::STATUS_SBAS_FIX : NavSatStatus::STATUS_GBAS_FIX;
    case gps_h::kStatusRtkFix:
    case gps_h::kStatusRtkFloat:
      return NavSatStatus::STATUS_GBAS_FIX;
    default:
      return NavSatStatus::STATUS_FIX;
  }
}

GpsdParserBase::FixStatus GpsdParserBase::fixStatus(const gps_data_t & data, bool legacy) const
{
  FixStatus result;
  if (!((data.fix.mode == MODE_2D) || (data.fix.mode == MODE_3D)) ||
    (context_.check_fix_by_variance && !hasValidVariance(data)))
  {
    return result;
  }

  const int gpsd_status = getFixStatus(data);
  if (gpsd_status == gps_h::kStatusSim) {
    RCLCPP_WARN_ONCE(
      rclcpp::get_logger("gpsd_client"),
      "GPSd reports a simulated fix; positions are not from a receiver");
  }

  /* A dead-reckoned position has no GNSS in it, and GPSFix has no source bit
   * for the odometry or inertial sensors it came from, so it claims none.
   */
  using gps_msgs::msg::GPSStatus;
  const bool dead_reckoned = !legacy && gpsd_status == gps_h::kStatusDr;
  result.has_fix = true;
  result.motion_source = dead_reckoned ? GPSStatus::SOURCE_NONE : GPSStatus::SOURCE_POINTS;
  result.orientation_source = dead_reckoned ? GPSStatus::SOURCE_NONE : GPSStatus::SOURCE_POINTS;
  result.position_source = dead_reckoned ? GPSStatus::SOURCE_NONE : GPSStatus::SOURCE_GPS;
  result.status = mapGpsFixStatus(gpsd_status, sbasAugmented(data), legacy);
  return result;
}

gps_msgs::msg::GPSFix GpsdParserBase::parseGpsFix(
  const gps_data_t & data,
  const rclcpp::Time & stamp) const
{
  const FixStatus fix_status = fixStatus(data, context_.legacy_fix_semantics);

  gps_msgs::msg::GPSFix fix;
  fix.header.stamp = stamp;
  fix.header.frame_id = context_.frame_id;

  if (fix_status.has_fix) {
    fix.time = static_cast<double>(data.fix.time.tv_sec) +
      (static_cast<double>(data.fix.time.tv_nsec) / NANOSECONDS_IN_SECOND);
    fix.latitude = data.fix.latitude;
    fix.longitude = data.fix.longitude;
    fix.altitude = ellipsoidAltitude(data);
    fix.track = data.fix.track;
    fix.speed = data.fix.speed;
    fix.climb = data.fix.climb;

    fix.pdop = data.dop.pdop;
    fix.hdop = data.dop.hdop;
    fix.vdop = data.dop.vdop;
    fix.tdop = data.dop.tdop;
    fix.gdop = data.dop.gdop;

    if (hasValidVariance(data)) {
      fix.position_covariance[0] = variance(data.fix.epx);
      fix.position_covariance[4] = variance(data.fix.epy);
      fix.position_covariance[8] = variance(data.fix.epv);
      fix.position_covariance_type = gps_msgs::msg::GPSFix::COVARIANCE_TYPE_DIAGONAL_KNOWN;
    } else {
      fix.position_covariance_type = gps_msgs::msg::GPSFix::COVARIANCE_TYPE_UNKNOWN;
    }

    if (context_.legacy_fix_semantics) {
      fix.err = data.fix.eph;
    } else {
      fix.err = data.fix.sep;
      fix.err_horz = data.fix.eph;
    }
    fix.err_vert = data.fix.epv;
    fix.err_track = data.fix.epd;
    fix.err_speed = data.fix.eps;
    fix.err_climb = data.fix.epc;
    fix.err_time = data.fix.ept;

    /* TODO: attitude */
  } else {
    /* Without a fix there is nothing to measure. Left at the message defaults
     * these would read 0, which looks like a real position (0N 0E), speed and
     * time; NaN is what GPSd and NavSatFix use for "unknown". The satellite
     * lists are still valid. pitch, roll and dip are never filled, fix or no
     * fix, and the covariance stays zero-filled and UNKNOWN.
     */
    const std::array<double *, 19> measurements = {
      &fix.time, &fix.latitude, &fix.longitude, &fix.altitude,
      &fix.track, &fix.speed, &fix.climb,
      &fix.pdop, &fix.hdop, &fix.vdop, &fix.tdop, &fix.gdop,
      &fix.err, &fix.err_horz, &fix.err_vert, &fix.err_track, &fix.err_speed, &fix.err_climb,
      &fix.err_time};
    for (double * field : measurements) {
      *field = std::numeric_limits<double>::quiet_NaN();
    }
  }

  gps_msgs::msg::GPSStatus & status = fix.status;
  status.header.stamp = stamp;

  // One entry per satellite: GPSStatus can't say which signal an entry is.
  const Satellites grouped = groupSignals(data, clampedVisibleSatellites(data));
  fillSatelliteCounts(data, grouped, status);

  const std::size_t visible = grouped.satellites.size();
  status.satellite_visible_prn.resize(visible);
  status.satellite_visible_z.resize(visible);
  status.satellite_visible_azimuth.resize(visible);
  status.satellite_visible_snr.resize(visible);
  status.satellite_used_prn.reserve(std::min<std::size_t>(status.satellites_used, visible));

  for (std::size_t i = 0; i < visible; ++i) {
    const auto & strongest = data.skyview[grouped.satellites[i].strongest];
    status.satellite_visible_prn[i] = strongest.PRN;
    status.satellite_visible_z[i] = toSatelliteInt(strongest.elevation);
    status.satellite_visible_azimuth[i] = toSatelliteInt(strongest.azimuth);
    status.satellite_visible_snr[i] = toSatelliteInt(strongest.ss);
    if (grouped.satellites[i].used) {
      status.satellite_used_prn.push_back(strongest.PRN);
    }
  }

  status.status = fix_status.status;
  status.motion_source = fix_status.motion_source;
  status.orientation_source = fix_status.orientation_source;
  status.position_source = fix_status.position_source;

  return fix;
}

gps_msgs::msg::GNSSFix GpsdParserBase::parseGnssFix(
  const gps_data_t & data,
  const rclcpp::Time & stamp) const
{
  using gps_msgs::msg::GNSSFix;
  using gps_msgs::msg::GNSSSignal;
  constexpr double kNaN = std::numeric_limits<double>::quiet_NaN();

  // A new message, so none of legacy_fix_semantics' old behaviour.
  const FixStatus fix_status = fixStatus(data, false);

  GNSSFix fix;
  fix.header.stamp = stamp;
  fix.header.frame_id = context_.frame_id;

  /* Without a fix there is nothing to measure, and every measurement is NaN,
   * GNSSFix's "unknown". Orientation is always unknown: GPSd's attitude
   * reports are not read yet.
   */
  const std::array<double *, 25> measurements = {
    &fix.latitude, &fix.longitude, &fix.altitude,
    &fix.course_over_ground, &fix.speed_over_ground, &fix.vertical_speed,
    &fix.roll, &fix.pitch, &fix.yaw, &fix.time,
    &fix.gdop, &fix.pdop, &fix.hdop, &fix.vdop, &fix.tdop,
    &fix.err_spherical, &fix.err_horizontal, &fix.err_vertical,
    &fix.err_course_over_ground, &fix.err_speed_over_ground, &fix.err_vertical_speed,
    &fix.err_time, &fix.err_roll, &fix.err_pitch, &fix.err_yaw};
  for (double * field : measurements) {
    *field = kNaN;
  }
  fix.position_covariance_type = GNSSFix::COVARIANCE_TYPE_UNKNOWN;

  if (fix_status.has_fix) {
    fix.latitude = data.fix.latitude;
    fix.longitude = data.fix.longitude;
    fix.altitude = ellipsoidAltitude(data);
    fix.course_over_ground = toRadians(data.fix.track);
    fix.speed_over_ground = data.fix.speed;
    fix.vertical_speed = data.fix.climb;
    fix.time = static_cast<double>(data.fix.time.tv_sec) +
      (static_cast<double>(data.fix.time.tv_nsec) / NANOSECONDS_IN_SECOND);

    fix.gdop = data.dop.gdop;
    fix.pdop = data.dop.pdop;
    fix.hdop = data.dop.hdop;
    fix.vdop = data.dop.vdop;
    fix.tdop = data.dop.tdop;

    fix.err_spherical = data.fix.sep;
    fix.err_horizontal = data.fix.eph;
    fix.err_vertical = data.fix.epv;
    fix.err_course_over_ground = toRadians(data.fix.epd);
    fix.err_speed_over_ground = data.fix.eps;
    fix.err_vertical_speed = data.fix.epc;
    fix.err_time = data.fix.ept;

    if (hasValidVariance(data)) {
      fix.position_covariance[0] = variance(data.fix.epx);
      fix.position_covariance[4] = variance(data.fix.epy);
      fix.position_covariance[8] = variance(data.fix.epv);
      fix.position_covariance_type = GNSSFix::COVARIANCE_TYPE_DIAGONAL_KNOWN;
    }
  }

  gps_msgs::msg::GNSSStatus & status = fix.status;
  status.header = fix.header;
  status.status = fix_status.status;
  status.motion_source = fix_status.motion_source;
  status.orientation_source = fix_status.orientation_source;
  status.position_source = fix_status.position_source;

  const int visible = clampedVisibleSatellites(data);
  fillSatelliteCounts(data, groupSignals(data, visible), status);

  // One entry per signal, as GPSd lists them.
  status.satellite_signals.resize(static_cast<std::size_t>(visible));
  for (int i = 0; i < visible; ++i) {
    const auto & entry = data.skyview[i];
    GNSSSignal & signal = status.satellite_signals[static_cast<std::size_t>(i)];
    signal.prn = entry.PRN;
    // gps.h: "ignore gnssid and sigid if svid is zero". Before GPSd 3.25
    // gnssid is a plain char, which may be signed.
    const int gnssid = static_cast<int>(entry.gnssid);
    const bool identified = entry.svid != 0 && gnssid >= 0 && gnssid < GNSSID_CNT;
    signal.gnss_id = identified ? static_cast<uint8_t>(gnssid) : GNSSSignal::GNSS_ID_UNKNOWN;
    signal.signal_id =
      identified ? static_cast<uint8_t>(entry.sigid) : GNSSSignal::SIGNAL_ID_UNKNOWN;
    signal.elevation = toRadians(entry.elevation);
    signal.azimuth = toRadians(entry.azimuth);
    signal.cn0 = entry.ss;
    signal.used = entry.used;
  }

  return fix;
}

std::optional<sensor_msgs::msg::NavSatFix> GpsdParserBase::parseNavSatFix(
  const gps_data_t & data, const rclcpp::Time & fallback_stamp) const
{
  sensor_msgs::msg::NavSatFix fix;

  /* TODO: Support SBAS and other GBAS. */

  /* GPSd leaves the fix time unset when the receiver has no time to give,
   * which a receiver without a fix often does not. Stamping with it would put
   * the message at the epoch. Also guard against values outside what
   * builtin_interfaces::msg::Time (int32_t sec, uint32_t nanosec < 1e9) can
   * represent: after January 2038, casting tv_sec to uint32_t wraps into a
   * negative int32_t and throws in rclcpp::Time (or silently wraps to 1902).
   */
  constexpr int64_t kMaxStampSec = std::numeric_limits<int32_t>::max();
  const bool have_nonzero_gps_time = (data.fix.time.tv_sec != 0) || (data.fix.time.tv_nsec != 0);
  const bool valid_gps_time =
    (data.fix.time.tv_sec >= 0) &&
    (static_cast<int64_t>(data.fix.time.tv_sec) <= kMaxStampSec) &&
    (data.fix.time.tv_nsec >= 0) &&
    (static_cast<int64_t>(data.fix.time.tv_nsec) < static_cast<int64_t>(NANOSECONDS_IN_SECOND)) &&
    have_nonzero_gps_time;
  if (context_.use_gps_time && valid_gps_time && isOnline(data)) {
    const int64_t stamp_ns =
      static_cast<int64_t>(data.fix.time.tv_sec) * static_cast<int64_t>(NANOSECONDS_IN_SECOND) +
      static_cast<int64_t>(data.fix.time.tv_nsec);
    fix.header.stamp = rclcpp::Time(stamp_ns);
  } else {
    if (context_.use_gps_time && have_nonzero_gps_time && isOnline(data)) {
      RCLCPP_WARN_ONCE(
        rclcpp::get_logger("gpsd_client"),
        "GPS fix time (%" PRId64 ".%09" PRId64 ") is outside the representable ROS Time range; "
        "falling back to node clock",
        static_cast<int64_t>(data.fix.time.tv_sec),
        static_cast<int64_t>(data.fix.time.tv_nsec));
    }
    fix.header.stamp = fallback_stamp;
  }

  fix.header.frame_id = context_.frame_id;

#ifdef NO_UNKNOWN_FIX
  fix.status.service = 0;  // Initialize to 0 before setting bits
#else
  fix.status.service = sensor_msgs::msg::NavSatStatus::SERVICE_UNKNOWN;
#endif
  const int visible = clampedVisibleSatellites(data);
  for (int i = 0; i < visible; ++i) {
    if (data.skyview[i].used) {
      if (data.skyview[i].gnssid == GNSSID_GPS) {
        fix.status.service |= sensor_msgs::msg::NavSatStatus::SERVICE_GPS;
      } else if (data.skyview[i].gnssid == GNSSID_GLO) {
        fix.status.service |= sensor_msgs::msg::NavSatStatus::SERVICE_GLONASS;
      } else if (data.skyview[i].gnssid == GNSSID_BD) {
        fix.status.service |= sensor_msgs::msg::NavSatStatus::SERVICE_COMPASS;
      } else if (data.skyview[i].gnssid == GNSSID_GAL) {
        fix.status.service |= sensor_msgs::msg::NavSatStatus::SERVICE_GALILEO;
      }
    }
  }

  if (data.fix.mode == MODE_2D || data.fix.mode == MODE_3D) {
    fix.status.status = mapNavSatStatus(getFixStatus(data), sbasAugmented(data));
  } else {
    fix.status.status = sensor_msgs::msg::NavSatStatus::STATUS_NO_FIX;
  }

  fix.latitude = data.fix.latitude;
  fix.longitude = data.fix.longitude;
  fix.altitude = ellipsoidAltitude(data);

  /* GPSd reports status=OK even when there is no current fix, as long as
   * there has been a fix previously. Throw out these fake results, which
   * have NaN variance.
   */
  if (context_.check_fix_by_variance && !hasValidVariance(data)) {
    return std::nullopt;
  }

  /* Covariance is a 3x3 matrix, and this sets the diagonal elements from the
   * reported uncertainties; see variance(). GPSd reports an uncertainty it
   * does not have as NaN, and NavSatFix has no way to mark individual elements
   * as missing, while downstream consumers are entitled to treat a KNOWN
   * covariance as usable numbers. So the matrix is only advertised as known
   * when every uncertainty the fix needs is finite (see hasValidVariance());
   * otherwise it stays zero-filled and UNKNOWN. This matters when
   * check_fix_by_variance is off because when it is on, such a fix has already
   * been dropped above.
   *
   * The one NaN a known matrix can hold is the vertical variance of a 2D fix,
   * whose altitude is NaN too: a consumer that reads z already has to handle
   * an unknown altitude, and the horizontal variances are kept.
   */
  if (hasValidVariance(data)) {
    // legacy_fix_semantics keeps what earlier releases published: the
    // uncertainties themselves, in meters, rather than variances.
    const bool legacy = context_.legacy_fix_semantics;
    fix.position_covariance[0] = legacy ? data.fix.epx : variance(data.fix.epx);
    fix.position_covariance[4] = legacy ? data.fix.epy : variance(data.fix.epy);
    fix.position_covariance[8] = legacy ? data.fix.epv : variance(data.fix.epv);

    fix.position_covariance_type =
      sensor_msgs::msg::NavSatFix::COVARIANCE_TYPE_DIAGONAL_KNOWN;
  } else {
    fix.position_covariance_type =
      sensor_msgs::msg::NavSatFix::COVARIANCE_TYPE_UNKNOWN;
  }

  return fix;
}

}  // namespace gpsd_client
