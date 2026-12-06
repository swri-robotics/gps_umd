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

#ifndef GPSD_CLIENT__GPSD_PARSER_HPP_
#define GPSD_CLIENT__GPSD_PARSER_HPP_

#include <optional>
#include <string>

#include <gps_msgs/msg/gps_fix.hpp>
#include <gps_msgs/msg/gnss_fix.hpp>
#include <rclcpp/time.hpp>
#include <sensor_msgs/msg/nav_sat_fix.hpp>

#include <gpsd_client/gps.hpp>

namespace gpsd_client
{

/// Options controlling how GPSd reports are converted into ROS messages.
/// The default uncertainty_to_sigma: GPSd's error estimates are meant as 95%
/// figures, and 1.96 standard deviations covers 95% of a normal distribution.
inline constexpr double kDefaultUncertaintyToSigma = 1.96;

struct ParserContext
{
  std::string frame_id;
  bool use_gps_time;
  bool check_fix_by_variance;
  /// Report a DGPS fix as SBAS regardless of whether an SBAS satellite was
  /// used in the solution. Some receivers apply SBAS corrections without
  /// listing the SBAS satellite in the skyview.
  bool override_augmentation_source;
  /// What GPSd's epx, epy and epv are divided by to give a standard deviation,
  /// before squaring into a variance. See GpsdParserBase::variance().
  double uncertainty_to_sigma = kDefaultUncertaintyToSigma;
  /// Publish fix (NavSatFix) the way releases before this option did, with
  /// GPSd's uncertainties copied into the covariance unscaled.
  bool legacy_fix_semantics = false;
};

/// Converts GPSd's gps_data_t reports into ROS messages.
///
/// Implementations are specific to a range of GPSd API versions and are
/// obtained through GpsdParserFactory. Each parser is named after the highest
/// GPSD_API_MAJOR_VERSION it supports.
class GpsdParser
{
public:
  virtual ~GpsdParser() = default;

  /// True if GPSd reports a device online for this report.
  [[nodiscard]] virtual bool isOnline(const gps_data_t & data) const = 0;

  /// Convert a report into a GPSFix message stamped with @p stamp.
  ///
  /// GPSStatus has no way to say which signal an entry is, so a satellite
  /// GPSd reports several signals for is one entry here, with the strongest
  /// signal's SNR. parseGnssFix() keeps them apart.
  [[nodiscard]] virtual gps_msgs::msg::GPSFix parseGpsFix(
    const gps_data_t & data,
    const rclcpp::Time & stamp) const = 0;

  /// Convert a report into a GNSSFix message stamped with @p stamp: the fix of
  /// parseGpsFix() in REP 103 units, with one entry per signal. GNSSFix is new,
  /// so legacy_fix_semantics does not apply to it.
  [[nodiscard]] virtual gps_msgs::msg::GNSSFix parseGnssFix(
    const gps_data_t & data,
    const rclcpp::Time & stamp) const = 0;

  /// Convert a report into a NavSatFix message.
  ///
  /// The message is stamped with GPS time when the context enables
  /// use_gps_time, otherwise with @p fallback_stamp. Returns std::nullopt when
  /// the fix is rejected by the variance check and should not be published.
  [[nodiscard]] virtual std::optional<sensor_msgs::msg::NavSatFix> parseNavSatFix(
    const gps_data_t & data, const rclcpp::Time & fallback_stamp) const = 0;
};

}  // namespace gpsd_client

#endif  // GPSD_CLIENT__GPSD_PARSER_HPP_
