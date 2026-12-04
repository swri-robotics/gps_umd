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

#ifndef RQT_GPS_SKYVIEW__SKYVIEW_DATA_HPP_
#define RQT_GPS_SKYVIEW__SKYVIEW_DATA_HPP_

#include <cstddef>
#include <cstdint>
#include <deque>
#include <map>
#include <optional>
#include <string>
#include <utility>
#include <vector>

#include <gps_msgs/msg/gps_fix.hpp>
#include <gps_msgs/msg/gps_status.hpp>

namespace rqt_gps_skyview
{

inline constexpr const char * kGpsFixMsgType = "gps_msgs/msg/GPSFix";
inline constexpr const char * kGpsStatusMsgType = "gps_msgs/msg/GPSStatus";

enum class ColorMode
{
  Snr,
  Constellation
};

struct RgbColor
{
  int r{0};
  int g{0};
  int b{0};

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
inline constexpr RgbColor kSnrColorNone{128, 136, 149};    // No SNR / 0 dB
inline constexpr RgbColor kSnrColorWeak{229, 72, 77};      // < 20 dB (Mapviz #e5484d)
inline constexpr RgbColor kSnrColorFair{227, 152, 42};     // 20 - 29 dB
inline constexpr RgbColor kSnrColorGood{123, 184, 50};     // 30 - 39 dB
inline constexpr RgbColor kSnrColorStrong{47, 191, 74};    // >= 40 dB (Mapviz #2fbf4a)

struct SatelliteInfo
{
  int32_t prn{0};
  std::optional<int32_t> elevation;
  std::optional<int32_t> azimuth;
  std::optional<int32_t> snr;
  bool used{false};
  std::string constellation;

  bool has_position() const noexcept
  {
    return elevation.has_value() && azimuth.has_value();
  }
};

struct SkyviewSnapshot
{
  std::string source_type;
  double stamp_sec{0.0};
  std::string frame_id;
  int16_t fix_status{0};
  std::string fix_status_label;
  std::string fix_status_level;
  int satellites_used{0};
  int satellites_visible{0};
  std::vector<SatelliteInfo> satellites;
  double received_monotonic{0.0};
  std::optional<double> latitude;
  std::optional<double> longitude;
  std::optional<double> altitude;
  std::optional<double> hdop;
  std::optional<double> vdop;
  std::optional<double> pdop;
};

bool is_supported_msg_type(const std::string & msg_type);

std::string color_mode_to_string(ColorMode mode);
ColorMode color_mode_from_string(const std::string & value);

double monotonic_seconds();

std::string infer_constellation(int32_t prn);
RgbColor constellation_rgb(const std::string & constellation);
RgbColor snr_to_rgb(std::optional<int32_t> snr);
RgbColor satellite_rgb(const SatelliteInfo & sat, ColorMode color_mode = ColorMode::Snr);

std::string fix_status_label(int16_t status);
std::string fix_status_level(int16_t status);

std::pair<double, double> polar_to_xy(
  double elevation_deg,
  double azimuth_deg,
  double center_x,
  double center_y,
  double radius);

SkyviewSnapshot snapshot_from_gps_status(
  const gps_msgs::msg::GPSStatus & msg,
  std::optional<double> received_monotonic = std::nullopt);

SkyviewSnapshot snapshot_from_gps_fix(
  const gps_msgs::msg::GPSFix & msg,
  std::optional<double> received_monotonic = std::nullopt);

inline constexpr std::size_t kDefaultMaxTrailPoints = 120;

class TrailHistory
{
public:
  using TrailPoint = std::pair<int32_t, int32_t>;
  using TrailMap = std::map<int32_t, std::vector<TrailPoint>>;

  explicit TrailHistory(std::size_t max_points = kDefaultMaxTrailPoints);

  void record(const SkyviewSnapshot & snapshot);
  void clear();
  TrailMap trails() const;

private:
  std::size_t max_points_;
  std::map<int32_t, std::deque<TrailPoint>> trails_;
};

}  // namespace rqt_gps_skyview

#endif  // RQT_GPS_SKYVIEW__SKYVIEW_DATA_HPP_
