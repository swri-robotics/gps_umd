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

#include <gtest/gtest.h>

#include <cmath>
#include <cstdint>
#include <ctime>
#include <initializer_list>
#include <limits>
#include <memory>
#include <optional>
#include <string>
#include <type_traits>
#include <vector>

#include <gps_msgs/msg/gps_fix.hpp>
#include <gps_msgs/msg/gps_status.hpp>
#include <gps_msgs/msg/gnss_fix.hpp>
#include <gps_msgs/msg/gnss_signal.hpp>
#include <gps_msgs/msg/gnss_status.hpp>
#include <rclcpp/rclcpp.hpp>
#include <sensor_msgs/msg/nav_sat_fix.hpp>
#include <sensor_msgs/msg/nav_sat_status.hpp>

#include <gpsd_client/gps.hpp>
#include <gpsd_client/gpsd_parser.hpp>
#include <gpsd_client/gpsd_parser_factory.hpp>

namespace
{

// The tests, like the parsers, can only compile against the single installed
// libgps header, so they exercise whichever parser the factory selects. Where
// the fix status lives depends on that header, and is isolated here.
//
// HAVE_GPS_FIX_STATUS comes from CheckStructHasMember in CMakeLists.txt and
// asks the header directly rather than inferring from the version. GPSd moved
// the status from gps_data_t to gps_fix_t on the API 10 bump commit itself, so
// a version comparison happens to work here -- but one API pair spans a range
// of header states, so version arithmetic does not answer "has this member" in
// general. See docs/gpsd-quirks.md.
void setFixStatus(gps_data_t & data, int status)
{
#ifdef HAVE_GPS_FIX_STATUS
  data.fix.status = status;
#else
  data.status = status;
#endif
}

using gpsd_client::gps_h::kStatusDgps;
using gpsd_client::gps_h::kStatusGps;

/// The variance published for a GPSd uncertainty, with GPSd's 95% figure
/// taken as 1.96 standard deviations unless told otherwise.
double expectedVariance(double uncertainty, double to_sigma = 1.96)
{
  const double sigma = uncertainty / to_sigma;
  return sigma * sigma;
}

gpsd_client::ParserContext makeContext()
{
  gpsd_client::ParserContext context;
  context.frame_id = "gps";
  context.use_gps_time = false;
  context.check_fix_by_variance = false;
  context.override_augmentation_source = false;
  return context;
}

// A plausible online 3D fix with two used GPS satellites.
gps_data_t makeThreeDFix()
{
  gps_data_t data{};

  data.online.tv_sec = 100;
  data.fix.mode = MODE_3D;
  setFixStatus(data, kStatusGps);

  data.fix.time.tv_sec = 1700000000;
  data.fix.time.tv_nsec = 500000000;

  data.fix.latitude = 29.44;
  data.fix.longitude = -98.61;
  // As GPSd fills them: the deprecated member carries sea level, not the
  // ellipsoid height NavSatFix wants.
  data.fix.altHAE = 250.0;
  data.fix.altMSL = 280.0;
  data.fix.altitude = 280.0;
  data.fix.track = 90.0;
  data.fix.speed = 2.5;
  data.fix.climb = 0.25;

  data.fix.epx = 1.5;
  data.fix.epy = 2.5;
  data.fix.epv = 3.5;
  data.fix.epd = 0.5;
  data.fix.eps = 0.75;
  data.fix.epc = 1.25;
  data.fix.ept = 0.005;
  data.fix.eph = 4.5;
  data.fix.sep = 5.5;

  data.dop.pdop = 1.1;
  data.dop.hdop = 1.2;
  data.dop.vdop = 1.3;
  data.dop.tdop = 1.4;
  data.dop.gdop = 1.5;

  data.satellites_used = 2;
  data.satellites_visible = 3;
  for (int i = 0; i < 3; ++i) {
    data.skyview[i].PRN = 10 + i;
    data.skyview[i].elevation = 30 + i;
    data.skyview[i].azimuth = 100 + i;
    data.skyview[i].ss = 40 + i;
    data.skyview[i].gnssid = GNSSID_GPS;
    data.skyview[i].used = i < 2;
  }

  return data;
}

/// One skyview[] entry: a signal from a satellite.
struct Signal
{
  int prn;
  int sigid;
  double ss;
  bool used;
};

/* A dual-band u-blox F9P's sky, as GPSd reports it: each of four GPS
 * satellites twice, for L1 C/A (sigid 0) and L2 CL (sigid 3), and a fifth
 * tracked on L1 only. satellites_used is what libgps counts: used entries,
 * which is signals, not satellites.
 */
gps_data_t makeDualBandFix()
{
  gps_data_t data = makeThreeDFix();
  const std::vector<Signal> signals = {
    {4, 0, 19.0, false}, {9, 0, 25.0, true}, {26, 0, 26.0, true}, {27, 0, 27.0, true},
    {4, 3, 22.0, false}, {9, 3, 20.0, true}, {26, 3, 20.0, true}, {27, 3, 15.0, true},
    {12, 0, 33.0, true},
  };
  data.satellites_visible = static_cast<int>(signals.size());
  data.satellites_used = 7;
  for (size_t i = 0; i < signals.size(); ++i) {
    auto & entry = data.skyview[i];
    entry = {};
    entry.PRN = static_cast<decltype(entry.PRN)>(signals[i].prn);
    entry.svid = static_cast<decltype(entry.svid)>(signals[i].prn);
    entry.gnssid = GNSSID_GPS;
    entry.sigid = static_cast<decltype(entry.sigid)>(signals[i].sigid);
    // The same position for every signal of a satellite, as GPSd reports it.
    entry.elevation = signals[i].prn;
    entry.azimuth = 10.0 * signals[i].prn;
    entry.ss = signals[i].ss;
    entry.used = signals[i].used;
  }
  return data;
}

std::unique_ptr<gpsd_client::GpsdParser> makeParser(
  const gpsd_client::ParserContext & context = makeContext())
{
  return gpsd_client::GpsdParserFactory::create(context);
}

}  // namespace

TEST(GpsdParser, ReportsOnline)
{
  auto parser = makeParser();

  gps_data_t data{};
  EXPECT_FALSE(parser->isOnline(data));

  data.online.tv_sec = 100;
  EXPECT_TRUE(parser->isOnline(data));
}

TEST(GpsdParser, ThreeDFixPopulatesGpsFix)
{
  auto parser = makeParser();
  gps_data_t data = makeThreeDFix();

  gps_msgs::msg::GPSFix fix = parser->parseGpsFix(data, rclcpp::Time(42, 0));

  EXPECT_EQ(fix.header.frame_id, "gps");
  EXPECT_EQ(fix.header.stamp.sec, 42);

  EXPECT_DOUBLE_EQ(fix.latitude, 29.44);
  EXPECT_DOUBLE_EQ(fix.longitude, -98.61);
  EXPECT_DOUBLE_EQ(fix.altitude, 250.0);
  EXPECT_DOUBLE_EQ(fix.track, 90.0);
  EXPECT_DOUBLE_EQ(fix.speed, 2.5);
  EXPECT_DOUBLE_EQ(fix.climb, 0.25);
  EXPECT_DOUBLE_EQ(fix.time, 1700000000.5);

  EXPECT_DOUBLE_EQ(fix.pdop, 1.1);
  EXPECT_DOUBLE_EQ(fix.hdop, 1.2);
  EXPECT_DOUBLE_EQ(fix.vdop, 1.3);
  EXPECT_DOUBLE_EQ(fix.tdop, 1.4);
  EXPECT_DOUBLE_EQ(fix.gdop, 1.5);

  EXPECT_DOUBLE_EQ(fix.err, 5.5);
  EXPECT_DOUBLE_EQ(fix.err_horz, 4.5);
  EXPECT_DOUBLE_EQ(fix.err_vert, 3.5);
  EXPECT_DOUBLE_EQ(fix.err_track, 0.5);
  EXPECT_DOUBLE_EQ(fix.err_speed, 0.75);
  EXPECT_DOUBLE_EQ(fix.err_climb, 1.25);
  EXPECT_DOUBLE_EQ(fix.err_time, 0.005);

  EXPECT_DOUBLE_EQ(fix.position_covariance[0], expectedVariance(1.5));
  EXPECT_DOUBLE_EQ(fix.position_covariance[4], expectedVariance(2.5));
  EXPECT_DOUBLE_EQ(fix.position_covariance[8], expectedVariance(3.5));
  EXPECT_EQ(
    fix.position_covariance_type, gps_msgs::msg::GPSFix::COVARIANCE_TYPE_DIAGONAL_KNOWN);

  EXPECT_EQ(fix.status.status, gps_msgs::msg::GPSStatus::STATUS_FIX);
  EXPECT_EQ(fix.status.satellites_used, 2);
  ASSERT_EQ(fix.status.satellite_used_prn.size(), 2u);
  EXPECT_EQ(fix.status.satellite_used_prn[0], 10);
  EXPECT_EQ(fix.status.satellite_used_prn[1], 11);
  EXPECT_EQ(fix.status.satellites_visible, 3);
  ASSERT_EQ(fix.status.satellite_visible_prn.size(), 3u);
  EXPECT_EQ(fix.status.satellite_visible_prn[2], 12);
  EXPECT_EQ(fix.status.satellite_visible_z[2], 32);
  EXPECT_EQ(fix.status.satellite_visible_azimuth[2], 102);
  EXPECT_EQ(fix.status.satellite_visible_snr[2], 42);
}

TEST(GpsdParser, ThreeDFixPopulatesNavSatFix)
{
  auto parser = makeParser();
  gps_data_t data = makeThreeDFix();

  auto fix = parser->parseNavSatFix(data, rclcpp::Time(42, 0));

  ASSERT_TRUE(fix.has_value());
  EXPECT_EQ(fix->header.frame_id, "gps");
  EXPECT_EQ(fix->status.status, sensor_msgs::msg::NavSatStatus::STATUS_FIX);
  EXPECT_EQ(fix->status.service, sensor_msgs::msg::NavSatStatus::SERVICE_GPS);
  EXPECT_DOUBLE_EQ(fix->latitude, 29.44);
  EXPECT_DOUBLE_EQ(fix->longitude, -98.61);
  EXPECT_DOUBLE_EQ(fix->altitude, 250.0);
  // GPSd's uncertainties are meters; the covariance holds variances, m².
  EXPECT_DOUBLE_EQ(fix->position_covariance[0], expectedVariance(1.5));
  EXPECT_DOUBLE_EQ(fix->position_covariance[4], expectedVariance(2.5));
  EXPECT_DOUBLE_EQ(fix->position_covariance[8], expectedVariance(3.5));
  // The off-diagonal terms are unknown to GPSd and stay zero.
  EXPECT_DOUBLE_EQ(fix->position_covariance[1], 0.0);
  EXPECT_DOUBLE_EQ(fix->position_covariance[5], 0.0);
  EXPECT_EQ(
    fix->position_covariance_type,
    sensor_msgs::msg::NavSatFix::COVARIANCE_TYPE_DIAGONAL_KNOWN);
}

TEST(GpsdParser, TwoDFixHasNanAltitude)
{
  auto parser = makeParser();
  gps_data_t data = makeThreeDFix();
  data.fix.mode = MODE_2D;

  gps_msgs::msg::GPSFix fix = parser->parseGpsFix(data, rclcpp::Time(42, 0));

  EXPECT_EQ(fix.status.status, gps_msgs::msg::GPSStatus::STATUS_FIX);
  EXPECT_DOUBLE_EQ(fix.latitude, 29.44);
  EXPECT_TRUE(std::isnan(fix.altitude));

  auto navsat_fix = parser->parseNavSatFix(data, rclcpp::Time(42, 0));
  ASSERT_TRUE(navsat_fix.has_value());
  EXPECT_EQ(navsat_fix->status.status, sensor_msgs::msg::NavSatStatus::STATUS_FIX);
  EXPECT_DOUBLE_EQ(navsat_fix->latitude, 29.44);
  EXPECT_TRUE(std::isnan(navsat_fix->altitude));
}

TEST(GpsdParser, AltitudeIsAboveTheEllipsoid)
{
  // NavSatFix defines altitude as height above the WGS 84 ellipsoid. GPSd's
  // deprecated altitude member is height above sea level whenever it has one.
  auto parser = makeParser();
  gps_data_t data = makeThreeDFix();
  data.fix.altHAE = -44.3;
  data.fix.altMSL = -30.4;
  data.fix.altitude = -30.4;

  EXPECT_DOUBLE_EQ(parser->parseGpsFix(data, rclcpp::Time(42, 0)).altitude, -44.3);
  auto navsat_fix = parser->parseNavSatFix(data, rclcpp::Time(42, 0));
  ASSERT_TRUE(navsat_fix.has_value());
  EXPECT_DOUBLE_EQ(navsat_fix->altitude, -44.3);
}

TEST(GpsdParser, NoFixSetsNoFixStatus)
{
  auto parser = makeParser();
  gps_data_t data = makeThreeDFix();
  data.fix.mode = MODE_NO_FIX;

  gps_msgs::msg::GPSFix fix = parser->parseGpsFix(data, rclcpp::Time(42, 0));
  EXPECT_EQ(fix.status.status, gps_msgs::msg::GPSStatus::STATUS_NO_FIX);
  // Without a fix every measurement is unknown, not 0: 0,0 is a real place.
  const std::vector<double> measurements = {
    fix.time, fix.latitude, fix.longitude, fix.altitude, fix.track, fix.speed,
    fix.climb, fix.pdop, fix.hdop, fix.vdop, fix.tdop, fix.gdop, fix.err,
    fix.err_horz, fix.err_vert, fix.err_track, fix.err_speed, fix.err_climb,
    fix.err_time};
  for (const double value : measurements) {
    EXPECT_TRUE(std::isnan(value));
  }
  // The skyview is still valid, and there is no covariance to report.
  EXPECT_EQ(fix.status.satellites_visible, 3);
  EXPECT_EQ(fix.position_covariance_type, gps_msgs::msg::GPSFix::COVARIANCE_TYPE_UNKNOWN);

  auto navsat_fix = parser->parseNavSatFix(data, rclcpp::Time(42, 0));
  ASSERT_TRUE(navsat_fix.has_value());  // variance check is off
  EXPECT_EQ(navsat_fix->status.status, sensor_msgs::msg::NavSatStatus::STATUS_NO_FIX);
}

TEST(GpsdParser, InvalidVarianceRejectsNavSatFixOnly)
{
  auto context = makeContext();
  context.check_fix_by_variance = true;
  auto parser = makeParser(context);

  gps_data_t data = makeThreeDFix();
  data.fix.epx = std::nan("");

  // The NavSatFix is suppressed entirely ...
  EXPECT_FALSE(parser->parseNavSatFix(data, rclcpp::Time(42, 0)).has_value());

  // ... while the GPSFix is still produced, downgraded to NO_FIX.
  gps_msgs::msg::GPSFix fix = parser->parseGpsFix(data, rclcpp::Time(42, 0));
  EXPECT_EQ(fix.status.status, gps_msgs::msg::GPSStatus::STATUS_NO_FIX);
}

TEST(GpsdParser, NanVarianceMarksCovarianceUnknown)
{
  // With the variance check off, a fix with a NaN variance is still published,
  // so it must not claim to carry a known covariance.
  auto parser = makeParser();

  gps_data_t data = makeThreeDFix();
  data.fix.epv = std::nan("");

  auto fix = parser->parseNavSatFix(data, rclcpp::Time(42, 0));

  ASSERT_TRUE(fix.has_value());
  EXPECT_EQ(
    fix->position_covariance_type,
    sensor_msgs::msg::NavSatFix::COVARIANCE_TYPE_UNKNOWN);
  // An unknown covariance is zero-filled; no NaN reaches subscribers.
  for (const double element : fix->position_covariance) {
    EXPECT_DOUBLE_EQ(element, 0.0);
  }

  // The same goes for GPSFix.
  gps_msgs::msg::GPSFix gps_fix = parser->parseGpsFix(data, rclcpp::Time(42, 0));
  EXPECT_EQ(
    gps_fix.position_covariance_type, gps_msgs::msg::GPSFix::COVARIANCE_TYPE_UNKNOWN);
  for (const double element : gps_fix.position_covariance) {
    EXPECT_DOUBLE_EQ(element, 0.0);
  }
}

TEST(GpsdParser, TwoDFixKeepsItsHorizontalCovariance)
{
  // GPSd rarely has a vertical uncertainty without an altitude. The horizontal
  // variances are still known, and the vertical one is NaN, like the altitude.
  auto parser = makeParser();
  gps_data_t data = makeThreeDFix();
  data.fix.mode = MODE_2D;
  data.fix.epv = std::nan("");

  auto fix = parser->parseNavSatFix(data, rclcpp::Time(42, 0));
  ASSERT_TRUE(fix.has_value());
  EXPECT_EQ(
    fix->position_covariance_type, sensor_msgs::msg::NavSatFix::COVARIANCE_TYPE_DIAGONAL_KNOWN);
  EXPECT_DOUBLE_EQ(fix->position_covariance[0], expectedVariance(1.5));
  EXPECT_DOUBLE_EQ(fix->position_covariance[4], expectedVariance(2.5));
  EXPECT_TRUE(std::isnan(fix->position_covariance[8]));
  EXPECT_TRUE(std::isnan(fix->altitude));

  gps_msgs::msg::GPSFix gps_fix = parser->parseGpsFix(data, rclcpp::Time(42, 0));
  EXPECT_EQ(
    gps_fix.position_covariance_type, gps_msgs::msg::GPSFix::COVARIANCE_TYPE_DIAGONAL_KNOWN);
  EXPECT_DOUBLE_EQ(gps_fix.position_covariance[0], expectedVariance(1.5));
  EXPECT_DOUBLE_EQ(gps_fix.position_covariance[4], expectedVariance(2.5));
  EXPECT_TRUE(std::isnan(gps_fix.position_covariance[8]));
}

TEST(GpsdParser, TwoDFixWithoutAHorizontalUncertaintyIsUnknown)
{
  auto parser = makeParser();
  gps_data_t data = makeThreeDFix();
  data.fix.mode = MODE_2D;
  data.fix.epy = std::nan("");

  auto fix = parser->parseNavSatFix(data, rclcpp::Time(42, 0));
  ASSERT_TRUE(fix.has_value());
  EXPECT_EQ(fix->position_covariance_type, sensor_msgs::msg::NavSatFix::COVARIANCE_TYPE_UNKNOWN);
  EXPECT_EQ(
    parser->parseGpsFix(data, rclcpp::Time(42, 0)).position_covariance_type,
    gps_msgs::msg::GPSFix::COVARIANCE_TYPE_UNKNOWN);
}

TEST(GpsdParser, CheckFixByVarianceHoldsA2DFixOnlyToItsHorizontalUncertainties)
{
  auto context = makeContext();
  context.check_fix_by_variance = true;
  auto parser = makeParser(context);

  gps_data_t two_d = makeThreeDFix();
  two_d.fix.mode = MODE_2D;
  two_d.fix.epv = std::nan("");
  EXPECT_TRUE(parser->parseNavSatFix(two_d, rclcpp::Time(42, 0)).has_value());
  EXPECT_EQ(
    parser->parseGpsFix(two_d, rclcpp::Time(42, 0)).status.status,
    gps_msgs::msg::GPSStatus::STATUS_FIX);

  // Without a horizontal uncertainty it is still dropped ...
  gps_data_t no_epx = two_d;
  no_epx.fix.epx = std::nan("");
  EXPECT_FALSE(parser->parseNavSatFix(no_epx, rclcpp::Time(42, 0)).has_value());
  EXPECT_EQ(
    parser->parseGpsFix(no_epx, rclcpp::Time(42, 0)).status.status,
    gps_msgs::msg::GPSStatus::STATUS_NO_FIX);

  // ... and a 3D fix still needs its vertical one.
  gps_data_t three_d = makeThreeDFix();
  three_d.fix.epv = std::nan("");
  EXPECT_FALSE(parser->parseNavSatFix(three_d, rclcpp::Time(42, 0)).has_value());
}

TEST(GpsdParser, UncertaintyToSigmaScalesTheCovariance)
{
  // 1.0 treats GPSd's uncertainties as standard deviations.
  auto context = makeContext();
  context.uncertainty_to_sigma = 1.0;
  auto parser = makeParser(context);
  gps_data_t data = makeThreeDFix();

  auto navsat_fix = parser->parseNavSatFix(data, rclcpp::Time(42, 0));
  ASSERT_TRUE(navsat_fix.has_value());
  EXPECT_DOUBLE_EQ(navsat_fix->position_covariance[0], 2.25);
  EXPECT_DOUBLE_EQ(navsat_fix->position_covariance[4], 6.25);
  EXPECT_DOUBLE_EQ(navsat_fix->position_covariance[8], 12.25);

  gps_msgs::msg::GPSFix gps_fix = parser->parseGpsFix(data, rclcpp::Time(42, 0));
  EXPECT_DOUBLE_EQ(gps_fix.position_covariance[0], 2.25);
  EXPECT_DOUBLE_EQ(gps_fix.position_covariance[4], 6.25);
  EXPECT_DOUBLE_EQ(gps_fix.position_covariance[8], 12.25);
}

TEST(GpsdParser, LegacyFixSemanticsKeepsTheOldNavSatFixCovariance)
{
  auto context = makeContext();
  context.legacy_fix_semantics = true;
  auto parser = makeParser(context);
  gps_data_t data = makeThreeDFix();

  // NavSatFix carries the uncertainties themselves, as it used to.
  auto navsat_fix = parser->parseNavSatFix(data, rclcpp::Time(42, 0));
  ASSERT_TRUE(navsat_fix.has_value());
  EXPECT_DOUBLE_EQ(navsat_fix->position_covariance[0], 1.5);
  EXPECT_DOUBLE_EQ(navsat_fix->position_covariance[4], 2.5);
  EXPECT_DOUBLE_EQ(navsat_fix->position_covariance[8], 3.5);
  EXPECT_EQ(
    navsat_fix->position_covariance_type,
    sensor_msgs::msg::NavSatFix::COVARIANCE_TYPE_DIAGONAL_KNOWN);

  // GPSFix never had a covariance to be compatible with, so it gets variances,
  // while keeping eph in err and leaving err_horz at 0 under legacy semantics.
  gps_msgs::msg::GPSFix gps_fix = parser->parseGpsFix(data, rclcpp::Time(42, 0));
  EXPECT_DOUBLE_EQ(gps_fix.position_covariance[0], expectedVariance(1.5));
  EXPECT_DOUBLE_EQ(gps_fix.err, 4.5);
  EXPECT_DOUBLE_EQ(gps_fix.err_horz, 0.0);
}

TEST(GpsdParser, ServiceBitmaskAndSbasStatus)
{
  auto parser = makeParser();
  gps_data_t data = makeThreeDFix();
  setFixStatus(data, kStatusDgps);
  data.skyview[1].gnssid = GNSSID_GLO;
  data.skyview[2].gnssid = GNSSID_SBAS;
  data.skyview[2].used = true;
  data.satellites_used = 3;

  auto navsat_fix = parser->parseNavSatFix(data, rclcpp::Time(42, 0));
  ASSERT_TRUE(navsat_fix.has_value());
  EXPECT_EQ(
    navsat_fix->status.service,
    sensor_msgs::msg::NavSatStatus::SERVICE_GPS |
    sensor_msgs::msg::NavSatStatus::SERVICE_GLONASS);
  EXPECT_EQ(navsat_fix->status.status, sensor_msgs::msg::NavSatStatus::STATUS_SBAS_FIX);

  gps_msgs::msg::GPSFix fix = parser->parseGpsFix(data, rclcpp::Time(42, 0));
  EXPECT_EQ(fix.status.status, gps_msgs::msg::GPSStatus::STATUS_SBAS_FIX);
}

TEST(GpsdParser, DgpsStatusWithoutSbas)
{
  auto parser = makeParser();
  gps_data_t data = makeThreeDFix();
  setFixStatus(data, kStatusDgps);

  gps_msgs::msg::GPSFix fix = parser->parseGpsFix(data, rclcpp::Time(42, 0));
  EXPECT_EQ(fix.status.status, gps_msgs::msg::GPSStatus::STATUS_DGPS_FIX);

  auto navsat_fix = parser->parseNavSatFix(data, rclcpp::Time(42, 0));
  ASSERT_TRUE(navsat_fix.has_value());
  EXPECT_EQ(navsat_fix->status.status, sensor_msgs::msg::NavSatStatus::STATUS_GBAS_FIX);
}

namespace
{
struct StatusCase
{
  const char * name;
  int gpsd_status;
  int16_t gps_status;
  int8_t navsat_status;
  uint16_t position_source;
  uint16_t motion_source;
};

void checkStatus(const gpsd_client::ParserContext & context, const StatusCase & c)
{
  SCOPED_TRACE(c.name);
  auto parser = makeParser(context);
  gps_data_t data = makeThreeDFix();
  setFixStatus(data, c.gpsd_status);

  gps_msgs::msg::GPSFix fix = parser->parseGpsFix(data, rclcpp::Time(42, 0));
  EXPECT_EQ(fix.status.status, c.gps_status);
  EXPECT_EQ(fix.status.position_source, c.position_source);
  EXPECT_EQ(fix.status.motion_source, c.motion_source);
  EXPECT_EQ(fix.status.orientation_source, c.motion_source);

  auto navsat_fix = parser->parseNavSatFix(data, rclcpp::Time(42, 0));
  ASSERT_TRUE(navsat_fix.has_value());
  EXPECT_EQ(navsat_fix->status.status, c.navsat_status);
}
}  // namespace

TEST(GpsdParser, MapsEveryGpsdStatus)
{
  using gps_msgs::msg::GPSStatus;
  using sensor_msgs::msg::NavSatStatus;
  using gpsd_client::gps_h::kStatusDr;
  using gpsd_client::gps_h::kStatusGnssDr;
  using gpsd_client::gps_h::kStatusRtkFix;
  using gpsd_client::gps_h::kStatusRtkFloat;
  using gpsd_client::gps_h::kStatusSim;
  using gpsd_client::gps_h::kStatusTime;
  constexpr uint16_t kGps = GPSStatus::SOURCE_GPS;
  constexpr uint16_t kPoints = GPSStatus::SOURCE_POINTS;
  constexpr uint16_t kNone = GPSStatus::SOURCE_NONE;
  const std::vector<StatusCase> cases = {
    {"GPS", kStatusGps, GPSStatus::STATUS_FIX, NavSatStatus::STATUS_FIX, kGps, kPoints},
    {"DGPS", kStatusDgps, GPSStatus::STATUS_DGPS_FIX, NavSatStatus::STATUS_GBAS_FIX, kGps,
      kPoints},
    {"RTK fixed", kStatusRtkFix, GPSStatus::STATUS_RTK_FIX, NavSatStatus::STATUS_GBAS_FIX,
      kGps, kPoints},
    {"RTK float", kStatusRtkFloat, GPSStatus::STATUS_RTK_FLOAT,
      NavSatStatus::STATUS_GBAS_FIX, kGps, kPoints},
    // Dead reckoning alone has no GNSS in it, so it claims no source.
    {"DR", kStatusDr, GPSStatus::STATUS_DR_FIX, NavSatStatus::STATUS_FIX, kNone, kNone},
    // GNSS aided by dead reckoning is still a GNSS fix.
    {"GNSS+DR", kStatusGnssDr, GPSStatus::STATUS_FIX, NavSatStatus::STATUS_FIX, kGps,
      kPoints},
    {"time only", kStatusTime, GPSStatus::STATUS_TIME_FIX, NavSatStatus::STATUS_FIX, kGps,
      kPoints},
    {"simulated", kStatusSim, GPSStatus::STATUS_SIM_FIX, NavSatStatus::STATUS_FIX, kGps,
      kPoints},
    // Anything else, such as unknown (0) or PPS (9), is a plain fix.
    {"unknown", 0, GPSStatus::STATUS_FIX, NavSatStatus::STATUS_FIX, kGps, kPoints},
    {"PPS", 9, GPSStatus::STATUS_FIX, NavSatStatus::STATUS_FIX, kGps, kPoints},
  };
  for (const StatusCase & c : cases) {
    checkStatus(makeContext(), c);
  }
}

TEST(GpsdParser, LegacyFixSemanticsReportsEveryFixAsAPlainGpsFix)
{
  using gps_msgs::msg::GPSStatus;
  using sensor_msgs::msg::NavSatStatus;
  using gpsd_client::gps_h::kStatusDr;
  using gpsd_client::gps_h::kStatusSim;
  using gpsd_client::gps_h::kStatusTime;
  auto context = makeContext();
  context.legacy_fix_semantics = true;
  const std::vector<StatusCase> cases = {
    {"DR", kStatusDr, GPSStatus::STATUS_FIX, NavSatStatus::STATUS_FIX,
      GPSStatus::SOURCE_GPS, GPSStatus::SOURCE_POINTS},
    {"time only", kStatusTime, GPSStatus::STATUS_FIX, NavSatStatus::STATUS_FIX,
      GPSStatus::SOURCE_GPS, GPSStatus::SOURCE_POINTS},
    {"simulated", kStatusSim, GPSStatus::STATUS_FIX, NavSatStatus::STATUS_FIX,
      GPSStatus::SOURCE_GPS, GPSStatus::SOURCE_POINTS},
  };
  for (const StatusCase & c : cases) {
    checkStatus(context, c);
  }
}

TEST(GpsdParser, OverrideAugmentationSourceReportsSbasWithoutSbasSatellites)
{
  auto context = makeContext();
  context.override_augmentation_source = true;
  auto parser = makeParser(context);

  gps_data_t data = makeThreeDFix();
  setFixStatus(data, kStatusDgps);

  // No SBAS satellite in the skyview, but the override forces SBAS anyway,
  // consistently across both messages.
  auto navsat_fix = parser->parseNavSatFix(data, rclcpp::Time(42, 0));
  ASSERT_TRUE(navsat_fix.has_value());
  EXPECT_EQ(navsat_fix->status.status, sensor_msgs::msg::NavSatStatus::STATUS_SBAS_FIX);

  gps_msgs::msg::GPSFix fix = parser->parseGpsFix(data, rclcpp::Time(42, 0));
  EXPECT_EQ(fix.status.status, gps_msgs::msg::GPSStatus::STATUS_SBAS_FIX);

  // The override only affects DGPS reports.
  setFixStatus(data, kStatusGps);
  navsat_fix = parser->parseNavSatFix(data, rclcpp::Time(42, 0));
  ASSERT_TRUE(navsat_fix.has_value());
  EXPECT_EQ(navsat_fix->status.status, sensor_msgs::msg::NavSatStatus::STATUS_FIX);

  fix = parser->parseGpsFix(data, rclcpp::Time(42, 0));
  EXPECT_EQ(fix.status.status, gps_msgs::msg::GPSStatus::STATUS_FIX);
}

TEST(GpsdParser, NavSatFixStampUsesGpsTimeWhenEnabled)
{
  gps_data_t data = makeThreeDFix();

  auto context = makeContext();
  context.use_gps_time = true;
  auto fix = makeParser(context)->parseNavSatFix(data, rclcpp::Time(42, 0));
  ASSERT_TRUE(fix.has_value());
  EXPECT_EQ(fix->header.stamp.sec, 1700000000);
  EXPECT_EQ(fix->header.stamp.nanosec, 500000000u);

  fix = makeParser()->parseNavSatFix(data, rclcpp::Time(42, 7));
  ASSERT_TRUE(fix.has_value());
  EXPECT_EQ(fix->header.stamp.sec, 42);
  EXPECT_EQ(fix->header.stamp.nanosec, 7u);
}

TEST(GpsdParser, NavSatFixStampFallsBackWithoutGpsTime)
{
  // A receiver without a fix often has no time either, and then GPSd leaves
  // the fix time unset. use_gps_time cannot stamp with it.
  gps_data_t data = makeThreeDFix();
  data.fix.mode = MODE_NO_FIX;
  data.fix.time.tv_sec = 0;
  data.fix.time.tv_nsec = 0;

  auto context = makeContext();
  context.use_gps_time = true;
  auto fix = makeParser(context)->parseNavSatFix(data, rclcpp::Time(42, 7));
  ASSERT_TRUE(fix.has_value());
  EXPECT_EQ(fix->header.stamp.sec, 42);
  EXPECT_EQ(fix->header.stamp.nanosec, 7u);
}

TEST(GpsdParser, ClampsInvalidSatelliteCounts)
{
  auto parser = makeParser();

  // Negative counts must neither throw from reserve() nor wrap uint16_t.
  // satellites_used is int everywhere. satellites_visible is int through API
  // 16 and unsigned from API 17, where it cannot be negative: a wrapped -1 is
  // just a large count, which the overflow case below covers.
  gps_data_t negative = makeThreeDFix();
  if constexpr (std::is_signed_v<decltype(negative.satellites_visible)>) {
    negative.satellites_visible = -1;
  } else {
    negative.satellites_visible = 0;
  }
  negative.satellites_used = -1;
  gps_msgs::msg::GPSFix fix_neg = parser->parseGpsFix(negative, rclcpp::Time(42, 0));
  EXPECT_EQ(fix_neg.status.satellites_visible, 0);
  EXPECT_EQ(fix_neg.status.satellites_used, 0);
  EXPECT_TRUE(fix_neg.status.satellite_visible_prn.empty());
  EXPECT_TRUE(fix_neg.status.satellite_used_prn.empty());
  EXPECT_TRUE(parser->parseNavSatFix(negative, rclcpp::Time(42, 0)).has_value());

  // Counts beyond MAXCHANNELS must be clamped rather than reading past skyview[].
  gps_data_t overflow = makeThreeDFix();
  overflow.satellites_visible = MAXCHANNELS + 500;
  overflow.satellites_used = MAXCHANNELS + 500;
  gps_msgs::msg::GPSFix fix_over = parser->parseGpsFix(overflow, rclcpp::Time(42, 0));
  EXPECT_EQ(fix_over.status.satellites_visible, MAXCHANNELS);
  EXPECT_EQ(fix_over.status.satellites_used, MAXCHANNELS);
  EXPECT_EQ(fix_over.status.satellite_visible_prn.size(), static_cast<std::size_t>(MAXCHANNELS));
  EXPECT_TRUE(parser->parseNavSatFix(overflow, rclcpp::Time(42, 0)).has_value());
}

TEST(GpsdParser, HandlesNonFiniteSkyviewAnglesAndSnr)
{
  // GPSd uses NaN for unknown satellite elevation and azimuth.
  auto parser = makeParser();
  gps_data_t data = makeThreeDFix();
  data.skyview[0].elevation = std::nan("");
  data.skyview[0].azimuth = std::nan("");
  data.skyview[0].ss = std::nan("");

  gps_msgs::msg::GPSFix fix = parser->parseGpsFix(data, rclcpp::Time(42, 0));
  ASSERT_EQ(fix.status.satellite_visible_z.size(), 3u);
  EXPECT_EQ(fix.status.satellite_visible_z[0], 0);
  EXPECT_EQ(fix.status.satellite_visible_azimuth[0], 0);
  EXPECT_EQ(fix.status.satellite_visible_snr[0], 0);
}

TEST(GpsdParser, GpsFixMergesASatellitesSignals)
{
  auto parser = makeParser();
  const gps_msgs::msg::GPSFix fix = parser->parseGpsFix(makeDualBandFix(), rclcpp::Time(42, 0));
  const auto & status = fix.status;

  // One entry per satellite, in the order GPSd first lists them, each with
  // its strongest signal's SNR.
  EXPECT_EQ(5u, status.satellites_visible);
  EXPECT_EQ((std::vector<int32_t>{4, 9, 26, 27, 12}), status.satellite_visible_prn);
  EXPECT_EQ((std::vector<int32_t>{22, 25, 26, 27, 33}), status.satellite_visible_snr);
  EXPECT_EQ((std::vector<int32_t>{4, 9, 26, 27, 12}), status.satellite_visible_z);
  EXPECT_EQ((std::vector<int32_t>{40, 90, 260, 270, 120}), status.satellite_visible_azimuth);

  // Used if any signal is, and counted once.
  EXPECT_EQ(4u, status.satellites_used);
  EXPECT_EQ((std::vector<int32_t>{9, 26, 27, 12}), status.satellite_used_prn);
}

TEST(GpsdParser, GpsFixPrefersAnySnrToAnUnknownOne)
{
  auto parser = makeParser();
  gps_data_t data = makeDualBandFix();
  data.skyview[1].ss = std::nan("");  // PRN 9's L1, its stronger signal

  const gps_msgs::msg::GPSFix fix = parser->parseGpsFix(data, rclcpp::Time(42, 0));
  ASSERT_EQ(5u, fix.status.satellite_visible_snr.size());
  EXPECT_EQ(20, fix.status.satellite_visible_snr[1]);
}

TEST(GpsdParser, GpsFixNeverMergesEntriesWithoutAPrn)
{
  // Nothing says two entries without a PRN are the same satellite.
  auto parser = makeParser();
  gps_data_t data = makeThreeDFix();
  data.skyview[0].PRN = 0;
  data.skyview[1].PRN = 0;

  const gps_msgs::msg::GPSFix fix = parser->parseGpsFix(data, rclcpp::Time(42, 0));
  EXPECT_EQ(3u, fix.status.satellites_visible);
  EXPECT_EQ((std::vector<int32_t>{0, 0, 12}), fix.status.satellite_visible_prn);
  EXPECT_EQ(2u, fix.status.satellites_used);
}

TEST(GpsdParser, GnssFixKeepsEverySignal)
{
  using gps_msgs::msg::GNSSSignal;
  auto parser = makeParser();
  gps_data_t data = makeDualBandFix();
  data.skyview[4].used = true;  // PRN 4's L2: used, though its L1 is not
  data.satellites_used = 8;     // libgps counts used signals
  const gps_msgs::msg::GNSSFix fix = parser->parseGnssFix(data, rclcpp::Time(42, 7));
  const gps_msgs::msg::GNSSStatus & status = fix.status;

  // The status carries the fix's header, so it can be published on its own.
  EXPECT_EQ(42, fix.header.stamp.sec);
  EXPECT_EQ(7u, fix.header.stamp.nanosec);
  EXPECT_EQ("gps", fix.header.frame_id);
  EXPECT_EQ(fix.header, status.header);

  // Each signal as GPSd lists it, saying which signal it is, in radians...
  const std::vector<int> prns = {4, 9, 26, 27, 4, 9, 26, 27, 12};
  const std::vector<int> sigids = {0, 0, 0, 0, 3, 3, 3, 3, 0};
  const std::vector<double> cn0s = {19, 25, 26, 27, 22, 20, 20, 15, 33};
  const std::vector<bool> used = {false, true, true, true, true, true, true, true, true};
  ASSERT_EQ(prns.size(), status.satellite_signals.size());
  for (size_t i = 0; i < prns.size(); ++i) {
    SCOPED_TRACE(i);
    const GNSSSignal & signal = status.satellite_signals[i];
    EXPECT_EQ(prns[i], signal.prn);
    EXPECT_EQ(GNSSSignal::GNSS_ID_GPS, signal.gnss_id);
    EXPECT_EQ(sigids[i], signal.signal_id);
    EXPECT_DOUBLE_EQ(prns[i] * M_PI / 180.0, signal.elevation);
    EXPECT_DOUBLE_EQ(10.0 * prns[i] * M_PI / 180.0, signal.azimuth);
    EXPECT_DOUBLE_EQ(cn0s[i], signal.cn0);
    EXPECT_EQ(used[i], signal.used);
  }

  // ...while the counts are of satellites, as in GPSStatus.
  EXPECT_EQ(5u, status.satellites_visible);
  EXPECT_EQ(5u, status.satellites_used);
}

TEST(GpsdParser, GnssFixMarksAnUnidentifiedSignalUnknown)
{
  using gps_msgs::msg::GNSSSignal;
  auto parser = makeParser();
  gps_data_t data = makeDualBandFix();
  // gps.h: "ignore gnssid and sigid if svid is zero".
  data.skyview[0].svid = 0;
  data.skyview[0].gnssid = GNSSID_GAL;
  data.skyview[0].sigid = 3;
  // And a constellation gps.h has no name for.
  data.skyview[1].gnssid = static_cast<decltype(data.skyview[1].gnssid)>(GNSSID_CNT);
  // GPSd's NaN for an unknown position and SNR stays NaN.
  data.skyview[2].elevation = std::nan("");
  data.skyview[2].azimuth = std::nan("");
  data.skyview[2].ss = std::nan("");

  const auto signals = parser->parseGnssFix(data, rclcpp::Time(42, 0)).status.satellite_signals;
  ASSERT_EQ(9u, signals.size());
  EXPECT_EQ(GNSSSignal::GNSS_ID_UNKNOWN, signals[0].gnss_id);
  EXPECT_EQ(GNSSSignal::SIGNAL_ID_UNKNOWN, signals[0].signal_id);
  EXPECT_EQ(GNSSSignal::GNSS_ID_UNKNOWN, signals[1].gnss_id);
  EXPECT_EQ(GNSSSignal::SIGNAL_ID_UNKNOWN, signals[1].signal_id);
  EXPECT_EQ(GNSSSignal::GNSS_ID_GPS, signals[2].gnss_id);
  EXPECT_TRUE(std::isnan(signals[2].elevation));
  EXPECT_TRUE(std::isnan(signals[2].azimuth));
  EXPECT_TRUE(std::isnan(signals[2].cn0));
}

TEST(GpsdParser, GnssFixReportsTheSameStatusAsGpsFix)
{
  auto expect_same = [](const gps_msgs::msg::GPSFix & fix, const gps_msgs::msg::GNSSStatus & gnss) {
      EXPECT_EQ(fix.status.status, gnss.status);
      EXPECT_EQ(fix.status.motion_source, gnss.motion_source);
      EXPECT_EQ(fix.status.orientation_source, gnss.orientation_source);
      EXPECT_EQ(fix.status.position_source, gnss.position_source);
      EXPECT_EQ(fix.status.satellites_used, gnss.satellites_used);
      EXPECT_EQ(fix.status.satellites_visible, gnss.satellites_visible);
    };
  const rclcpp::Time stamp(42, 0);

  {
    SCOPED_TRACE("3D fix");
    auto parser = makeParser();
    const gps_data_t data = makeDualBandFix();
    const auto fix = parser->parseGpsFix(data, stamp);
    EXPECT_EQ(gps_msgs::msg::GPSStatus::STATUS_FIX, fix.status.status);
    expect_same(fix, parser->parseGnssFix(data, stamp).status);
  }
  {
    SCOPED_TRACE("DGPS with an SBAS satellite used");
    auto parser = makeParser();
    gps_data_t data = makeDualBandFix();
    setFixStatus(data, kStatusDgps);
    data.skyview[8].gnssid = GNSSID_SBAS;
    const auto fix = parser->parseGpsFix(data, stamp);
    EXPECT_EQ(gps_msgs::msg::GPSStatus::STATUS_SBAS_FIX, fix.status.status);
    expect_same(fix, parser->parseGnssFix(data, stamp).status);
  }
  {
    SCOPED_TRACE("no fix");
    auto parser = makeParser();
    gps_data_t data = makeDualBandFix();
    data.fix.mode = MODE_NO_FIX;
    const auto fix = parser->parseGpsFix(data, stamp);
    EXPECT_EQ(gps_msgs::msg::GPSStatus::STATUS_NO_FIX, fix.status.status);
    expect_same(fix, parser->parseGnssFix(data, stamp).status);
  }
  {
    SCOPED_TRACE("check_fix_by_variance with no uncertainties");
    auto context = makeContext();
    context.check_fix_by_variance = true;
    auto parser = makeParser(context);
    gps_data_t data = makeDualBandFix();
    data.fix.epx = std::nan("");
    const auto fix = parser->parseGpsFix(data, stamp);
    EXPECT_EQ(gps_msgs::msg::GPSStatus::STATUS_NO_FIX, fix.status.status);
    expect_same(fix, parser->parseGnssFix(data, stamp).status);
  }
}

TEST(GpsdParser, GnssFixMeasuresInRep103Units)
{
  auto parser = makeParser();
  const gps_data_t data = makeDualBandFix();
  const gps_msgs::msg::GPSFix gps = parser->parseGpsFix(data, rclcpp::Time(42, 0));
  const gps_msgs::msg::GNSSFix gnss = parser->parseGnssFix(data, rclcpp::Time(42, 0));

  // Latitude and longitude stay in degrees, as in NavSatFix.
  EXPECT_DOUBLE_EQ(29.44, gnss.latitude);
  EXPECT_DOUBLE_EQ(-98.61, gnss.longitude);
  EXPECT_DOUBLE_EQ(250.0, gnss.altitude);
  // GPSd's track of 90 degrees.
  EXPECT_DOUBLE_EQ(M_PI / 2.0, gnss.course_over_ground);
  EXPECT_DOUBLE_EQ(2.5, gnss.speed_over_ground);
  EXPECT_DOUBLE_EQ(0.25, gnss.vertical_speed);
  EXPECT_DOUBLE_EQ(1700000000.5, gnss.time);
  EXPECT_DOUBLE_EQ(1.5, gnss.gdop);
  EXPECT_DOUBLE_EQ(1.1, gnss.pdop);
  EXPECT_DOUBLE_EQ(1.2, gnss.hdop);
  EXPECT_DOUBLE_EQ(1.3, gnss.vdop);
  EXPECT_DOUBLE_EQ(1.4, gnss.tdop);

  EXPECT_DOUBLE_EQ(5.5, gnss.err_spherical);
  EXPECT_DOUBLE_EQ(4.5, gnss.err_horizontal);
  EXPECT_DOUBLE_EQ(3.5, gnss.err_vertical);
  EXPECT_DOUBLE_EQ(0.5 * M_PI / 180.0, gnss.err_course_over_ground);
  EXPECT_DOUBLE_EQ(0.75, gnss.err_speed_over_ground);
  EXPECT_DOUBLE_EQ(1.25, gnss.err_vertical_speed);
  EXPECT_DOUBLE_EQ(0.005, gnss.err_time);

  // The same covariance as GPSFix.
  EXPECT_EQ(gps.position_covariance, gnss.position_covariance);
  EXPECT_EQ(gps_msgs::msg::GNSSFix::COVARIANCE_TYPE_DIAGONAL_KNOWN, gnss.position_covariance_type);

  // GPSd's attitude is not read, so orientation is unknown, not zero.
  for (double value : {gnss.roll, gnss.pitch, gnss.yaw, gnss.err_roll, gnss.err_pitch,
      gnss.err_yaw})
  {
    EXPECT_TRUE(std::isnan(value));
  }
}

TEST(GpsdParser, GnssFixWithoutAFixMeasuresNothing)
{
  auto parser = makeParser();
  gps_data_t data = makeDualBandFix();
  data.fix.mode = MODE_NO_FIX;
  const gps_msgs::msg::GNSSFix gnss = parser->parseGnssFix(data, rclcpp::Time(42, 0));

  for (double value : {gnss.latitude, gnss.longitude, gnss.altitude, gnss.course_over_ground,
      gnss.speed_over_ground, gnss.vertical_speed, gnss.time, gnss.gdop, gnss.pdop, gnss.hdop,
      gnss.vdop, gnss.tdop, gnss.err_spherical, gnss.err_horizontal, gnss.err_vertical,
      gnss.err_course_over_ground, gnss.err_speed_over_ground, gnss.err_vertical_speed,
      gnss.err_time})
  {
    EXPECT_TRUE(std::isnan(value));
  }
  EXPECT_EQ(gps_msgs::msg::GNSSFix::COVARIANCE_TYPE_UNKNOWN, gnss.position_covariance_type);
  // The signals are still there.
  EXPECT_EQ(9u, gnss.status.satellite_signals.size());
}

TEST(GpsdParser, GnssFixIgnoresLegacyFixSemantics)
{
  // legacy_fix_semantics keeps GPSFix as older releases published it. GNSSFix
  // has no older releases.
  auto context = makeContext();
  context.legacy_fix_semantics = true;
  auto parser = makeParser(context);
  gps_data_t data = makeDualBandFix();
  setFixStatus(data, gpsd_client::gps_h::kStatusDr);

  const auto gps = parser->parseGpsFix(data, rclcpp::Time(42, 0));
  EXPECT_EQ(gps_msgs::msg::GPSStatus::STATUS_FIX, gps.status.status);
  EXPECT_DOUBLE_EQ(4.5, gps.err);

  const auto gnss = parser->parseGnssFix(data, rclcpp::Time(42, 0));
  EXPECT_EQ(gps_msgs::msg::GNSSStatus::STATUS_DR_FIX, gnss.status.status);
  EXPECT_EQ(gps_msgs::msg::GNSSStatus::SOURCE_NONE, gnss.status.position_source);
  EXPECT_DOUBLE_EQ(5.5, gnss.err_spherical);
  EXPECT_DOUBLE_EQ(4.5, gnss.err_horizontal);
}

TEST(GpsdParser, GnssFixClampsInvalidSatelliteCounts)
{
  auto parser = makeParser();
  gps_data_t overflow = makeThreeDFix();
  overflow.satellites_visible = MAXCHANNELS + 500;
  overflow.satellites_used = MAXCHANNELS + 500;
  const auto status = parser->parseGnssFix(overflow, rclcpp::Time(42, 0)).status;
  EXPECT_EQ(MAXCHANNELS, status.satellites_visible);
  EXPECT_EQ(MAXCHANNELS, status.satellites_used);
  EXPECT_EQ(static_cast<std::size_t>(MAXCHANNELS), status.satellite_signals.size());
}

TEST(GpsdParser, NavSatFixStampFallsBackOnOutOfRangeGpsTime)
{
  auto context = makeContext();
  context.use_gps_time = true;
  auto parser = makeParser(context);
  const rclcpp::Time fallback(42, 7);

  // Post-2038 (exceeds int32_t sec in builtin_interfaces/Time): must neither
  // throw from rclcpp::Time nor wrap to a negative year-1902 stamp.
  gps_data_t post_2038 = makeThreeDFix();
  post_2038.fix.time.tv_sec = static_cast<time_t>(2177452800LL);
  post_2038.fix.time.tv_nsec = 0;
  auto fix = parser->parseNavSatFix(post_2038, fallback);
  ASSERT_TRUE(fix.has_value());
  EXPECT_EQ(fix->header.stamp.sec, 42);
  EXPECT_EQ(fix->header.stamp.nanosec, 7u);

  // Negative tv_sec with positive tv_nsec must fall back rather than throw.
  gps_data_t neg_sec = makeThreeDFix();
  neg_sec.fix.time.tv_sec = -5;
  neg_sec.fix.time.tv_nsec = 100;
  fix = parser->parseNavSatFix(neg_sec, fallback);
  ASSERT_TRUE(fix.has_value());
  EXPECT_EQ(fix->header.stamp.sec, 42);
  EXPECT_EQ(fix->header.stamp.nanosec, 7u);

  // Out-of-range tv_nsec must fall back rather than wrap.
  gps_data_t bad_nsec = makeThreeDFix();
  bad_nsec.fix.time.tv_nsec = -1;
  fix = parser->parseNavSatFix(bad_nsec, fallback);
  ASSERT_TRUE(fix.has_value());
  EXPECT_EQ(fix->header.stamp.sec, 42);
  EXPECT_EQ(fix->header.stamp.nanosec, 7u);

  bad_nsec.fix.time.tv_nsec = 1000000000L;
  fix = parser->parseNavSatFix(bad_nsec, fallback);
  ASSERT_TRUE(fix.has_value());
  EXPECT_EQ(fix->header.stamp.sec, 42);
  EXPECT_EQ(fix->header.stamp.nanosec, 7u);

  // Exact INT32_MAX remains valid.
  gps_data_t max_valid = makeThreeDFix();
  max_valid.fix.time.tv_sec = std::numeric_limits<int32_t>::max();
  max_valid.fix.time.tv_nsec = 999999999L;
  fix = parser->parseNavSatFix(max_valid, fallback);
  ASSERT_TRUE(fix.has_value());
  EXPECT_EQ(fix->header.stamp.sec, std::numeric_limits<int32_t>::max());
  EXPECT_EQ(fix->header.stamp.nanosec, 999999999u);
}

int main(int argc, char ** argv)
{
  testing::InitGoogleTest(&argc, argv);
  return RUN_ALL_TESTS();
}
