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
#include <initializer_list>
#include <limits>
#include <optional>
#include <string>
#include <utility>
#include <vector>

#include <gps_msgs/msg/gnss_fix.hpp>
#include <gps_msgs/msg/gnss_signal.hpp>
#include <gps_msgs/msg/gnss_status.hpp>
#include <gps_msgs/msg/gps_fix.hpp>
#include <gps_msgs/msg/gps_status.hpp>
#include <rqt_gnss_skyview/skyview_data.hpp>

using rqt_gnss_skyview::ColorMode;
using rqt_gnss_skyview::SatelliteInfo;
using rqt_gnss_skyview::SkyviewSnapshot;
using rqt_gnss_skyview::TrailHistory;
using rqt_gnss_skyview::constellation_rgb;
using rqt_gnss_skyview::format_gps_time;
using rqt_gnss_skyview::gnss_name;
using rqt_gnss_skyview::infer_constellation;
using rqt_gnss_skyview::is_supported_msg_type;
using rqt_gnss_skyview::kSnrColorFair;
using rqt_gnss_skyview::kSnrColorGood;
using rqt_gnss_skyview::kSnrColorNone;
using rqt_gnss_skyview::kSnrColorStrong;
using rqt_gnss_skyview::kSnrColorWeak;
using rqt_gnss_skyview::merge_signals;
using rqt_gnss_skyview::polar_to_xy;
using rqt_gnss_skyview::satellite_rgb;
using rqt_gnss_skyview::signal_name;
using rqt_gnss_skyview::snapshot_from_gnss_fix;
using rqt_gnss_skyview::snapshot_from_gnss_status;
using rqt_gnss_skyview::snapshot_from_gps_fix;
using rqt_gnss_skyview::snapshot_from_gps_status;
using rqt_gnss_skyview::snr_to_rgb;

TEST(SkyviewDataTest, ConstellationRanges)
{
  EXPECT_EQ(infer_constellation(1), "GPS");
  EXPECT_EQ(infer_constellation(32), "GPS");
  EXPECT_EQ(infer_constellation(40), "SBAS");
  EXPECT_EQ(infer_constellation(133), "SBAS");
  EXPECT_EQ(infer_constellation(65), "GLONASS");
  EXPECT_EQ(infer_constellation(96), "GLONASS");
  EXPECT_EQ(infer_constellation(195), "QZSS");
  EXPECT_EQ(infer_constellation(214), "BeiDou");
  EXPECT_EQ(infer_constellation(412), "BeiDou");
  EXPECT_EQ(infer_constellation(308), "Galileo");
  EXPECT_EQ(infer_constellation(0), "Unknown");
  EXPECT_EQ(infer_constellation(999), "Unknown");
}

TEST(SkyviewDataTest, SnrColorBands)
{
  EXPECT_EQ(snr_to_rgb(std::nullopt), kSnrColorNone);
  EXPECT_EQ(snr_to_rgb(0), kSnrColorNone);
  EXPECT_EQ(snr_to_rgb(15), kSnrColorWeak);
  EXPECT_EQ(snr_to_rgb(25), kSnrColorFair);
  EXPECT_EQ(snr_to_rgb(35), kSnrColorGood);
  EXPECT_EQ(snr_to_rgb(45), kSnrColorStrong);
}

TEST(SkyviewDataTest, SatelliteRgbModes)
{
  SatelliteInfo sat;
  sat.prn = 12;
  sat.elevation = 45;
  sat.azimuth = 90;
  sat.snr = 42;
  sat.used = true;
  sat.constellation = "GPS";

  EXPECT_EQ(satellite_rgb(sat, ColorMode::Snr), kSnrColorStrong);
  EXPECT_EQ(satellite_rgb(sat, ColorMode::Constellation), constellation_rgb("GPS"));
}

TEST(SkyviewDataTest, PolarProjectionZenithAndCardinals)
{
  constexpr double cx = 100.0;
  constexpr double cy = 100.0;
  constexpr double r = 90.0;

  // Zenith -> center
  {
    const auto [x, y] = polar_to_xy(90.0, 0.0, cx, cy, r);
    EXPECT_NEAR(x, cx, 1e-6);
    EXPECT_NEAR(y, cy, 1e-6);
  }
  // Horizon North (az=0) -> top
  {
    const auto [x, y] = polar_to_xy(0.0, 0.0, cx, cy, r);
    EXPECT_NEAR(x, cx, 1e-6);
    EXPECT_NEAR(y, cy - r, 1e-6);
  }
  // Horizon East (az=90) -> right
  {
    const auto [x, y] = polar_to_xy(0.0, 90.0, cx, cy, r);
    EXPECT_NEAR(x, cx + r, 1e-6);
    EXPECT_NEAR(y, cy, 1e-6);
  }
  // Horizon South (az=180) -> bottom
  {
    const auto [x, y] = polar_to_xy(0.0, 180.0, cx, cy, r);
    EXPECT_NEAR(x, cx, 1e-6);
    EXPECT_NEAR(y, cy + r, 1e-6);
  }
  // Horizon West (az=270) -> left
  {
    const auto [x, y] = polar_to_xy(0.0, 270.0, cx, cy, r);
    EXPECT_NEAR(x, cx - r, 1e-6);
    EXPECT_NEAR(y, cy, 1e-6);
  }
  // 45 deg elevation -> half radius
  {
    const auto [x, y] = polar_to_xy(45.0, 90.0, cx, cy, r);
    EXPECT_NEAR(x, cx + r / 2.0, 1e-6);
    EXPECT_NEAR(y, cy, 1e-6);
  }
}

TEST(SkyviewDataTest, ParseGpsFix)
{
  gps_msgs::msg::GPSFix msg;
  msg.header.stamp.sec = 100;
  msg.header.stamp.nanosec = 500000000;
  msg.header.frame_id = "gps";
  msg.latitude = 29.4241;
  msg.longitude = -98.4936;
  msg.altitude = 198.5;
  msg.hdop = 0.9;
  msg.vdop = 1.4;
  msg.pdop = 1.7;

  msg.status.status = gps_msgs::msg::GPSStatus::STATUS_RTK_FIX;
  msg.status.satellites_used = 2;
  msg.status.satellite_used_prn = {7, 72};
  msg.status.satellites_visible = 3;
  msg.status.satellite_visible_prn = {7, 72, 305};
  msg.status.satellite_visible_z = {65, 30, 12};
  msg.status.satellite_visible_azimuth = {10, 145, 360};
  msg.status.satellite_visible_snr = {44, 33, 18};

  const SkyviewSnapshot snap = snapshot_from_gps_fix(msg, 12.0);
  EXPECT_EQ(snap.source_type, "GPSFix");
  EXPECT_NEAR(snap.stamp_sec, 100.5, 1e-9);
  EXPECT_EQ(snap.frame_id, "gps");
  EXPECT_EQ(snap.fix_status_label, "3D RTK Fixed");
  EXPECT_EQ(snap.fix_dimension, 3);
  EXPECT_EQ(snap.fix_status_level, "rtk");
  EXPECT_EQ(snap.satellites_used, 2);
  EXPECT_EQ(snap.satellites_visible, 3);
  ASSERT_TRUE(snap.latitude.has_value());
  ASSERT_TRUE(snap.longitude.has_value());
  ASSERT_TRUE(snap.altitude.has_value());
  ASSERT_TRUE(snap.hdop.has_value());
  ASSERT_TRUE(snap.vdop.has_value());
  ASSERT_TRUE(snap.pdop.has_value());
  EXPECT_NEAR(*snap.latitude, 29.4241, 1e-9);
  EXPECT_NEAR(*snap.longitude, -98.4936, 1e-9);
  EXPECT_NEAR(*snap.altitude, 198.5, 1e-9);
  EXPECT_NEAR(*snap.hdop, 0.9, 1e-9);
  EXPECT_NEAR(*snap.vdop, 1.4, 1e-9);
  EXPECT_NEAR(*snap.pdop, 1.7, 1e-9);

  ASSERT_EQ(snap.satellites.size(), 3u);
  EXPECT_TRUE(snap.satellites[0].used);
  EXPECT_EQ(snap.satellites[0].constellation, "GPS");
  EXPECT_TRUE(snap.satellites[1].used);
  EXPECT_EQ(snap.satellites[1].constellation, "GLONASS");
  EXPECT_FALSE(snap.satellites[2].used);
  EXPECT_EQ(snap.satellites[2].constellation, "Galileo");
  // 360 deg azimuth normalizes to 0.
  ASSERT_TRUE(snap.satellites[2].azimuth.has_value());
  EXPECT_EQ(*snap.satellites[2].azimuth, 0);
}

TEST(SkyviewDataTest, HandlesMismatchedArraysAndInvalidValues)
{
  const double nan_val = std::numeric_limits<double>::quiet_NaN();
  gps_msgs::msg::GPSFix msg;
  msg.latitude = nan_val;
  msg.longitude = nan_val;
  msg.altitude = nan_val;
  msg.hdop = -1.0;
  msg.vdop = 0.0;
  msg.pdop = nan_val;

  msg.status.status = gps_msgs::msg::GPSStatus::STATUS_NO_FIX;
  msg.status.satellite_visible_prn = {5, 11, 22};
  msg.status.satellite_visible_z = {45, -10};
  msg.status.satellite_visible_azimuth = {90, 400};
  msg.status.satellite_visible_snr = {-5};

  const SkyviewSnapshot snap = snapshot_from_gps_fix(msg, 1.0);
  EXPECT_FALSE(snap.latitude.has_value());
  EXPECT_FALSE(snap.longitude.has_value());
  EXPECT_FALSE(snap.altitude.has_value());
  EXPECT_FALSE(snap.hdop.has_value());
  EXPECT_FALSE(snap.vdop.has_value());
  EXPECT_FALSE(snap.pdop.has_value());
  EXPECT_EQ(snap.satellites_visible, 3);

  ASSERT_EQ(snap.satellites.size(), 3u);
  EXPECT_TRUE(snap.satellites[0].has_position());
  EXPECT_FALSE(snap.satellites[0].snr.has_value());

  EXPECT_FALSE(snap.satellites[1].has_position());
  EXPECT_FALSE(snap.satellites[1].elevation.has_value());
  EXPECT_FALSE(snap.satellites[1].azimuth.has_value());

  EXPECT_FALSE(snap.satellites[2].has_position());
}

TEST(SkyviewDataTest, EmptySkyviewWithNonzeroUsedCount)
{
  gps_msgs::msg::GPSStatus status;
  status.status = gps_msgs::msg::GPSStatus::STATUS_FIX;
  status.satellites_used = 12;
  status.satellites_visible = 0;

  const SkyviewSnapshot snap = snapshot_from_gps_status(status, 2.0);
  EXPECT_EQ(snap.source_type, "GPSStatus");
  EXPECT_EQ(snap.satellites_used, 12);
  EXPECT_EQ(snap.satellites_visible, 0);
  EXPECT_TRUE(snap.satellites.empty());
  EXPECT_FALSE(snap.latitude.has_value());
}

TEST(SkyviewDataTest, TrailHistoryRecordsDeduplicatesAndBounds)
{
  TrailHistory history(3);

  for (int32_t el : {10, 10, 20, 30, 40}) {
    gps_msgs::msg::GPSStatus status;
    status.satellite_visible_prn = {1, 2, 0};
    status.satellite_visible_z = {el, -5, el};
    status.satellite_visible_azimuth = {100, 100, 100};
    status.satellite_visible_snr = {35, 0, 30};
    history.record(snapshot_from_gps_status(status, 1.0));
  }

  const auto trails = history.trails();
  ASSERT_EQ(trails.count(1), 1u);
  const std::vector<TrailHistory::TrailPoint> expected = {{20, 100}, {30, 100}, {40, 100}};
  EXPECT_EQ(trails.at(1), expected);
  EXPECT_EQ(trails.count(2), 0u);
  EXPECT_EQ(trails.count(0), 0u);

  history.clear();
  EXPECT_TRUE(history.trails().empty());
}

TEST(SkyviewDataTest, FixDimensionFromAltitude)
{
  gps_msgs::msg::GPSFix msg;
  msg.latitude = 29.4241;
  msg.longitude = -98.4936;
  msg.altitude = 198.5;
  msg.status.status = gps_msgs::msg::GPSStatus::STATUS_FIX;

  // A GNSS fix with an altitude is 3D.
  SkyviewSnapshot snap = snapshot_from_gps_fix(msg, 1.0);
  EXPECT_EQ(snap.fix_dimension, 3);
  EXPECT_EQ(snap.fix_status_label, "3D Fix");
  EXPECT_EQ(snap.fix_status_level, "good");

  // Without one (gpsd_client publishes NaN for a 2D fix) it is 2D, and the
  // badge warns.
  msg.altitude = std::numeric_limits<double>::quiet_NaN();
  snap = snapshot_from_gps_fix(msg, 1.0);
  EXPECT_EQ(snap.fix_dimension, 2);
  EXPECT_EQ(snap.fix_status_label, "2D Fix");
  EXPECT_EQ(snap.fix_status_level, "warn");

  msg.status.status = gps_msgs::msg::GPSStatus::STATUS_RTK_FLOAT;
  msg.altitude = 198.5;
  EXPECT_EQ(snapshot_from_gps_fix(msg, 1.0).fix_status_label, "3D RTK Float");

  // Positions that are not a GNSS fix keep their own labels.
  msg.status.status = gps_msgs::msg::GPSStatus::STATUS_DR_FIX;
  snap = snapshot_from_gps_fix(msg, 1.0);
  EXPECT_FALSE(snap.fix_dimension.has_value());
  EXPECT_EQ(snap.fix_status_label, "Dead Reckoning");

  msg.status.status = gps_msgs::msg::GPSStatus::STATUS_NO_FIX;
  snap = snapshot_from_gps_fix(msg, 1.0);
  EXPECT_FALSE(snap.fix_dimension.has_value());
  EXPECT_EQ(snap.fix_status_label, "No Fix");

  // GPSStatus carries no position, so there is no dimension to show.
  gps_msgs::msg::GPSStatus status;
  status.status = gps_msgs::msg::GPSStatus::STATUS_DGPS_FIX;
  snap = snapshot_from_gps_status(status, 1.0);
  EXPECT_FALSE(snap.fix_dimension.has_value());
  EXPECT_EQ(snap.fix_status_label, "DGPS Fix");
}

TEST(SkyviewDataTest, GpsTimeExtractionAndFormatting)
{
  EXPECT_EQ(format_gps_time(1796354853.0), "2026-12-04 03:27:33 UTC");
  EXPECT_EQ(format_gps_time(1796354853.75), "2026-12-04 03:27:33 UTC");
  EXPECT_TRUE(format_gps_time(0.0).empty());
  EXPECT_TRUE(format_gps_time(-10.0).empty());
  EXPECT_TRUE(format_gps_time(std::numeric_limits<double>::quiet_NaN()).empty());
  EXPECT_TRUE(format_gps_time(std::numeric_limits<double>::infinity()).empty());
  EXPECT_TRUE(format_gps_time(1e15).empty());

  gps_msgs::msg::GPSFix msg;
  msg.time = 1796354853.25;
  SkyviewSnapshot snap = snapshot_from_gps_fix(msg, 1.0);
  ASSERT_TRUE(snap.gps_time.has_value());
  EXPECT_DOUBLE_EQ(*snap.gps_time, 1796354853.25);

  msg.time = 0.0;
  EXPECT_FALSE(snapshot_from_gps_fix(msg, 1.0).gps_time.has_value());

  msg.time = std::numeric_limits<double>::quiet_NaN();
  EXPECT_FALSE(snapshot_from_gps_fix(msg, 1.0).gps_time.has_value());

  gps_msgs::msg::GPSStatus status;
  EXPECT_FALSE(snapshot_from_gps_status(status, 1.0).gps_time.has_value());
}

TEST(SkyviewDataTest, SupportsOnlyFixTopics)
{
  EXPECT_TRUE(is_supported_msg_type("gps_msgs/msg/GNSSFix"));
  EXPECT_TRUE(is_supported_msg_type("gps_msgs/msg/GPSFix"));
  // A status alone has no position, DOPs or time for the summary.
  EXPECT_FALSE(is_supported_msg_type("gps_msgs/msg/GNSSStatus"));
  EXPECT_FALSE(is_supported_msg_type("gps_msgs/msg/GPSStatus"));
  EXPECT_FALSE(is_supported_msg_type("gps_msgs/msg/GNSSSignal"));
}

TEST(SkyviewDataTest, SignalAndGnssNames)
{
  using gps_msgs::msg::GNSSSignal;
  EXPECT_EQ(signal_name(GNSSSignal::GNSS_ID_GPS, 0), "L1 C/A");
  EXPECT_EQ(signal_name(GNSSSignal::GNSS_ID_GPS, 3), "L2 CL");
  EXPECT_EQ(signal_name(GNSSSignal::GNSS_ID_GALILEO, 5), "E5b I");
  EXPECT_EQ(signal_name(GNSSSignal::GNSS_ID_BEIDOU, 10), "B3I D2");
  EXPECT_EQ(signal_name(GNSSSignal::GNSS_ID_QZSS, 12), "L1 C/B");
  EXPECT_EQ(signal_name(GNSSSignal::GNSS_ID_GLONASS, 2), "L2 OF");
  EXPECT_EQ(signal_name(GNSSSignal::GNSS_ID_NAVIC, 0), "L5 A");
  // A signal the table lacks still says which it is.
  EXPECT_EQ(signal_name(GNSSSignal::GNSS_ID_GPS, 9), "Signal 9");
  EXPECT_EQ(signal_name(GNSSSignal::GNSS_ID_IMES, 0), "Signal 0");
  // Either identifier unknown leaves nothing to name.
  EXPECT_EQ(signal_name(GNSSSignal::GNSS_ID_UNKNOWN, 0), "");
  EXPECT_EQ(signal_name(GNSSSignal::GNSS_ID_GPS, GNSSSignal::SIGNAL_ID_UNKNOWN), "");

  EXPECT_EQ(gnss_name(GNSSSignal::GNSS_ID_GALILEO), "Galileo");
  EXPECT_EQ(gnss_name(GNSSSignal::GNSS_ID_NAVIC), "NavIC");
  EXPECT_EQ(gnss_name(GNSSSignal::GNSS_ID_UNKNOWN), "Unknown");
}

namespace
{

SatelliteInfo make_signal(
  int32_t prn, std::optional<int32_t> snr, bool used, std::optional<int32_t> elevation,
  std::string name)
{
  SatelliteInfo sat;
  sat.prn = prn;
  sat.snr = snr;
  sat.used = used;
  sat.elevation = elevation;
  sat.azimuth = elevation.has_value() ? std::optional<int32_t>(100) : std::nullopt;
  sat.signal = std::move(name);
  return sat;
}

/// A GNSSStatus signal, from degrees as the widgets show them.
gps_msgs::msg::GNSSSignal gnss_signal(
  int32_t prn, uint8_t gnss_id, uint8_t signal_id, double elevation_deg, double azimuth_deg,
  double cn0, bool used)
{
  gps_msgs::msg::GNSSSignal signal;
  signal.prn = prn;
  signal.gnss_id = gnss_id;
  signal.signal_id = signal_id;
  signal.elevation = elevation_deg * M_PI / 180.0;
  signal.azimuth = azimuth_deg * M_PI / 180.0;
  signal.cn0 = cn0;
  signal.used = used;
  return signal;
}

}  // namespace

TEST(SkyviewDataTest, MergeSignalsKeepsTheStrongestPerSatellite)
{
  const std::vector<SatelliteInfo> entries = {
    make_signal(9, 25, false, 50, "L1 C/A"),
    make_signal(4, std::nullopt, false, 82, "L1 C/A"),
    make_signal(9, 30, true, 50, "L2 CL"),     // stronger, and used
    make_signal(4, 22, false, std::nullopt, "L2 CL"),  // stronger, without a position
    make_signal(0, 10, false, 5, ""),
    make_signal(0, 11, false, 6, ""),          // no PRN: never merged
  };

  const std::vector<SatelliteInfo> merged = merge_signals(entries);
  ASSERT_EQ(merged.size(), 4u);
  EXPECT_EQ(merged[0].prn, 9);
  EXPECT_EQ(merged[0].snr, 30);
  EXPECT_EQ(merged[0].signal, "L2 CL");
  EXPECT_TRUE(merged[0].used);
  EXPECT_EQ(merged[1].prn, 4);
  EXPECT_EQ(merged[1].snr, 22);
  EXPECT_EQ(merged[1].elevation, 82);  // from the weaker signal, the only one with it
  EXPECT_TRUE(merged[1].has_position());
  EXPECT_EQ(merged[2].prn, 0);
  EXPECT_EQ(merged[3].prn, 0);
}

TEST(SkyviewDataTest, ParseGnssStatusKeepsEachSignal)
{
  using gps_msgs::msg::GNSSSignal;
  using gps_msgs::msg::GNSSStatus;
  GNSSStatus msg;
  msg.header.frame_id = "gps";
  msg.status = GNSSStatus::STATUS_DGPS_FIX;
  msg.satellites_used = 2;
  msg.satellites_visible = 3;
  // PRN 9 on L1 C/A and L2 CL (the L2 unused), Galileo 312 on E1 C, and an
  // entry the receiver could not identify.
  msg.satellite_signals = {
    gnss_signal(9, GNSSSignal::GNSS_ID_GPS, 0, 50.0, 322.0, 25.0, true),
    gnss_signal(312, GNSSSignal::GNSS_ID_GALILEO, 0, 30.0, 100.0, 33.0, true),
    gnss_signal(9, GNSSSignal::GNSS_ID_GPS, 3, 50.0, 322.0, 20.4, false),
    gnss_signal(
      140, GNSSSignal::GNSS_ID_UNKNOWN, GNSSSignal::SIGNAL_ID_UNKNOWN, 20.0, 200.0,
      std::nan(""), false),
  };

  const SkyviewSnapshot snap = snapshot_from_gnss_status(msg, 7.0);
  EXPECT_EQ(snap.source_type, "GNSSStatus");
  EXPECT_TRUE(snap.per_signal);
  EXPECT_EQ(snap.frame_id, "gps");
  EXPECT_EQ(snap.fix_status_label, "DGPS Fix");
  EXPECT_EQ(snap.satellites_used, 2);
  EXPECT_EQ(snap.satellites_visible, 3);
  EXPECT_DOUBLE_EQ(snap.received_monotonic, 7.0);

  ASSERT_EQ(snap.satellites.size(), 4u);
  // Radians back in the whole degrees the widgets show.
  EXPECT_EQ(snap.satellites[0].prn, 9);
  EXPECT_EQ(snap.satellites[0].elevation, 50);
  EXPECT_EQ(snap.satellites[0].azimuth, 322);
  EXPECT_EQ(snap.satellites[0].snr, 25);
  EXPECT_EQ(snap.satellites[0].signal, "L1 C/A");
  EXPECT_EQ(snap.satellites[0].sigid, 0);
  EXPECT_TRUE(snap.satellites[0].used);
  EXPECT_EQ(snap.satellites[1].constellation, "Galileo");
  EXPECT_EQ(snap.satellites[1].signal, "E1 C");
  EXPECT_EQ(snap.satellites[2].prn, 9);
  EXPECT_EQ(snap.satellites[2].signal, "L2 CL");
  EXPECT_EQ(snap.satellites[2].snr, 20);
  // Used per signal, as GNSSStatus has it.
  EXPECT_FALSE(snap.satellites[2].used);
  // Unidentified: constellation from the PRN, no signal, no SNR.
  EXPECT_FALSE(snap.satellites[3].gnssid.has_value());
  EXPECT_FALSE(snap.satellites[3].sigid.has_value());
  EXPECT_EQ(snap.satellites[3].signal, "");
  EXPECT_EQ(snap.satellites[3].constellation, "SBAS");
  EXPECT_FALSE(snap.satellites[3].snr.has_value());
}

TEST(SkyviewDataTest, ParseGnssStatusTakesAnyAzimuthAndUnknownAngles)
{
  using gps_msgs::msg::GNSSSignal;
  gps_msgs::msg::GNSSStatus msg;
  msg.satellite_signals = {
    gnss_signal(5, GNSSSignal::GNSS_ID_GPS, 0, 40.0, -90.0, 30.0, true),  // west, as -pi/2
    gnss_signal(6, GNSSSignal::GNSS_ID_GPS, 0, -5.0, 10.0, 30.0, true),   // below the horizon
    gnss_signal(7, GNSSSignal::GNSS_ID_GPS, 0, std::nan(""), std::nan(""), 30.0, true),
  };
  const SkyviewSnapshot snap = snapshot_from_gnss_status(msg, 1.0);
  ASSERT_EQ(snap.satellites.size(), 3u);
  EXPECT_EQ(snap.satellites[0].azimuth, 270);
  EXPECT_FALSE(snap.satellites[1].elevation.has_value());
  EXPECT_FALSE(snap.satellites[2].has_position());
}

TEST(SkyviewDataTest, ParseGnssStatusCountsSatellitesWhenTheCountsAreMissing)
{
  using gps_msgs::msg::GNSSSignal;
  gps_msgs::msg::GNSSStatus msg;
  msg.satellite_signals = {
    gnss_signal(9, GNSSSignal::GNSS_ID_GPS, 0, 50.0, 322.0, 25.0, true),
    gnss_signal(9, GNSSSignal::GNSS_ID_GPS, 3, 50.0, 322.0, 20.0, true),
    gnss_signal(12, GNSSSignal::GNSS_ID_GPS, 0, 30.0, 100.0, 30.0, false),
  };

  const SkyviewSnapshot snap = snapshot_from_gnss_status(msg, 1.0);
  EXPECT_EQ(snap.satellites_visible, 2);
  EXPECT_EQ(snap.satellites_used, 1);
  EXPECT_EQ(snap.satellites.size(), 3u);
}

TEST(SkyviewDataTest, GpsStatusMergesRepeatedPrns)
{
  // An older gpsd_client, or a bag from one, lists a dual-band satellite once
  // per signal and counts signals. GPSStatus can't say which entry is which,
  // so they are merged and the satellites counted.
  gps_msgs::msg::GPSStatus msg;
  msg.satellites_used = 3;
  msg.satellite_used_prn = {9, 26, 9};
  msg.satellites_visible = 5;
  msg.satellite_visible_prn = {4, 9, 26, 4, 9};
  msg.satellite_visible_z = {82, 50, 14, 82, 50};
  msg.satellite_visible_azimuth = {30, 322, 46, 30, 322};
  msg.satellite_visible_snr = {19, 25, 26, 22, 20};

  const SkyviewSnapshot snap = snapshot_from_gps_status(msg, 1.0);
  EXPECT_FALSE(snap.per_signal);
  ASSERT_EQ(snap.satellites.size(), 3u);
  EXPECT_EQ(snap.satellites[0].prn, 4);
  EXPECT_EQ(snap.satellites[0].snr, 22);
  EXPECT_EQ(snap.satellites[1].prn, 9);
  EXPECT_EQ(snap.satellites[1].snr, 25);
  EXPECT_EQ(snap.satellites_visible, 3);
  EXPECT_EQ(snap.satellites_used, 2);

  // Without repeats the message's own counts stand, as before.
  gps_msgs::msg::GPSStatus single;
  single.satellites_used = 4;
  single.satellites_visible = 9;
  single.satellite_visible_prn = {1, 2};
  const SkyviewSnapshot single_snap = snapshot_from_gps_status(single, 1.0);
  EXPECT_EQ(single_snap.satellites_visible, 9);
  EXPECT_EQ(single_snap.satellites_used, 4);
}

TEST(SkyviewDataTest, ParseGnssFixHasTheFixAndEachSignal)
{
  using gps_msgs::msg::GNSSSignal;
  gps_msgs::msg::GNSSFix msg;
  msg.header.frame_id = "antenna";
  msg.header.stamp.sec = 1700000000;
  msg.latitude = 29.4241;
  msg.longitude = -98.4936;
  msg.altitude = 198.5;
  msg.hdop = 0.9;
  msg.vdop = 1.4;
  msg.pdop = 1.7;
  msg.time = 1700000000.5;
  msg.status.status = gps_msgs::msg::GNSSStatus::STATUS_RTK_FIX;
  msg.status.satellites_used = 1;
  msg.status.satellites_visible = 1;
  msg.status.satellite_signals = {
    gnss_signal(9, GNSSSignal::GNSS_ID_GPS, 0, 50.0, 322.0, 25.0, true),
    gnss_signal(9, GNSSSignal::GNSS_ID_GPS, 3, 50.0, 322.0, 20.0, true),
  };

  const SkyviewSnapshot snap = snapshot_from_gnss_fix(msg, 3.0);
  EXPECT_EQ(snap.source_type, "GNSSFix");
  EXPECT_EQ(snap.frame_id, "antenna");
  EXPECT_DOUBLE_EQ(snap.stamp_sec, 1700000000.0);

  // The fix summary, as from a GPSFix...
  EXPECT_EQ(snap.latitude, 29.4241);
  EXPECT_EQ(snap.longitude, -98.4936);
  EXPECT_EQ(snap.altitude, 198.5);
  EXPECT_EQ(snap.hdop, 0.9);
  EXPECT_EQ(snap.vdop, 1.4);
  EXPECT_EQ(snap.pdop, 1.7);
  EXPECT_EQ(snap.gps_time, 1700000000.5);
  EXPECT_EQ(snap.fix_dimension, 3);
  EXPECT_EQ(snap.fix_status_label, "3D RTK Fixed");

  // ...with each signal, as from a GNSSStatus.
  EXPECT_TRUE(snap.per_signal);
  EXPECT_EQ(snap.satellites_visible, 1);
  ASSERT_EQ(snap.satellites.size(), 2u);
  EXPECT_EQ(snap.satellites[0].signal, "L1 C/A");
  EXPECT_EQ(snap.satellites[1].signal, "L2 CL");
}
