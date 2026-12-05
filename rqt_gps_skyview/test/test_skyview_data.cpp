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

#include <cstdint>
#include <initializer_list>
#include <limits>
#include <optional>
#include <string>
#include <utility>
#include <vector>

#include <gps_msgs/msg/gps_fix.hpp>
#include <gps_msgs/msg/gps_status.hpp>
#include <rqt_gps_skyview/skyview_data.hpp>

using rqt_gps_skyview::ColorMode;
using rqt_gps_skyview::SatelliteInfo;
using rqt_gps_skyview::SkyviewSnapshot;
using rqt_gps_skyview::TrailHistory;
using rqt_gps_skyview::constellation_rgb;
using rqt_gps_skyview::format_gps_time;
using rqt_gps_skyview::infer_constellation;
using rqt_gps_skyview::kSnrColorFair;
using rqt_gps_skyview::kSnrColorGood;
using rqt_gps_skyview::kSnrColorNone;
using rqt_gps_skyview::kSnrColorStrong;
using rqt_gps_skyview::kSnrColorWeak;
using rqt_gps_skyview::polar_to_xy;
using rqt_gps_skyview::satellite_rgb;
using rqt_gps_skyview::snapshot_from_gps_fix;
using rqt_gps_skyview::snapshot_from_gps_status;
using rqt_gps_skyview::snr_to_rgb;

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
