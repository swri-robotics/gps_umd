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

/// Proves the generated raw messages survive being parsed after gps.h.
///
/// This is the whole point of the constant renaming, and it needs its own
/// translation unit to mean
/// anything. gps.h defines every mask bit (`LATLON_SET`), the fix statuses
/// (`STATUS_RTK_FIX`) and `SET_HIGH_BIT` as plain object-like macros, while
/// rosidl emits message constants as `static constexpr` members. A generated
/// constant sharing a name with a gps.h macro is silently mangled by the
/// preprocessor in any file that saw gps.h first -- and downstream users
/// control neither our naming nor their own include order.
///
/// The legacy GPSStatus and NavSatStatus messages do share names with gps.h
/// macros: GPSStatus defines STATUS_RTK_FIX = 19, and gps.h STATUS_RTK_FIX = 3.
/// gpsd_client/gps.hpp, which every gpsd_client header includes instead of
/// gps.h, undefines those macros, so the legacy messages survive too, as long
/// as they come after a gpsd_client header. This file names no generated
/// message header, so it keeps working as the selected version changes.

#include <gps.h>  // IWYU pragma: keep
#include <gtest/gtest.h>

#include <cstdint>
#include <string>

#include <gpsd_client/gps.hpp>
#include <gpsd_client/gpsd_raw_message.hpp>

#include <gps_msgs/msg/gps_status.hpp>
#include <sensor_msgs/msg/nav_sat_status.hpp>

TEST(GpsdRawIncludeOrder, GeneratedConstantsSurviveGpsHFirst)
{
  // Reaching this line at all is most of the test: if any generated constant
  // collided with a gps.h macro, this file would not compile.
  EXPECT_EQ(gpsd_client::GpsdRawMsg::SET_LATLON, static_cast<uint64_t>(LATLON_SET));
  EXPECT_EQ(gpsd_client::GpsdRawMsg::SET_ONLINE, static_cast<uint64_t>(ONLINE_SET));
  EXPECT_EQ(gpsd_client::GpsdRawMsg::SET_AIS, static_cast<uint64_t>(AIS_SET));
  // Superset, not equality, for the same mid-pair reason as above.
  EXPECT_EQ(
    gpsd_client::GpsdRawMsg::SET_UNION & static_cast<uint64_t>(UNION_SET),
    static_cast<uint64_t>(UNION_SET));

  // SET_HIGHEST_BIT is a *count*, not a bit, and it is the one constant that
  // legitimately disagrees with the build's gps.h. Messages are generated from
  // the last rev of an API pair, and a pair spans a range of header states:
  // GPSDRaw14v0 comes from GPSd 3.26.1 (SET_HIGH_BIT 45) but GPSd 3.24 reports
  // the same API 14.0 with 44, because EOF_SET landed mid-pair. So the message
  // can only ever know about at least as many bits as this build.
  EXPECT_GE(
    gpsd_client::GpsdRawMsg::SET_HIGHEST_BIT,
    static_cast<uint64_t>(SET_HIGH_BIT));
}

TEST(GpsdRawIncludeOrder, LegacyConstantsSurviveGpsHFirst)
{
  // gps.h came first, but gpsd_raw_message.hpp included gps.hpp, which
  // undefined the macros these would otherwise collide with.
  EXPECT_EQ(19, gps_msgs::msg::GPSStatus::STATUS_RTK_FIX);
  EXPECT_EQ(0, gps_msgs::msg::GPSStatus::STATUS_FIX);
  EXPECT_EQ(0, sensor_msgs::msg::NavSatStatus::STATUS_FIX);
  EXPECT_EQ(-1, sensor_msgs::msg::NavSatStatus::STATUS_NO_FIX);
}

TEST(GpsdRawIncludeOrder, SelectedPairMatchesTheBuild)
{
  EXPECT_EQ(GPSD_RAW_FILL_MAJOR, GPSD_API_MAJOR_VERSION);
  EXPECT_EQ(GPSD_RAW_FILL_MINOR, GPSD_API_MINOR_VERSION);
}

int main(int argc, char ** argv)
{
  testing::InitGoogleTest(&argc, argv);
  return RUN_ALL_TESTS();
}
