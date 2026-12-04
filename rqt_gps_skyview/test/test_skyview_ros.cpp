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

#include <QtCore/QByteArray>
#include <QtCore/QList>
#include <QtCore/QString>
#include <QtCore/QStringList>
#include <QtCore/QtGlobal>
#include <QtWidgets/QApplication>
#include <QtWidgets/QLabel>
#include <QtWidgets/QTableWidget>

#include <chrono>
#include <cstdlib>
#include <fstream>
#include <functional>
#include <map>
#include <memory>
#include <optional>
#include <sstream>
#include <string>
#include <thread>
#include <vector>

#include <class_loader/class_loader.hpp>
#include <gps_msgs/msg/gps_fix.hpp>
#include <gps_msgs/msg/gps_status.hpp>
#include <rclcpp/rclcpp.hpp>

#include <rqt_gps_skyview/upstream_headers.hpp>  // IWYU pragma: keep
#if RQT_GPS_SKYVIEW_HAS_RQT_GUI_CPP_PLUGIN_HPP
#include <rqt_gui_cpp/plugin.hpp>
#else
#include "rqt_gui_cpp/plugin.h"
#endif

#include <rqt_gps_skyview/skyview_data.hpp>
#include <rqt_gps_skyview/skyview_plugin.hpp>
#include <rqt_gps_skyview/skyview_widget.hpp>

using rqt_gps_skyview::GpsSkyviewPlugin;
using rqt_gps_skyview::SkyviewWidget;
using rqt_gps_skyview::discover_supported_topics;
using rqt_gps_skyview::kGpsFixMsgType;
using rqt_gps_skyview::kGpsStatusMsgType;

namespace
{

class SkyviewRosIntegrationTest : public ::testing::Test
{
protected:
  void SetUp() override
  {
    pub_node_ = rclcpp::Node::make_shared("test_skyview_pub");
    sub_node_ = rclcpp::Node::make_shared("test_skyview_sub");
    executor_.add_node(pub_node_);
    executor_.add_node(sub_node_);
  }

  void TearDown() override
  {
    executor_.remove_node(pub_node_);
    executor_.remove_node(sub_node_);
    pub_node_.reset();
    sub_node_.reset();
  }

  bool spinUntil(
    const std::function<bool()> & predicate,
    double timeout_sec = 5.0,
    const std::function<void()> & tick_fn = nullptr)
  {
    const auto deadline =
      std::chrono::steady_clock::now() + std::chrono::duration<double>(timeout_sec);
    while (std::chrono::steady_clock::now() < deadline) {
      if (tick_fn) {
        tick_fn();
      }
      executor_.spin_some(std::chrono::milliseconds(20));
      QApplication::processEvents();
      if (predicate()) {
        return true;
      }
      std::this_thread::sleep_for(std::chrono::milliseconds(10));
    }
    return predicate();
  }

  rclcpp::Node::SharedPtr pub_node_;
  rclcpp::Node::SharedPtr sub_node_;
  rclcpp::executors::SingleThreadedExecutor executor_;
};

}  // namespace

TEST_F(SkyviewRosIntegrationTest, DiscoversAndReceivesGpsFixAndGpsStatus)
{
  const std::string fix_topic = "/test_skyview/extended_fix";
  const std::string status_topic = "/test_skyview/gps_status";

  auto fix_pub = pub_node_->create_publisher<gps_msgs::msg::GPSFix>(fix_topic, 10);
  rclcpp::QoS best_effort_qos(rclcpp::KeepLast(10));
  best_effort_qos.reliability(rclcpp::ReliabilityPolicy::BestEffort);
  auto status_pub =
    pub_node_->create_publisher<gps_msgs::msg::GPSStatus>(status_topic, best_effort_qos);

  auto topics_discovered = [&]() {
      const auto topics = discover_supported_topics(sub_node_);
      std::map<std::string, std::string> by_name(topics.begin(), topics.end());
      return by_name[fix_topic] == kGpsFixMsgType &&
             by_name[status_topic] == kGpsStatusMsgType;
    };
  ASSERT_TRUE(spinUntil(topics_discovered, 5.0)) << "Timed out waiting for ROS 2 topic discovery";

  SkyviewWidget widget(sub_node_, fix_topic);

  gps_msgs::msg::GPSFix fix_msg;
  fix_msg.latitude = 30.2672;
  fix_msg.longitude = -97.7431;
  fix_msg.altitude = 150.0;
  fix_msg.hdop = 1.1;
  fix_msg.status.status = gps_msgs::msg::GPSStatus::STATUS_FIX;
  fix_msg.status.satellites_used = 2;
  fix_msg.status.satellite_used_prn = {5, 19};
  fix_msg.status.satellites_visible = 2;
  fix_msg.status.satellite_visible_prn = {5, 19};
  fix_msg.status.satellite_visible_z = {40, 72};
  fix_msg.status.satellite_visible_azimuth = {85, 240};
  fix_msg.status.satellite_visible_snr = {39, 44};

  const bool received_fix = spinUntil(
    [&]() {
      widget.pollUiUpdate();
      const auto & snapshot = widget.displayedSnapshot();
      return snapshot.has_value() && snapshot->source_type == "GPSFix";
    },
    5.0,
    [&]() {fix_pub->publish(fix_msg);});
  ASSERT_TRUE(received_fix) << "Did not receive GPSFix message";
  EXPECT_EQ(widget.satelliteTable()->rowCount(), 2);
  EXPECT_EQ(widget.statusBadge()->text(), QStringLiteral("3D Fix"));

  // Switch to BEST_EFFORT GPSStatus topic.
  widget.setTopic(status_topic);
  gps_msgs::msg::GPSStatus status_msg;
  status_msg.status = gps_msgs::msg::GPSStatus::STATUS_DGPS_FIX;
  status_msg.satellites_used = 1;
  status_msg.satellite_used_prn = {88};
  status_msg.satellites_visible = 2;
  status_msg.satellite_visible_prn = {88, 91};
  status_msg.satellite_visible_z = {55, 15};
  status_msg.satellite_visible_azimuth = {12, 199};
  status_msg.satellite_visible_snr = {36, 21};

  const bool received_status = spinUntil(
    [&]() {
      widget.pollUiUpdate();
      const auto & snapshot = widget.displayedSnapshot();
      return snapshot.has_value() && snapshot->source_type == "GPSStatus";
    },
    5.0,
    [&]() {status_pub->publish(status_msg);});
  ASSERT_TRUE(received_status) << "Did not receive GPSStatus message";
  EXPECT_EQ(widget.statusBadge()->text(), QStringLiteral("DGPS Fix"));
  EXPECT_EQ(widget.satelliteTable()->rowCount(), 2);

  widget.shutdownPlugin();
}

TEST_F(SkyviewRosIntegrationTest, PendingTopicSubscribesWhenPublisherAppears)
{
  const std::string late_topic = "/test_skyview/late_fix";
  SkyviewWidget widget(sub_node_, late_topic);

  ASSERT_TRUE(widget.pendingTopic().has_value());
  EXPECT_EQ(*widget.pendingTopic(), late_topic);
  EXPECT_FALSE(widget.currentTopic().has_value());

  auto pub = pub_node_->create_publisher<gps_msgs::msg::GPSFix>(late_topic, 10);
  gps_msgs::msg::GPSFix msg;
  msg.status.status = gps_msgs::msg::GPSStatus::STATUS_FIX;
  msg.status.satellites_visible = 1;
  msg.status.satellite_visible_prn = {10};
  msg.status.satellite_visible_z = {50};
  msg.status.satellite_visible_azimuth = {120};
  msg.status.satellite_visible_snr = {40};

  const bool connected = spinUntil(
    [&]() {
      widget.pollUiUpdate();
      return widget.displayedSnapshot().has_value();
    },
    5.0,
    [&]() {
      widget.pollDiscovery();
      pub->publish(msg);
    });
  ASSERT_TRUE(connected) << "Pending topic failed to auto-subscribe once published";
  ASSERT_TRUE(widget.currentTopic().has_value());
  EXPECT_EQ(*widget.currentTopic(), late_topic);

  widget.shutdownPlugin();
}

TEST_F(SkyviewRosIntegrationTest, PluginManifestAndClassLoaderInstantiation)
{
  // Verify plugin.xml registers the C++ rqt_gui_cpp::Plugin class.
  std::ifstream xml_file(RQT_GPS_SKYVIEW_PLUGIN_XML);
  ASSERT_TRUE(xml_file.is_open()) << "Could not open " << RQT_GPS_SKYVIEW_PLUGIN_XML;
  std::ostringstream buffer;
  buffer << xml_file.rdbuf();
  const std::string xml = buffer.str();
  EXPECT_NE(xml.find("type=\"rqt_gps_skyview::GpsSkyviewPlugin\""), std::string::npos);
  EXPECT_NE(xml.find("base_class_type=\"rqt_gui_cpp::Plugin\""), std::string::npos);

  // Verify the exported shared library loads through class_loader as rqt_gui_cpp::Plugin.
  class_loader::ClassLoader loader(RQT_GPS_SKYVIEW_LIBRARY);
  const std::vector<std::string> classes = loader.getAvailableClasses<rqt_gui_cpp::Plugin>();
  ASSERT_EQ(classes.size(), 1u);
  EXPECT_EQ(classes[0], "rqt_gps_skyview::GpsSkyviewPlugin");

  auto instance = loader.createInstance<rqt_gui_cpp::Plugin>(classes[0]);
  ASSERT_NE(instance, nullptr);
  instance->passInNode(sub_node_);
  instance->shutdownPlugin();

  // Verify CLI topic argument parsing.
  EXPECT_EQ(
    GpsSkyviewPlugin::parseTopicArgument(
      QStringList{QStringLiteral("--topic"), QStringLiteral("/extended_fix")}),
    "/extended_fix");
  EXPECT_EQ(
    GpsSkyviewPlugin::parseTopicArgument(
      QStringList{QStringLiteral("--topic=/gps/fix")}),
    "/gps/fix");
  EXPECT_TRUE(
    GpsSkyviewPlugin::parseTopicArgument(
      QStringList{QStringLiteral("--other")}).empty());
}

int main(int argc, char ** argv)
{
  if (std::getenv("QT_QPA_PLATFORM") == nullptr) {
    qputenv("QT_QPA_PLATFORM", "offscreen");
  }
  ::testing::InitGoogleTest(&argc, argv);
  rclcpp::init(argc, argv);
  QApplication app(argc, argv);
  const int result = RUN_ALL_TESTS();
  if (rclcpp::ok()) {
    rclcpp::shutdown();
  }
  return result;
}
