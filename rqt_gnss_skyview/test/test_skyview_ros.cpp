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
#include <cstdint>
#include <cstdlib>
#include <fstream>
#include <functional>
#include <map>
#include <memory>
#include <optional>
#include <set>
#include <sstream>
#include <string>
#include <string_view>
#include <thread>
#include <utility>
#include <vector>

#include <class_loader/class_loader.hpp>
#include <gps_msgs/msg/gnss_fix.hpp>
#include <gps_msgs/msg/gnss_signal.hpp>
#include <gps_msgs/msg/gnss_status.hpp>
#include <gps_msgs/msg/gps_fix.hpp>
#include <gps_msgs/msg/gps_status.hpp>
#include <rclcpp/rclcpp.hpp>

#include <rqt_gnss_skyview/upstream_headers.hpp>  // IWYU pragma: keep
#if RQT_GNSS_SKYVIEW_HAS_RQT_GUI_CPP_PLUGIN_HPP
#include <rqt_gui_cpp/plugin.hpp>
#else
#include "rqt_gui_cpp/plugin.h"
#endif

#include <rqt_gnss_skyview/skyplot_widget.hpp>
#include <rqt_gnss_skyview/skyview_data.hpp>
#include <rqt_gnss_skyview/skyview_plugin.hpp>
#include <rqt_gnss_skyview/skyview_widget.hpp>

using rqt_gnss_skyview::GnssSkyviewPlugin;
using rqt_gnss_skyview::SkyviewWidget;
using rqt_gnss_skyview::discover_supported_topics;
using rqt_gnss_skyview::kGnssFixMsgType;
using rqt_gnss_skyview::kGpsFixMsgType;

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

TEST_F(SkyviewRosIntegrationTest, DiscoversAndReceivesGpsFixReliableAndBestEffort)
{
  const std::string fix_topic = "/test_skyview/extended_fix";
  const std::string best_effort_topic = "/test_skyview/best_effort_fix";

  auto fix_pub = pub_node_->create_publisher<gps_msgs::msg::GPSFix>(fix_topic, 10);
  rclcpp::QoS best_effort_qos(rclcpp::KeepLast(10));
  best_effort_qos.reliability(rclcpp::ReliabilityPolicy::BestEffort);
  auto best_effort_pub =
    pub_node_->create_publisher<gps_msgs::msg::GPSFix>(best_effort_topic, best_effort_qos);

  auto topics_discovered = [&]() {
      const auto topics = discover_supported_topics(sub_node_);
      std::map<std::string, std::string> by_name(topics.begin(), topics.end());
      return by_name[fix_topic] == kGpsFixMsgType &&
             by_name[best_effort_topic] == kGpsFixMsgType;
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

  // Switch to a BEST_EFFORT GPSFix topic.
  widget.setTopic(best_effort_topic);
  gps_msgs::msg::GPSFix dgps_msg;
  dgps_msg.latitude = 30.2672;
  dgps_msg.longitude = -97.7431;
  dgps_msg.altitude = 150.0;
  dgps_msg.status.status = gps_msgs::msg::GPSStatus::STATUS_DGPS_FIX;
  dgps_msg.status.satellites_used = 1;
  dgps_msg.status.satellite_used_prn = {88};
  dgps_msg.status.satellites_visible = 2;
  dgps_msg.status.satellite_visible_prn = {88, 91};
  dgps_msg.status.satellite_visible_z = {55, 15};
  dgps_msg.status.satellite_visible_azimuth = {12, 199};
  dgps_msg.status.satellite_visible_snr = {36, 21};

  const bool received_best_effort = spinUntil(
    [&]() {
      widget.pollUiUpdate();
      const auto & snapshot = widget.displayedSnapshot();
      const int16_t dgps = gps_msgs::msg::GPSStatus::STATUS_DGPS_FIX;
      return snapshot.has_value() && snapshot->fix_status == dgps;
    },
    5.0,
    [&]() {best_effort_pub->publish(dgps_msg);});
  ASSERT_TRUE(received_best_effort) << "Did not receive the BEST_EFFORT GPSFix message";
  EXPECT_EQ(widget.statusBadge()->text(), QStringLiteral("3D DGPS Fix"));
  EXPECT_EQ(widget.satelliteTable()->rowCount(), 2);

  widget.shutdownPlugin();
}

TEST_F(SkyviewRosIntegrationTest, DiscoversAndReceivesGnssMessages)
{
  using gps_msgs::msg::GNSSSignal;
  const std::string fix_topic = "/test_skyview_gnss/extended_fix";
  const std::string gnss_fix_topic = "/test_skyview_gnss/gnss_fix";
  const std::string gps_status_topic = "/test_skyview_gnss/a_gps_status";
  const std::string gnss_status_topic = "/test_skyview_gnss/gnss_status";

  auto fix_pub = pub_node_->create_publisher<gps_msgs::msg::GPSFix>(fix_topic, 10);
  auto gnss_fix_pub = pub_node_->create_publisher<gps_msgs::msg::GNSSFix>(gnss_fix_topic, 10);
  auto gps_status_pub =
    pub_node_->create_publisher<gps_msgs::msg::GPSStatus>(gps_status_topic, 10);
  auto gnss_status_pub =
    pub_node_->create_publisher<gps_msgs::msg::GNSSStatus>(gnss_status_topic, 10);

  // Only fixes, GNSS before GPS, whatever the topic names: a status alone has
  // no position, DOPs or time.
  const std::vector<std::string> expected = {
    gnss_fix_topic + " " + std::string(kGnssFixMsgType),
    fix_topic + " " + std::string(kGpsFixMsgType)};
  std::vector<std::string> discovered;
  auto topics_discovered = [&]() {
      discovered.clear();
      for (const auto & entry : discover_supported_topics(sub_node_)) {
        if (entry.first.rfind("/test_skyview_gnss/", 0) == 0) {
          discovered.push_back(entry.first + " " + entry.second);
        }
      }
      return discovered == expected;
    };
  const bool in_order = spinUntil(topics_discovered, 5.0);
  std::string found;
  for (const auto & entry : discovered) {
    found += "\n  " + entry;
  }
  ASSERT_TRUE(in_order) << "discovered:" << found;

  // A status topic given at startup is explained rather than waited on.
  SkyviewWidget widget(sub_node_, gnss_status_topic);
  const bool explained = spinUntil(
    [&]() {
      widget.pollDiscovery();
      return widget.skyplotWidget()->statusMessage().contains(
        QStringLiteral("is a GNSSStatus, which has no position"));
    },
    5.0);
  ASSERT_TRUE(explained) << widget.skyplotWidget()->statusMessage().toStdString();
  EXPECT_TRUE(
    widget.skyplotWidget()->statusMessage().contains(
      QString::fromStdString("such as " + gnss_fix_topic)))
    << widget.skyplotWidget()->statusMessage().toStdString();
  EXPECT_FALSE(widget.currentTopic().has_value());

  // And so is one chosen later.
  widget.setTopic(gps_status_topic);
  EXPECT_TRUE(
    widget.skyplotWidget()->statusMessage().contains(QStringLiteral("is a GPSStatus")))
    << widget.skyplotWidget()->statusMessage().toStdString();
  EXPECT_FALSE(widget.currentTopic().has_value());

  // PRN 9 on GPS L1 C/A and L2 CL, PRN 312 on Galileo E1 C.
  auto signal = [](int32_t prn, uint8_t gnss_id, uint8_t signal_id, double cn0) {
      GNSSSignal entry;
      entry.prn = prn;
      entry.gnss_id = gnss_id;
      entry.signal_id = signal_id;
      entry.elevation = 0.8;
      entry.azimuth = 5.6;
      entry.cn0 = cn0;
      entry.used = true;
      return entry;
    };
  gps_msgs::msg::GNSSFix gnss_fix;
  gnss_fix.latitude = 30.2672;
  gnss_fix.longitude = -97.7431;
  gnss_fix.altitude = 150.0;
  gnss_fix.time = 1796354853.0;
  gnss_fix.status.status = gps_msgs::msg::GNSSStatus::STATUS_FIX;
  gnss_fix.status.satellites_used = 2;
  gnss_fix.status.satellites_visible = 2;
  gnss_fix.status.satellite_signals = {
    signal(9, GNSSSignal::GNSS_ID_GPS, 0, 25.0),
    signal(312, GNSSSignal::GNSS_ID_GALILEO, 0, 33.0),
    signal(9, GNSSSignal::GNSS_ID_GPS, 3, 20.0),
  };

  widget.setTopic(gnss_fix_topic);
  const bool received = spinUntil(
    [&]() {
      widget.pollUiUpdate();
      const auto & snapshot = widget.displayedSnapshot();
      return snapshot.has_value() && snapshot->source_type == "GNSSFix";
    },
    5.0,
    [&]() {gnss_fix_pub->publish(gnss_fix);});
  ASSERT_TRUE(received) << "Did not receive GNSSFix message";
  EXPECT_EQ(widget.statusBadge()->text(), QStringLiteral("3D Fix"));
  EXPECT_FALSE(widget.positionLabel()->isHidden());
  EXPECT_FALSE(widget.timeLabel()->isHidden());

  // A row per signal, named.
  QTableWidget * table = widget.satelliteTable();
  ASSERT_EQ(table->rowCount(), 3);
  int signal_col = -1;
  for (int col = 0; col < table->columnCount(); ++col) {
    if (table->horizontalHeaderItem(col)->text() == QStringLiteral("Signal")) {
      signal_col = col;
    }
  }
  ASSERT_GE(signal_col, 0);
  EXPECT_FALSE(table->isColumnHidden(signal_col));
  std::multiset<QString> rows;
  for (int row = 0; row < table->rowCount(); ++row) {
    rows.insert(
      table->item(row, 0)->text() + QStringLiteral(" ") + table->item(row, signal_col)->text());
  }
  EXPECT_EQ(
    rows,
    (std::multiset<QString>{QStringLiteral("9 L1 C/A"), QStringLiteral("9 L2 CL"),
      QStringLiteral("312 E1 C")}));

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
  std::ifstream xml_file(RQT_GNSS_SKYVIEW_PLUGIN_XML);
  ASSERT_TRUE(xml_file.is_open()) << "Could not open " << RQT_GNSS_SKYVIEW_PLUGIN_XML;
  std::ostringstream buffer;
  buffer << xml_file.rdbuf();
  const std::string xml = buffer.str();
  EXPECT_NE(xml.find("type=\"rqt_gnss_skyview::GnssSkyviewPlugin\""), std::string::npos);
  EXPECT_NE(xml.find("base_class_type=\"rqt_gui_cpp::Plugin\""), std::string::npos);

  // Verify the exported shared library loads through class_loader as rqt_gui_cpp::Plugin.
  class_loader::ClassLoader loader(RQT_GNSS_SKYVIEW_LIBRARY);
  const std::vector<std::string> classes = loader.getAvailableClasses<rqt_gui_cpp::Plugin>();
  ASSERT_EQ(classes.size(), 1u);
  EXPECT_EQ(classes[0], "rqt_gnss_skyview::GnssSkyviewPlugin");

  auto instance = loader.createInstance<rqt_gui_cpp::Plugin>(classes[0]);
  ASSERT_NE(instance, nullptr);
  instance->passInNode(sub_node_);
  instance->shutdownPlugin();

  // Verify CLI topic argument parsing.
  EXPECT_EQ(
    GnssSkyviewPlugin::parseTopicArgument(
      QStringList{QStringLiteral("--topic"), QStringLiteral("/extended_fix")}),
    "/extended_fix");
  EXPECT_EQ(
    GnssSkyviewPlugin::parseTopicArgument(
      QStringList{QStringLiteral("--topic=/gps/fix")}),
    "/gps/fix");
  EXPECT_TRUE(
    GnssSkyviewPlugin::parseTopicArgument(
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
