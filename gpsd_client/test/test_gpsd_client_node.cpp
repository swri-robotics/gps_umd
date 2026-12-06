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

/* The whole node against a fake GPSd: parameters, topics, stamps and the
 * connection, through the same libgps calls a real daemon would see.
 *
 * The parser tests cover what a gps_data_t turns into. These cover everything
 * around that -- which topics exist, what each one publishes and when -- and
 * run everywhere, unlike the gpsfake suite, which needs a GPSd build.
 */

#include <gtest/gtest.h>

#include <algorithm>
#include <array>
#include <atomic>
#include <chrono>
#include <cmath>
#include <condition_variable>
#include <cstdarg>
#include <cstdint>
#include <cstdio>
#include <future>
#include <limits>
#include <memory>
#include <mutex>
#include <optional>
#include <set>
#include <string>
#include <thread>
#include <utility>
#include <vector>

#include <builtin_interfaces/msg/time.hpp>
#include <gps_msgs/msg/gnss_fix.hpp>
#include <gps_msgs/msg/gnss_signal.hpp>
#include <gps_msgs/msg/gnss_status.hpp>
#include <gps_msgs/msg/gps_fix.hpp>
#include <gps_msgs/msg/gps_status.hpp>
#include <gps_msgs/msg/gpsd_json.hpp>
#include <lifecycle_msgs/msg/state.hpp>
#include <lifecycle_msgs/msg/transition.hpp>
#include <lifecycle_msgs/srv/change_state.hpp>
#include <rclcpp/rclcpp.hpp>
#include <rclcpp_lifecycle/lifecycle_node.hpp>
#include <sensor_msgs/msg/nav_sat_fix.hpp>
#include <sensor_msgs/msg/nav_sat_status.hpp>

#include <gpsd_client/gps.hpp>
#include <gpsd_client/gpsd_client_base.hpp>
#include <gpsd_client/gpsd_client_component.hpp>
#include <gpsd_client/gpsd_client_lifecycle_component.hpp>
#include <gpsd_client/gpsd_raw_message.hpp>

#include "fake_gpsd.hpp"
#include "gpsd_json_fixture.hpp"

using namespace std::chrono_literals;

namespace
{

using gps_msgs::msg::GPSDJson;
using gps_msgs::msg::GPSFix;
using gps_msgs::msg::GNSSFix;
using gps_msgs::msg::GNSSSignal;
using gps_msgs::msg::GNSSStatus;
using gpsd_client::GpsdRawMsg;
using gpsd_client::test::FakeGpsd;
using lifecycle_msgs::msg::Transition;
using sensor_msgs::msg::NavSatFix;
using sensor_msgs::msg::NavSatStatus;

/// The published variance for a GPSd uncertainty, taken as 1.96 sigma.
double Variance(double uncertainty)
{
  const double sigma = uncertainty / 1.96;
  return sigma * sigma;
}

/// 2023-11-14T22:13:20.500Z
constexpr int32_t kGpsSec = 1700000000;
constexpr uint32_t kGpsNanosec = 500000000;

gpsd_client::test::Tpv threeDFix(double latitude = 29.44)
{
  gpsd_client::test::Tpv tpv;
  tpv.mode = MODE_3D;
  tpv.time = "2023-11-14T22:13:20.500Z";
  tpv.latitude = latitude;
  tpv.longitude = -98.61;
  tpv.alt_hae = 250.0;
  tpv.alt_msl = 280.0;
  tpv.epx = 1.5;
  tpv.epy = 2.5;
  tpv.epv = 3.5;
  tpv.eph = 4.5;
  tpv.sep = 5.5;
  return tpv;
}

std::string skyWithGps()
{
  std::vector<gpsd_client::test::Satellite> satellites(4);
  for (size_t i = 0; i < satellites.size(); ++i) {
    satellites[i].prn = static_cast<int>(10 + i);
    satellites[i].elevation = 45.0;
    satellites[i].azimuth = 90.0;
    satellites[i].snr = 40.0;
    satellites[i].used = true;
  }
  return gpsd_client::test::skyJson(satellites);
}

/// Collects every message on one topic.
template<typename MsgT>
class Collector
{
public:
  Collector(rclcpp::Node & node, const std::string & topic)
  {
    sub_ = node.create_subscription<MsgT>(
      topic, 100, [this](const typename MsgT::SharedPtr msg) {
        std::lock_guard<std::mutex> lock(mutex_);
        messages_.push_back(*msg);
        changed_.notify_all();
      });
  }

  bool connected() const
  {
    return sub_->get_publisher_count() > 0;
  }

  /// The next message not yet returned, if one arrives in time.
  std::optional<MsgT> next(std::chrono::milliseconds timeout = 5s)
  {
    std::unique_lock<std::mutex> lock(mutex_);
    if (!changed_.wait_for(lock, timeout, [this]() {return messages_.size() > taken_;})) {
      return std::nullopt;
    }
    return messages_[taken_++];
  }

  /// Wait until `count` messages have arrived in all, and return them.
  std::vector<MsgT> waitForCount(size_t count, std::chrono::milliseconds timeout = 5s)
  {
    std::unique_lock<std::mutex> lock(mutex_);
    changed_.wait_for(lock, timeout, [&]() {return messages_.size() >= count;});
    taken_ = messages_.size();
    return messages_;
  }

  /// True if nothing new arrives for `period`.
  bool staysQuiet(std::chrono::milliseconds period)
  {
    std::unique_lock<std::mutex> lock(mutex_);
    const size_t before = messages_.size();
    changed_.wait_for(lock, period, [&]() {return messages_.size() > before;});
    taken_ = messages_.size();
    return messages_.size() == before;
  }

private:
  typename rclcpp::Subscription<MsgT>::SharedPtr sub_;
  std::mutex mutex_;
  std::condition_variable changed_;
  std::vector<MsgT> messages_;
  size_t taken_ = 0;
};

/// Spins one node on a thread of its own until destroyed.
class Spinner
{
public:
  explicit Spinner(rclcpp::node_interfaces::NodeBaseInterface::SharedPtr node)
  : node_(node)
  {
    executor_.add_node(node_);
    thread_ = std::thread(&Spinner::run, this);
  }

  ~Spinner()
  {
    /* cancel() only stops a spin() that is already running; a spin() that
     * starts after it runs until the context shuts down. The thread may not
     * have reached spin() yet, so keep cancelling until spin() has returned.
     */
    while (!stopped_) {
      executor_.cancel();
      std::this_thread::sleep_for(1ms);
    }
    thread_.join();
    executor_.remove_node(node_);
  }

private:
  void run()
  {
    executor_.spin();
    stopped_ = true;
  }

  rclcpp::node_interfaces::NodeBaseInterface::SharedPtr node_;
  rclcpp::executors::SingleThreadedExecutor executor_;
  std::atomic<bool> stopped_{false};
  std::thread thread_;
};

/// Runs a gpsd_client node of type NodeT against a fake GPSd, and listens on
/// all four of its topics from a namespace no other test shares.
template<typename NodeT>
class NodeTest : public ::testing::Test
{
protected:
  void TearDown() override
  {
    // Stop spinning before the node goes, and drop the node, which closes
    // its connection, before the fake GPSd does.
    node_spinner_.reset();
    listener_spinner_.reset();
    fix_.reset();
    extended_fix_.reset();
    gnss_fix_.reset();
    gnss_status_.reset();
    raw_.reset();
    json_.reset();
    listener_.reset();
    node_.reset();
  }

  /// Construct the node and start everything spinning.
  /// Construct the node and start everything spinning. Both fix message
  /// families are published unless the test says otherwise, or asks for the
  /// distro's defaults.
  void create(std::vector<rclcpp::Parameter> parameters = {}, bool distro_defaults = false)
  {
    static int count = 0;
    ns_ = "/node_test_" + std::to_string(count++);
    // Point the node at the fake GPSd, unless the test says otherwise.
    auto has = [&parameters](const std::string & name) {
        return std::any_of(
          parameters.begin(), parameters.end(),
          [&name](const rclcpp::Parameter & p) {return p.get_name() == name;});
      };
    if (!has("host")) {
      parameters.emplace_back("host", "127.0.0.1");
    }
    if (!has("port")) {
      parameters.emplace_back("port", fake_.port());
    }
    if (!distro_defaults && !has("publish_extended_fix")) {
      parameters.emplace_back("publish_extended_fix", true);
    }
    if (!distro_defaults && !has("publish_gnss")) {
      parameters.emplace_back("publish_gnss", true);
    }
    auto value_of = [&parameters](const std::string & name, bool fallback) {
        for (const rclcpp::Parameter & p : parameters) {
          if (p.get_name() == name) {
            return p.as_bool();
          }
        }
        return fallback;
      };
    extended_fix_expected_ =
      value_of("publish_extended_fix", gpsd_client::kPublishExtendedFixByDefault);
    gnss_expected_ = value_of("publish_gnss", gpsd_client::kPublishGnssByDefault);
    rclcpp::NodeOptions options;
    options.arguments({"--ros-args", "-r", "__ns:=" + ns_});
    options.parameter_overrides(parameters);
    node_ = std::make_shared<NodeT>(options);

    listener_ = std::make_shared<rclcpp::Node>("listener", ns_);
    fix_ = std::make_unique<Collector<NavSatFix>>(*listener_, "fix");
    extended_fix_ = std::make_unique<Collector<GPSFix>>(*listener_, "extended_fix");
    gnss_fix_ = std::make_unique<Collector<GNSSFix>>(*listener_, "gnss_fix");
    gnss_status_ = std::make_unique<Collector<GNSSStatus>>(*listener_, "gnss_status");
    raw_ = std::make_unique<Collector<GpsdRawMsg>>(*listener_, "gpsd_raw");
    json_ = std::make_unique<Collector<GPSDJson>>(*listener_, "gpsd_json");

    node_spinner_ = std::make_unique<Spinner>(node_->get_node_base_interface());
    listener_spinner_ = std::make_unique<Spinner>(listener_->get_node_base_interface());
  }

  /// Wait until the fix topics are connected, so nothing sent is missed.
  void waitForDiscovery(bool raw = false, bool json = false)
  {
    const auto deadline = std::chrono::steady_clock::now() + 5s;
    while (std::chrono::steady_clock::now() < deadline) {
      if (fix_->connected() &&
        (!extended_fix_expected_ || extended_fix_->connected()) &&
        (!gnss_expected_ || (gnss_fix_->connected() && gnss_status_->connected())) &&
        (!raw || raw_->connected()) && (!json || json_->connected()))
      {
        return;
      }
      std::this_thread::sleep_for(10ms);
    }
    FAIL() << "the node's topics never connected";
  }

  /* Wait until the fix topics' publishers are gone, as they are after a
   * lifecycle cleanup. Otherwise the next waitForDiscovery() can return on the
   * old match, before the recreated publishers have been discovered.
   */
  void waitForPublishersGone()
  {
    const auto deadline = std::chrono::steady_clock::now() + 5s;
    while (std::chrono::steady_clock::now() < deadline) {
      if (!fix_->connected() && !extended_fix_->connected() && !gnss_fix_->connected() &&
        !gnss_status_->connected())
      {
        return;
      }
      std::this_thread::sleep_for(10ms);
    }
    FAIL() << "the node's publishers outlived it";
  }

  size_t publishers(const std::string & topic)
  {
    return listener_->count_publishers(ns_ + "/" + topic);
  }

  FakeGpsd fake_;
  std::string ns_;
  std::shared_ptr<NodeT> node_;
  rclcpp::Node::SharedPtr listener_;
  std::unique_ptr<Collector<NavSatFix>> fix_;
  std::unique_ptr<Collector<GPSFix>> extended_fix_;
  std::unique_ptr<Collector<GNSSFix>> gnss_fix_;
  std::unique_ptr<Collector<GNSSStatus>> gnss_status_;
  /// Whether the node publishes extended_fix, and gnss_fix and gnss_status.
  bool extended_fix_expected_{true};
  bool gnss_expected_{true};
  std::unique_ptr<Collector<GpsdRawMsg>> raw_;
  std::unique_ptr<Collector<GPSDJson>> json_;
  std::unique_ptr<Spinner> node_spinner_;
  std::unique_ptr<Spinner> listener_spinner_;
};

/// The unmanaged node, which connects and streams as soon as it exists.
class ClientNode : public NodeTest<gpsd_client::GPSDClientComponent>
{
protected:
  void start(const std::vector<rclcpp::Parameter> & parameters = {})
  {
    create(parameters);
    ASSERT_TRUE(fake_.acceptClient()) << "the node never connected";
    watch_ = fake_.waitFor("?WATCH=");
    ASSERT_FALSE(watch_.empty()) << "the node never asked GPSd to stream";
  }

  std::string watch_;
};

}  // namespace

TEST_F(ClientNode, AsksGpsdToStreamJson)
{
  start();
  EXPECT_NE(watch_.find("\"enable\":true"), std::string::npos) << watch_;
  EXPECT_NE(watch_.find("\"json\":true"), std::string::npos) << watch_;
}

TEST_F(ClientNode, PublishesAFixFromATpvReport)
{
  start();
  waitForDiscovery();
  ASSERT_TRUE(fake_.send(skyWithGps()));
  ASSERT_TRUE(fake_.send(gpsd_client::test::tpvJson(threeDFix())));

  auto fix = fix_->next();
  ASSERT_TRUE(fix.has_value());
  EXPECT_EQ("gps", fix->header.frame_id);
  EXPECT_EQ(sensor_msgs::msg::NavSatStatus::STATUS_FIX, fix->status.status);
  EXPECT_EQ(NavSatStatus::SERVICE_GPS, fix->status.service);
  EXPECT_DOUBLE_EQ(29.44, fix->latitude);
  EXPECT_DOUBLE_EQ(-98.61, fix->longitude);
  EXPECT_DOUBLE_EQ(250.0, fix->altitude);
  EXPECT_DOUBLE_EQ(Variance(1.5), fix->position_covariance[0]);
  EXPECT_DOUBLE_EQ(Variance(2.5), fix->position_covariance[4]);
  EXPECT_DOUBLE_EQ(Variance(3.5), fix->position_covariance[8]);
  EXPECT_EQ(NavSatFix::COVARIANCE_TYPE_DIAGONAL_KNOWN, fix->position_covariance_type);
  // use_gps_time defaults to true.
  EXPECT_EQ(kGpsSec, fix->header.stamp.sec);
  EXPECT_EQ(kGpsNanosec, fix->header.stamp.nanosec);

  auto extended = extended_fix_->next();
  ASSERT_TRUE(extended.has_value());
  EXPECT_EQ("gps", extended->header.frame_id);
  EXPECT_EQ(gps_msgs::msg::GPSStatus::STATUS_FIX, extended->status.status);
  EXPECT_DOUBLE_EQ(29.44, extended->latitude);
  EXPECT_DOUBLE_EQ(-98.61, extended->longitude);
  EXPECT_DOUBLE_EQ(250.0, extended->altitude);
  EXPECT_DOUBLE_EQ(5.5, extended->err);
  EXPECT_DOUBLE_EQ(4.5, extended->err_horz);
  EXPECT_DOUBLE_EQ(Variance(1.5), extended->position_covariance[0]);
  EXPECT_DOUBLE_EQ(Variance(2.5), extended->position_covariance[4]);
  EXPECT_DOUBLE_EQ(Variance(3.5), extended->position_covariance[8]);
  EXPECT_EQ(GPSFix::COVARIANCE_TYPE_DIAGONAL_KNOWN, extended->position_covariance_type);
  EXPECT_DOUBLE_EQ(1700000000.5, extended->time);
}

TEST_F(ClientNode, PublishesNoFixWithoutAFix)
{
  start();
  waitForDiscovery();
  gpsd_client::test::Tpv tpv;
  tpv.mode = MODE_NO_FIX;
  tpv.time = "2023-11-14T22:13:20.500Z";
  ASSERT_TRUE(fake_.send(gpsd_client::test::tpvJson(tpv)));

  auto fix = fix_->next();
  ASSERT_TRUE(fix.has_value());
  EXPECT_EQ(sensor_msgs::msg::NavSatStatus::STATUS_NO_FIX, fix->status.status);
  auto extended = extended_fix_->next();
  ASSERT_TRUE(extended.has_value());
  EXPECT_EQ(gps_msgs::msg::GPSStatus::STATUS_NO_FIX, extended->status.status);
  EXPECT_TRUE(std::isnan(extended->latitude));
  EXPECT_TRUE(std::isnan(extended->longitude));
}

TEST_F(ClientNode, NamesEveryTopicsFrameWithFrameId)
{
  start(
    {rclcpp::Parameter("frame_id", "antenna"), rclcpp::Parameter("publish_gpsd_raw", true),
      rclcpp::Parameter("publish_gpsd_json", true)});
  waitForDiscovery(true, true);
  ASSERT_TRUE(fake_.send(gpsd_client::test::tpvJson(threeDFix())));

  auto fix = fix_->next();
  auto extended = extended_fix_->next();
  auto gnss_fix = gnss_fix_->next();
  auto gnss_status = gnss_status_->next();
  auto raw = raw_->next();
  auto json = json_->next();
  ASSERT_TRUE(fix && extended && gnss_fix && gnss_status && raw && json);
  EXPECT_EQ("antenna", fix->header.frame_id);
  EXPECT_EQ("antenna", extended->header.frame_id);
  EXPECT_EQ("antenna", gnss_fix->header.frame_id);
  EXPECT_EQ("antenna", gnss_status->header.frame_id);
  EXPECT_EQ("antenna", raw->header.frame_id);
  EXPECT_EQ("antenna", json->header.frame_id);
}

TEST_F(ClientNode, StampsWithTheNodeClockWhenUseGpsTimeIsOff)
{
  start({rclcpp::Parameter("use_gps_time", false)});
  waitForDiscovery();
  const rclcpp::Time before = node_->get_clock()->now();
  ASSERT_TRUE(fake_.send(gpsd_client::test::tpvJson(threeDFix())));

  auto fix = fix_->next();
  ASSERT_TRUE(fix.has_value());
  const int64_t stamp = rclcpp::Time(fix->header.stamp).nanoseconds();
  EXPECT_GE(stamp, before.nanoseconds());
  EXPECT_LE(stamp, node_->get_clock()->now().nanoseconds());
}

TEST_F(ClientNode, UseGpsTimeStampsOnlyTheNavSatFix)
{
  // use_gps_time defaults to true.
  start({rclcpp::Parameter("publish_gpsd_raw", true)});
  waitForDiscovery(true);
  const rclcpp::Time before = node_->get_clock()->now();
  ASSERT_TRUE(fake_.send(gpsd_client::test::tpvJson(threeDFix())));

  auto fix = fix_->next();
  ASSERT_TRUE(fix.has_value());
  EXPECT_EQ(kGpsSec, fix->header.stamp.sec);
  EXPECT_EQ(kGpsNanosec, fix->header.stamp.nanosec);

  // extended_fix and gpsd_raw keep the ROS time the report was read, and
  // share it, while GPSFix::time carries the receiver's time.
  auto extended = extended_fix_->next();
  ASSERT_TRUE(extended.has_value());
  const int64_t stamp = rclcpp::Time(extended->header.stamp).nanoseconds();
  EXPECT_GE(stamp, before.nanoseconds());
  EXPECT_LE(stamp, node_->get_clock()->now().nanoseconds());
  EXPECT_DOUBLE_EQ(1700000000.5, extended->time);

  auto raw = raw_->next();
  ASSERT_TRUE(raw.has_value());
  EXPECT_EQ(extended->header.stamp, raw->header.stamp);
}

TEST_F(ClientNode, FallsBackToTheNodeClockWhenTheReportHasNoTime)
{
  // A receiver without a fix often has no time either, and GPSd then leaves
  // the time out of the report. use_gps_time cannot stamp with a time the
  // report does not have.
  start();
  waitForDiscovery();
  const rclcpp::Time before = node_->get_clock()->now();
  gpsd_client::test::Tpv tpv;
  tpv.mode = MODE_NO_FIX;
  ASSERT_TRUE(fake_.send(gpsd_client::test::tpvJson(tpv)));

  auto fix = fix_->next();
  ASSERT_TRUE(fix.has_value());
  EXPECT_GE(rclcpp::Time(fix->header.stamp).nanoseconds(), before.nanoseconds());
}

TEST_F(ClientNode, CheckFixByVarianceDropsOnlyTheNavSatFix)
{
  start({rclcpp::Parameter("check_fix_by_variance", true)});
  waitForDiscovery();
  gpsd_client::test::Tpv tpv = threeDFix();
  tpv.epx = NAN;
  tpv.epy = NAN;
  tpv.epv = NAN;
  ASSERT_TRUE(fake_.send(gpsd_client::test::tpvJson(tpv)));

  // GPSFix still reports the report, as a fix it does not trust.
  auto extended = extended_fix_->next();
  ASSERT_TRUE(extended.has_value());
  EXPECT_EQ(gps_msgs::msg::GPSStatus::STATUS_NO_FIX, extended->status.status);
  EXPECT_TRUE(fix_->staysQuiet(500ms));

  // A report with its variances gets through.
  ASSERT_TRUE(fake_.send(gpsd_client::test::tpvJson(threeDFix())));
  EXPECT_TRUE(fix_->next().has_value());
}

TEST_F(ClientNode, CheckFixByVariancePublishesA2DFixWithItsHorizontalCovariance)
{
  // As GPSd sends a 2D fix: no altitude, and no vertical uncertainty.
  start({rclcpp::Parameter("check_fix_by_variance", true)});
  waitForDiscovery();
  gpsd_client::test::Tpv tpv = threeDFix();
  tpv.mode = MODE_2D;
  tpv.alt_hae = NAN;
  tpv.alt_msl = NAN;
  tpv.epv = NAN;
  ASSERT_TRUE(fake_.send(gpsd_client::test::tpvJson(tpv)));

  auto fix = fix_->next();
  ASSERT_TRUE(fix.has_value()) << "the 2D fix was dropped";
  EXPECT_EQ(NavSatFix::COVARIANCE_TYPE_DIAGONAL_KNOWN, fix->position_covariance_type);
  EXPECT_DOUBLE_EQ(Variance(1.5), fix->position_covariance[0]);
  EXPECT_DOUBLE_EQ(Variance(2.5), fix->position_covariance[4]);
  EXPECT_TRUE(std::isnan(fix->position_covariance[8]));
  EXPECT_TRUE(std::isnan(fix->altitude));

  auto extended = extended_fix_->next();
  ASSERT_TRUE(extended.has_value());
  EXPECT_EQ(gps_msgs::msg::GPSStatus::STATUS_FIX, extended->status.status);
}

TEST_F(ClientNode, WithoutCheckFixByVarianceMarksTheCovarianceUnknown)
{
  start();
  waitForDiscovery();
  gpsd_client::test::Tpv tpv = threeDFix();
  tpv.epv = NAN;
  ASSERT_TRUE(fake_.send(gpsd_client::test::tpvJson(tpv)));

  auto fix = fix_->next();
  ASSERT_TRUE(fix.has_value());
  EXPECT_EQ(NavSatFix::COVARIANCE_TYPE_UNKNOWN, fix->position_covariance_type);
  EXPECT_EQ(0.0, fix->position_covariance[0]);
}

TEST_F(ClientNode, UncertaintyToSigmaScalesTheCovariance)
{
  start({rclcpp::Parameter("uncertainty_to_sigma", 1.0)});
  waitForDiscovery();
  ASSERT_TRUE(fake_.send(gpsd_client::test::tpvJson(threeDFix())));

  auto fix = fix_->next();
  ASSERT_TRUE(fix.has_value());
  EXPECT_DOUBLE_EQ(2.25, fix->position_covariance[0]);
  EXPECT_DOUBLE_EQ(12.25, fix->position_covariance[8]);
}

TEST_F(ClientNode, FallsBackToTheDefaultForAnInvalidUncertaintyToSigma)
{
  // Zero would divide by zero; the node warns and uses 1.96.
  start({rclcpp::Parameter("uncertainty_to_sigma", 0.0)});
  waitForDiscovery();
  ASSERT_TRUE(fake_.send(gpsd_client::test::tpvJson(threeDFix())));

  auto fix = fix_->next();
  ASSERT_TRUE(fix.has_value());
  EXPECT_DOUBLE_EQ(Variance(1.5), fix->position_covariance[0]);
  EXPECT_EQ(NavSatFix::COVARIANCE_TYPE_DIAGONAL_KNOWN, fix->position_covariance_type);
}

TEST_F(ClientNode, LegacyFixSemanticsKeepsTheOldNavSatFixCovariance)
{
  start({rclcpp::Parameter("legacy_fix_semantics", true)});
  waitForDiscovery();
  ASSERT_TRUE(fake_.send(gpsd_client::test::tpvJson(threeDFix())));

  auto fix = fix_->next();
  ASSERT_TRUE(fix.has_value());
  EXPECT_DOUBLE_EQ(1.5, fix->position_covariance[0]);
  EXPECT_DOUBLE_EQ(3.5, fix->position_covariance[8]);

  auto extended = extended_fix_->next();
  ASSERT_TRUE(extended.has_value());
  EXPECT_DOUBLE_EQ(Variance(1.5), extended->position_covariance[0]);
  EXPECT_DOUBLE_EQ(4.5, extended->err);
  EXPECT_DOUBLE_EQ(0.0, extended->err_horz);
}

TEST_F(ClientNode, AdvertisesTheRawAndJsonTopicsOnlyWhenAsked)
{
  start();
  waitForDiscovery();
  EXPECT_EQ(0u, publishers("gpsd_raw"));
  EXPECT_EQ(0u, publishers("gpsd_json"));
  EXPECT_EQ(1u, publishers("fix"));
  EXPECT_EQ(1u, publishers("extended_fix"));
  EXPECT_EQ(1u, publishers("gnss_fix"));
  EXPECT_EQ(1u, publishers("gnss_status"));
}

TEST_F(ClientNode, PublishesTheDistrosFixMessagesByDefault)
{
  // GNSS on Rolling, extended_fix on every released distro.
  create({}, true);
  ASSERT_TRUE(fake_.acceptClient());
  waitForDiscovery();
  const size_t gnss = gpsd_client::kPublishGnssByDefault ? 1u : 0u;
  EXPECT_EQ(1u - gnss, publishers("extended_fix"));
  EXPECT_EQ(gnss, publishers("gnss_fix"));
  EXPECT_EQ(gnss, publishers("gnss_status"));
  EXPECT_EQ(1u, publishers("fix"));
#ifdef GPSD_CLIENT_TEST_ROLLING
  EXPECT_TRUE(gpsd_client::kPublishGnssByDefault);
#else
  EXPECT_FALSE(gpsd_client::kPublishGnssByDefault);
#endif
}

TEST_F(ClientNode, ExtendedFixCanBeTurnedOff)
{
  start({rclcpp::Parameter("publish_extended_fix", false)});
  waitForDiscovery();
  ASSERT_TRUE(fake_.send(gpsd_client::test::tpvJson(threeDFix())));
  ASSERT_TRUE(gnss_fix_->next().has_value());
  EXPECT_EQ(0u, publishers("extended_fix"));
  EXPECT_EQ(1u, publishers("gnss_status"));
}

TEST_F(ClientNode, GnssCanBeTurnedOff)
{
  start({rclcpp::Parameter("publish_gnss", false)});
  waitForDiscovery();
  ASSERT_TRUE(fake_.send(gpsd_client::test::tpvJson(threeDFix())));
  ASSERT_TRUE(extended_fix_->next().has_value());
  EXPECT_EQ(0u, publishers("gnss_fix"));
  EXPECT_EQ(0u, publishers("gnss_status"));
}

namespace
{
/// Collects every message logged while it exists, for checking warnings.
class LogCapture
{
public:
  LogCapture()
  {
    std::lock_guard<std::mutex> lock(mutex());
    previous() = rcutils_logging_get_output_handler();
    messages().clear();
    rcutils_logging_set_output_handler(&LogCapture::handler);
  }

  ~LogCapture()
  {
    std::lock_guard<std::mutex> lock(mutex());
    rcutils_logging_set_output_handler(previous());
  }

  LogCapture(const LogCapture &) = delete;
  LogCapture & operator=(const LogCapture &) = delete;

  bool contains(const std::string & text) const
  {
    std::lock_guard<std::mutex> lock(mutex());
    return std::any_of(
      messages().begin(), messages().end(),
      [&text](const std::string & message) {return message.find(text) != std::string::npos;});
  }

private:
  static void handler(
    const rcutils_log_location_t * location, int severity, const char * name,
    rcutils_time_point_value_t timestamp, const char * format, va_list * args)
  {
    va_list copy;
    va_copy(copy, *args);
    std::array<char, 2048> buffer{};
    std::vsnprintf(buffer.data(), buffer.size(), format, copy);
    va_end(copy);
    std::lock_guard<std::mutex> lock(mutex());
    messages().emplace_back(buffer.data());
    if (previous() != nullptr) {
      previous()(location, severity, name, timestamp, format, args);
    }
  }

  static std::mutex & mutex()
  {
    static std::mutex instance;
    return instance;
  }

  static std::vector<std::string> & messages()
  {
    static std::vector<std::string> instance;
    return instance;
  }

  static rcutils_logging_output_handler_t & previous()
  {
    static rcutils_logging_output_handler_t instance = nullptr;
    return instance;
  }
};
}  // namespace

constexpr const char * kDeprecationWarning = "will be deprecated in a future release";

TEST_F(ClientNode, WarnsThatExtendedFixWillBeDeprecated)
{
  LogCapture log;
  start({rclcpp::Parameter("publish_extended_fix", true)});
  EXPECT_TRUE(log.contains(kDeprecationWarning));
}

TEST_F(ClientNode, DoesNotWarnWithoutExtendedFix)
{
  LogCapture log;
  start({rclcpp::Parameter("publish_extended_fix", false)});
  EXPECT_FALSE(log.contains(kDeprecationWarning));
}

TEST_F(ClientNode, MergesSignalsOnExtendedFixAndKeepsThemOnGnssFix)
{
  // A dual-band receiver's SKY: PRN 9 on L1 C/A and L2 CL, PRN 12 on L1 only.
  start();
  waitForDiscovery();

  std::vector<gpsd_client::test::Satellite> signals = {
    {9, 50.0, 322.0, 25.0, true},
    {12, 30.0, 100.0, 33.0, true},
    {9, 50.0, 322.0, 20.0, false},
  };
  signals[0].sigid = 0;
  signals[2].sigid = 3;
  gpsd_client::test::Tpv tpv = threeDFix(30.5);
  tpv.track = 90.0;
  ASSERT_TRUE(
    fake_.send(
      gpsd_client::test::skyJson(signals) + "\r\n" + gpsd_client::test::tpvJson(tpv) + "\r\n"));

  std::optional<GPSFix> extended;
  while ((extended = extended_fix_->next())) {
    if (extended->latitude == 30.5) {
      break;
    }
  }
  ASSERT_TRUE(extended.has_value()) << "no extended_fix for the report";
  EXPECT_EQ(2u, extended->status.satellites_visible);
  EXPECT_EQ((std::vector<int32_t>{9, 12}), extended->status.satellite_visible_prn);
  EXPECT_EQ((std::vector<int32_t>{25, 33}), extended->status.satellite_visible_snr);
  EXPECT_EQ(2u, extended->status.satellites_used);
  EXPECT_EQ((std::vector<int32_t>{9, 12}), extended->status.satellite_used_prn);
  EXPECT_DOUBLE_EQ(90.0, extended->track);

  // gnss_fix is published in the same cycle, with the same stamp and fix,
  // and gnss_status with its status.
  std::optional<GNSSFix> gnss_fix;
  while ((gnss_fix = gnss_fix_->next())) {
    if (gnss_fix->header.stamp == extended->header.stamp) {
      break;
    }
  }
  ASSERT_TRUE(gnss_fix.has_value()) << "no gnss_fix published with the extended_fix";
  EXPECT_DOUBLE_EQ(30.5, gnss_fix->latitude);
  EXPECT_DOUBLE_EQ(extended->longitude, gnss_fix->longitude);
  EXPECT_DOUBLE_EQ(extended->time, gnss_fix->time);
  EXPECT_DOUBLE_EQ(M_PI / 2.0, gnss_fix->course_over_ground);

  const GNSSStatus & status = gnss_fix->status;
  EXPECT_EQ(extended->status.status, status.status);
  EXPECT_EQ(2u, status.satellites_visible);
  EXPECT_EQ(2u, status.satellites_used);
  ASSERT_EQ(3u, status.satellite_signals.size());
  const std::vector<int32_t> prns = {9, 12, 9};
  const std::vector<uint8_t> signal_ids = {0, 0, 3};
  const std::vector<double> cn0s = {25, 33, 20};
  const std::vector<bool> used = {true, true, false};
  for (size_t i = 0; i < status.satellite_signals.size(); ++i) {
    SCOPED_TRACE(i);
    EXPECT_EQ(prns[i], status.satellite_signals[i].prn);
    EXPECT_EQ(GNSSSignal::GNSS_ID_GPS, status.satellite_signals[i].gnss_id);
    EXPECT_EQ(signal_ids[i], status.satellite_signals[i].signal_id);
    EXPECT_DOUBLE_EQ(cn0s[i], status.satellite_signals[i].cn0);
    EXPECT_EQ(used[i], status.satellite_signals[i].used);
  }
  EXPECT_DOUBLE_EQ(50.0 * M_PI / 180.0, status.satellite_signals[0].elevation);
  EXPECT_DOUBLE_EQ(322.0 * M_PI / 180.0, status.satellite_signals[0].azimuth);

  std::optional<GNSSStatus> gnss_status;
  while ((gnss_status = gnss_status_->next())) {
    if (gnss_status->header.stamp == extended->header.stamp) {
      break;
    }
  }
  ASSERT_TRUE(gnss_status.has_value()) << "no gnss_status published with the gnss_fix";
  EXPECT_EQ(status, *gnss_status);
}

TEST_F(ClientNode, RawTopicCarriesTheReport)
{
  start({rclcpp::Parameter("publish_gpsd_raw", true)});
  waitForDiscovery(true, false);
  ASSERT_TRUE(fake_.send(gpsd_client::test::tpvJson(threeDFix())));

  auto raw = raw_->next();
  ASSERT_TRUE(raw.has_value());
  EXPECT_EQ(MODE_3D, raw->fix_mode);
  EXPECT_DOUBLE_EQ(29.44, raw->fix_latitude);
  EXPECT_DOUBLE_EQ(-98.61, raw->fix_longitude);
  EXPECT_NE(0u, raw->set & LATLON_SET);
}

TEST_F(ClientNode, RawTopicPreservesUnionReportsBeforeTpvInSameCycle)
{
  /* A TPV report clears union bits in gps_data_t::set. Sending a VERSION
   * (union-arm) report followed immediately by a TPV in a single write
   * exercises multi-report draining in one poll cycle: gpsd_raw must publish
   * the VERSION report before the TPV overwrites the mask.
   */
  start({rclcpp::Parameter("publish_gpsd_raw", true)});
  waitForDiscovery(true, false);

  const std::string version =
    R"({"class":"VERSION","release":"3.27.5","rev":"release-3.27.5",)"
    R"("proto_major":3,"proto_minor":15})";
  const std::string tpv = gpsd_client::test::tpvJson(threeDFix(31.25));
  ASSERT_TRUE(fake_.send(version + "\r\n" + tpv + "\r\n"));

  const std::vector<GpsdRawMsg> raws = raw_->waitForCount(2);
  ASSERT_EQ(2u, raws.size());
  EXPECT_NE(0u, raws[0].set & GpsdRawMsg::SET_VERSION);
  EXPECT_EQ("3.27.5", raws[0].version_release);
  EXPECT_NE(0u, raws[1].set & GpsdRawMsg::SET_LATLON);
  EXPECT_DOUBLE_EQ(31.25, raws[1].fix_latitude);
}

TEST_F(ClientNode, JsonTopicCarriesEveryReportAndTheFixTopicsTheLatest)
{
  start({rclcpp::Parameter("publish_gpsd_json", true)});
  waitForDiscovery(false, true);
  const std::vector<std::string> reports = {
    gpsd_client::test::tpvJson(threeDFix(29.1)),
    gpsd_client::test::tpvJson(threeDFix(29.2)),
    gpsd_client::test::tpvJson(threeDFix(29.3)),
  };
  // One write, so all three are waiting when the node next reads.
  ASSERT_TRUE(fake_.send(reports[0] + "\r\n" + reports[1] + "\r\n" + reports[2] + "\r\n"));

  const std::vector<GPSDJson> json = json_->waitForCount(3);
  ASSERT_EQ(3u, json.size());
  for (size_t i = 0; i < reports.size(); ++i) {
    // libgps hands back the line as GPSd sent it, terminator and all.
    EXPECT_EQ(reports[i], json[i].json.substr(0, reports[i].size()));
    EXPECT_EQ("gps", json[i].header.frame_id);
  }

  auto fix = fix_->next();
  ASSERT_TRUE(fix.has_value());
  EXPECT_DOUBLE_EQ(29.3, fix->latitude);
}

TEST_F(ClientNode, AReportLibgpsCannotDecodeIsNotADisconnect)
{
  /* From GPSd 3.28 (API 17), gps_read() returns -1 not only when GPSd closes
   * the connection but also for a complete line libgps cannot decode: a class
   * it has no decoder for, such as SUBFRAME, or a report its JSON reader
   * rejects. Treating that as a disconnect dropped the connection on every
   * such report. Older libgps returns the line length for both, so this holds
   * on every version.
   */
  start({rclcpp::Parameter("publish_gpsd_json", true)});
  waitForDiscovery(false, true);
  const std::string subframe =
    R"({"class":"SUBFRAME","device":"/dev/ttyS0","tSV":5,"TOW17":101,)"
    R"("frame":1,"scaled":true})";
  const std::string rejected = R"({"class":"TPV","mode":3,"lat":"nan"})";
  const std::string tpv = gpsd_client::test::tpvJson(threeDFix(30.5));
  ASSERT_TRUE(fake_.send(subframe + "\r\n" + rejected + "\r\n" + tpv + "\r\n"));

  // The node stays connected...
  EXPECT_FALSE(fake_.waitForClose(1500ms)) << "the node closed the connection";

  // ...every line reaches the JSON topic, which exists for exactly the
  // reports libgps cannot decode, and the report after them is published.
  const std::vector<GPSDJson> json = json_->waitForCount(3);
  ASSERT_EQ(3u, json.size());
  EXPECT_EQ(subframe, json[0].json.substr(0, subframe.size()));
  EXPECT_EQ(rejected, json[1].json.substr(0, rejected.size()));
  EXPECT_EQ(tpv, json[2].json.substr(0, tpv.size()));
  auto fix = fix_->next();
  ASSERT_TRUE(fix.has_value());
  EXPECT_DOUBLE_EQ(30.5, fix->latitude);
}

TEST_F(ClientNode, CarriesAFullSkyviewIntactOnEveryTopic)
{
  /* A SKY report listing MAXCHANNELS satellites is the longest report GPSd
   * sends, and runs past GPS_JSON_RESPONSE_MAX. That is the range where the
   * node's message_ buffer has to match libgps's own, since gps_read() copies
   * the whole line into it regardless of the size it is given; see
   * GPSDClientBase. Under AddressSanitizer this is the test that would catch a
   * buffer sized to the nominal maximum.
   */
  start(
    {rclcpp::Parameter("publish_gpsd_json", true),
      rclcpp::Parameter("publish_gpsd_raw", true)});
  waitForDiscovery(true, true);

  std::vector<gpsd_client::test::Satellite> satellites(MAXCHANNELS);
  for (size_t i = 0; i < satellites.size(); ++i) {
    satellites[i].prn = static_cast<int>(i + 1);
    satellites[i].elevation = 45.25;
    satellites[i].azimuth = 123.5;
    satellites[i].snr = 41.75;
    satellites[i].used = i < 12;
  }
  const std::string sky = gpsd_client::test::skyJson(satellites);
#ifdef GPS_JSON_RESPONSE_MAX
  const size_t nominal_max = GPS_JSON_RESPONSE_MAX;
#else
  const size_t nominal_max = 10240;
#endif
  ASSERT_GT(sky.size(), nominal_max) << "the report no longer exercises the long-line case";

  // In one write, so the fix and the skyview are usually published together.
  ASSERT_TRUE(fake_.send(gpsd_client::test::tpvJson(threeDFix()) + "\r\n" + sky + "\r\n"));

  // The JSON topic carries the line byte for byte.
  bool json_seen = false;
  while (auto json = json_->next()) {
    if (json->json.rfind("{\"class\":\"SKY\"", 0) == 0) {
      EXPECT_EQ(sky, json->json.substr(0, sky.size()));
      json_seen = true;
      break;
    }
  }
  EXPECT_TRUE(json_seen) << "the SKY report never reached gpsd_json";

  // extended_fix and gpsd_raw carry every satellite. A cycle can land between
  // the two reports, so look past an earlier message without the skyview.
  std::optional<GPSFix> extended_fix;
  while ((extended_fix = extended_fix_->next())) {
    if (extended_fix->status.satellites_visible > 0) {
      break;
    }
  }
  ASSERT_TRUE(extended_fix.has_value()) << "no extended_fix carried the skyview";
  EXPECT_EQ(MAXCHANNELS, extended_fix->status.satellites_visible);
  ASSERT_EQ(static_cast<size_t>(MAXCHANNELS), extended_fix->status.satellite_visible_prn.size());
  EXPECT_EQ(MAXCHANNELS, extended_fix->status.satellite_visible_prn.back());
  EXPECT_EQ(12u, extended_fix->status.satellite_used_prn.size());

  std::optional<GpsdRawMsg> raw;
  while ((raw = raw_->next())) {
    if (raw->satellites_visible > 0) {
      break;
    }
  }
  ASSERT_TRUE(raw.has_value()) << "no gpsd_raw carried the skyview";
  ASSERT_EQ(static_cast<size_t>(MAXCHANNELS), raw->skyview_prn.size());
  EXPECT_EQ(MAXCHANNELS, raw->skyview_prn.back());

  // And the connection survived it: the next report arrives as usual.
  ASSERT_TRUE(fake_.send(gpsd_client::test::tpvJson(threeDFix(32.0))));
  std::optional<NavSatFix> fix;
  while ((fix = fix_->next())) {
    if (fix->latitude == 32.0) {
      break;
    }
  }
  EXPECT_TRUE(fix.has_value()) << "nothing published after the long report";
}

TEST(PublishRate, IsClampedToWhatTheTimerCanRun)
{
  EXPECT_EQ(1, gpsd_client::clampPublishRate(-5));
  EXPECT_EQ(1, gpsd_client::clampPublishRate(0));
  EXPECT_EQ(1, gpsd_client::clampPublishRate(1));
  EXPECT_EQ(10, gpsd_client::clampPublishRate(10));
  EXPECT_EQ(1000, gpsd_client::clampPublishRate(1000));
  // 1000 / 1001 would be a 0 ms timer period.
  EXPECT_EQ(1000, gpsd_client::clampPublishRate(1001));
  EXPECT_EQ(1000, gpsd_client::clampPublishRate(5000));
}

TEST_F(ClientNode, PublishesAtAnOverlyHighPublishRate)
{
  start({rclcpp::Parameter("publish_rate", 5000)});
  waitForDiscovery();
  ASSERT_TRUE(fake_.send(gpsd_client::test::tpvJson(threeDFix())));
  EXPECT_TRUE(fix_->next(3s).has_value());
}

TEST_F(ClientNode, FallsBackToOneHertzForAnInvalidPublishRate)
{
  start({rclcpp::Parameter("publish_rate", 0)});
  waitForDiscovery();
  ASSERT_TRUE(fake_.send(gpsd_client::test::tpvJson(threeDFix())));
  EXPECT_TRUE(fix_->next(3s).has_value());
}

TEST_F(ClientNode, PublishesAtMostAtPublishRate)
{
  /* The node publishes once per poll however many reports arrive, so a steady
   * stream of reports is published at publish_rate. Two seconds at 2 Hz is
   * four fixes; the default 10 Hz would give about twenty. The bounds leave
   * room for a late first poll and a loaded machine on both sides.
   */
  start({rclcpp::Parameter("publish_rate", 2)});
  waitForDiscovery();

  const auto end = std::chrono::steady_clock::now() + 2s;
  while (std::chrono::steady_clock::now() < end) {
    ASSERT_TRUE(fake_.send(gpsd_client::test::tpvJson(threeDFix())));
    std::this_thread::sleep_for(20ms);
  }
  // Let the last poll after the stream land before counting.
  std::this_thread::sleep_for(600ms);

  const size_t published = fix_->waitForCount(0, 0ms).size();
  EXPECT_GE(published, 2u);
  EXPECT_LE(published, 7u) << "publish_rate did not limit the rate";
}

TEST_F(ClientNode, OverrideAugmentationSourceReportsDgpsAsSbas)
{
  // No SBAS satellite in the skyview, so only the parameter can make it SBAS.
  gpsd_client::test::Tpv dgps = threeDFix();
  dgps.status = gpsd_client::gps_h::kStatusDgps;

  start({rclcpp::Parameter("override_augmentation_source", true)});
  waitForDiscovery();
  ASSERT_TRUE(fake_.send(gpsd_client::test::tpvJson(dgps)));

  auto fix = fix_->next();
  ASSERT_TRUE(fix.has_value());
  EXPECT_EQ(NavSatStatus::STATUS_SBAS_FIX, fix->status.status);
  auto extended = extended_fix_->next();
  ASSERT_TRUE(extended.has_value());
  EXPECT_EQ(gps_msgs::msg::GPSStatus::STATUS_SBAS_FIX, extended->status.status);
}

TEST_F(ClientNode, WithoutOverrideAugmentationSourceDgpsStaysGroundBased)
{
  // The control for the test above: the same report, without the parameter.
  gpsd_client::test::Tpv dgps = threeDFix();
  dgps.status = gpsd_client::gps_h::kStatusDgps;

  start();
  waitForDiscovery();
  ASSERT_TRUE(fake_.send(gpsd_client::test::tpvJson(dgps)));

  auto fix = fix_->next();
  ASSERT_TRUE(fix.has_value());
  EXPECT_EQ(NavSatStatus::STATUS_GBAS_FIX, fix->status.status);
  auto extended = extended_fix_->next();
  ASSERT_TRUE(extended.has_value());
  EXPECT_EQ(gps_msgs::msg::GPSStatus::STATUS_DGPS_FIX, extended->status.status);
}

TEST_F(ClientNode, DoesNotHoldTheExecutor)
{
  start();
  // GPSd is connected but says nothing. A timer sharing the node's executor
  // should still fire at its own rate while the client polls.
  auto ticks = std::make_shared<std::atomic<int>>(0);
  auto tick = [ticks]() {++*ticks;};
  auto probe = node_->create_wall_timer(20ms, tick);
  std::this_thread::sleep_for(1s);
  probe->cancel();

  // 50 at full rate; allow for a loaded machine.
  EXPECT_GE(ticks->load(), 25);
}

TEST_F(ClientNode, KeepsRunningWhenGpsdGoesAway)
{
  start();
  waitForDiscovery();
  ASSERT_TRUE(fake_.send(gpsd_client::test::tpvJson(threeDFix())));
  ASSERT_TRUE(fix_->next().has_value());

  fake_.disconnect();
  // Nothing to crash on while it notices and reconnects, and GPSd sends
  // nothing more, so nothing more is published.
  EXPECT_TRUE(fix_->staysQuiet(1500ms));
  EXPECT_EQ(1u, publishers("fix"));
}

TEST_F(ClientNode, ReconnectsWhenGpsdComesBack)
{
  start();
  waitForDiscovery();
  ASSERT_TRUE(fake_.send(gpsd_client::test::tpvJson(threeDFix())));
  ASSERT_TRUE(fix_->next().has_value());

  // GPSd restarts: the node notices, closes, and reconnects after
  // reconnect_interval (1 s by default), asking it to stream again.
  fake_.disconnect();
  ASSERT_TRUE(fake_.acceptClient(5s)) << "the node never reconnected";
  ASSERT_FALSE(fake_.waitFor("?WATCH=").empty()) << "the node never restarted the stream";
  ASSERT_TRUE(fake_.send(gpsd_client::test::tpvJson(threeDFix(30.0))));
  auto fix = fix_->next();
  ASSERT_TRUE(fix.has_value());
  EXPECT_DOUBLE_EQ(30.0, fix->latitude);
}

TEST_F(ClientNode, RetriesWhenGpsdIsNotUpAtStart)
{
  // Nothing is listening when the node starts, so its first connection fails.
  fake_.stopListening();
  create();
  waitForDiscovery();
  std::this_thread::sleep_for(300ms);

  fake_.startListening();
  ASSERT_TRUE(fake_.acceptClient(5s)) << "the node never retried";
  ASSERT_FALSE(fake_.waitFor("?WATCH=").empty());
  ASSERT_TRUE(fake_.send(gpsd_client::test::tpvJson(threeDFix())));
  EXPECT_TRUE(fix_->next().has_value());
}

TEST_F(ClientNode, ZeroReconnectIntervalDoesNotReconnect)
{
  start({rclcpp::Parameter("reconnect_interval", 0.0)});
  waitForDiscovery();
  fake_.disconnect();
  EXPECT_FALSE(fake_.acceptClient(2500ms)) << "the node reconnected anyway";
}

TEST_F(ClientNode, NegativeReconnectIntervalDoesNotReconnect)
{
  // "0 or less" disables reconnecting, not just 0.
  start({rclcpp::Parameter("reconnect_interval", -1.0)});
  waitForDiscovery();
  fake_.disconnect();
  EXPECT_FALSE(fake_.acceptClient(2500ms)) << "the node reconnected anyway";
}

TEST_F(ClientNode, NonFiniteOrOverflowingReconnectIntervalDoesNotTightLoop)
{
  // +inf and huge values would overflow steady_clock::duration (int64_t ns)
  // and wrap next_retry_ into the past if not validated.
  start({rclcpp::Parameter("reconnect_interval", std::numeric_limits<double>::infinity())});
  waitForDiscovery();
  fake_.disconnect();
  EXPECT_FALSE(fake_.acceptClient(1500ms)) << "the node reconnected on +inf interval";
}

TEST_F(ClientNode, HugeFiniteReconnectIntervalIsClampedWithoutOverflow)
{
  start({rclcpp::Parameter("reconnect_interval", 1e20)});
  waitForDiscovery();
  fake_.disconnect();
  EXPECT_FALSE(fake_.acceptClient(1500ms)) << "the node wrapped next_retry_ and reconnected";
}

TEST_F(ClientNode, ConnectsToTheHostItIsGiven)
{
  /* The fake GPSd listens on 127.0.0.1 only. The default host, localhost,
   * reaches it too, so only a host it cannot reach shows the parameter is
   * read. 127.0.0.2 is loopback as well, so the attempt is refused at once
   * rather than timing out. The node retries every reconnect_interval, which
   * the wait below spans twice over.
   */
  create({rclcpp::Parameter("host", "127.0.0.2")});
  EXPECT_FALSE(fake_.acceptClient(2500ms)) << "the node ignored host and reached 127.0.0.1";
}

TEST_F(ClientNode, ReconnectIntervalSpacesAttempts)
{
  start({rclcpp::Parameter("reconnect_interval", 2.0)});
  waitForDiscovery();
  ASSERT_TRUE(fake_.send(gpsd_client::test::tpvJson(threeDFix())));
  ASSERT_TRUE(fix_->next().has_value());

  fake_.disconnect();
  EXPECT_FALSE(fake_.acceptClient(1000ms)) << "reconnected well inside the 2 s interval";
  EXPECT_TRUE(fake_.acceptClient(5s)) << "never reconnected";
}

namespace
{

/// The managed node, driven through its lifecycle services as a lifecycle
/// manager would.
class LifecycleNode : public NodeTest<gpsd_client::GPSDClientLifecycleComponent>
{
protected:
  void SetUp() override
  {
    startWith({});
  }

  void startWith(const std::vector<rclcpp::Parameter> & parameters)
  {
    create(parameters);
    change_state_ = listener_->create_client<lifecycle_msgs::srv::ChangeState>(
      ns_ + "/gpsd_client/change_state");
    ASSERT_TRUE(change_state_->wait_for_service(5s));
  }

  uint8_t state()
  {
    return node_->get_current_state().id();
  }

  /// Configure and activate, and wait for the stream to start.
  void activate()
  {
    ASSERT_TRUE(transition(Transition::TRANSITION_CONFIGURE));
    ASSERT_TRUE(fake_.acceptClient()) << "configure did not connect";
    ASSERT_TRUE(transition(Transition::TRANSITION_ACTIVATE));
    ASSERT_FALSE(fake_.waitFor("?WATCH=").empty()) << "activate did not start the stream";
  }

  void TearDown() override
  {
    change_state_.reset();
    NodeTest::TearDown();
  }

  bool transition(uint8_t id)
  {
    auto request = std::make_shared<lifecycle_msgs::srv::ChangeState::Request>();
    request->transition.id = id;
    auto future = change_state_->async_send_request(request);
    if (future.wait_for(10s) != std::future_status::ready) {
      return false;
    }
    return future.get()->success;
  }

  rclcpp::Client<lifecycle_msgs::srv::ChangeState>::SharedPtr change_state_;
};

}  // namespace

TEST_F(LifecycleNode, ConnectsOnConfigureAndStreamsOnlyWhileActive)
{
  ASSERT_TRUE(transition(Transition::TRANSITION_CONFIGURE));
  ASSERT_TRUE(fake_.acceptClient()) << "configure did not connect";
  EXPECT_EQ("", fake_.waitFor("?WATCH=", 500ms)) << "configure alone started the stream";

  ASSERT_TRUE(transition(Transition::TRANSITION_ACTIVATE));
  const std::string watch = fake_.waitFor("?WATCH=");
  EXPECT_NE(watch.find("\"enable\":true"), std::string::npos) << watch;
  waitForDiscovery();
  ASSERT_TRUE(fake_.send(gpsd_client::test::tpvJson(threeDFix())));
  EXPECT_TRUE(fix_->next().has_value());

  ASSERT_TRUE(transition(Transition::TRANSITION_DEACTIVATE));
  const std::string unwatch = fake_.waitFor("?WATCH=");
  EXPECT_NE(unwatch.find("\"enable\":false"), std::string::npos) << unwatch;
  ASSERT_TRUE(fake_.send(gpsd_client::test::tpvJson(threeDFix())));
  EXPECT_TRUE(fix_->staysQuiet(500ms));

  // Reactivating resumes on the same connection.
  ASSERT_TRUE(transition(Transition::TRANSITION_ACTIVATE));
  EXPECT_NE(fake_.waitFor("?WATCH=").find("\"enable\":true"), std::string::npos);
  ASSERT_TRUE(fake_.send(gpsd_client::test::tpvJson(threeDFix(29.5))));
  auto fix = fix_->next();
  ASSERT_TRUE(fix.has_value());
  EXPECT_DOUBLE_EQ(29.5, fix->latitude);
}

TEST_F(LifecycleNode, ReconnectsWhileActive)
{
  ASSERT_TRUE(transition(Transition::TRANSITION_CONFIGURE));
  ASSERT_TRUE(fake_.acceptClient());
  ASSERT_TRUE(transition(Transition::TRANSITION_ACTIVATE));
  ASSERT_FALSE(fake_.waitFor("?WATCH=").empty());

  fake_.disconnect();
  ASSERT_TRUE(fake_.acceptClient(5s)) << "the active node never reconnected";
  ASSERT_FALSE(fake_.waitFor("?WATCH=").empty());
  ASSERT_TRUE(fake_.send(gpsd_client::test::tpvJson(threeDFix())));
  EXPECT_TRUE(fix_->next().has_value());
}

TEST_F(LifecycleNode, RetriesOnlyOnceActivatedAgain)
{
  ASSERT_TRUE(transition(Transition::TRANSITION_CONFIGURE));
  ASSERT_TRUE(fake_.acceptClient());
  ASSERT_TRUE(transition(Transition::TRANSITION_ACTIVATE));
  ASSERT_FALSE(fake_.waitFor("?WATCH=").empty());
  ASSERT_TRUE(transition(Transition::TRANSITION_DEACTIVATE));

  // An inactive node does not poll, so it neither notices nor retries.
  fake_.disconnect();
  EXPECT_FALSE(fake_.acceptClient(2500ms)) << "the inactive node reconnected";

  // Activating finds the link gone and reconnects rather than failing.
  ASSERT_TRUE(transition(Transition::TRANSITION_ACTIVATE));
  ASSERT_TRUE(fake_.acceptClient(5s)) << "activation never reconnected";
  ASSERT_FALSE(fake_.waitFor("?WATCH=").empty());
  ASSERT_TRUE(fake_.send(gpsd_client::test::tpvJson(threeDFix())));
  EXPECT_TRUE(fix_->next().has_value());
}

TEST_F(LifecycleNode, CleanupClosesTheConnection)
{
  ASSERT_TRUE(transition(Transition::TRANSITION_CONFIGURE));
  ASSERT_TRUE(fake_.acceptClient());
  ASSERT_TRUE(transition(Transition::TRANSITION_CLEANUP));
  EXPECT_TRUE(fake_.waitForClose());
}

TEST_F(LifecycleNode, ConfiguresAgainAfterCleanup)
{
  /* Parameters are declared in the constructor and host_ and port_ are only
   * rewritten while the connection is closed, precisely so that this works;
   * see GPSDClientBase::doConfigure().
   */
  activate();
  waitForDiscovery();
  ASSERT_TRUE(fake_.send(gpsd_client::test::tpvJson(threeDFix())));
  ASSERT_TRUE(fix_->next().has_value());
  ASSERT_TRUE(extended_fix_->next().has_value());

  ASSERT_TRUE(transition(Transition::TRANSITION_DEACTIVATE));
  ASSERT_TRUE(transition(Transition::TRANSITION_CLEANUP));
  ASSERT_TRUE(fake_.waitForClose());
  fake_.disconnect();
  waitForPublishersGone();

  activate();
  waitForDiscovery();
  ASSERT_TRUE(fake_.send(gpsd_client::test::tpvJson(threeDFix(31.0))));
  auto fix = fix_->next();
  ASSERT_TRUE(fix.has_value()) << "the reconfigured node published nothing";
  EXPECT_DOUBLE_EQ(31.0, fix->latitude);
  auto extended_fix = extended_fix_->next();
  ASSERT_TRUE(extended_fix.has_value());
  EXPECT_DOUBLE_EQ(31.0, extended_fix->latitude);
}

TEST_F(LifecycleNode, ConfigureReadsParametersChangedSinceTheLastOne)
{
  // Parameters are read on every configure, not once at construction, so a
  // cleanup and configure picks up new values, opt-in topics included.
  activate();
  waitForDiscovery();
  ASSERT_TRUE(fake_.send(gpsd_client::test::tpvJson(threeDFix())));
  auto before = fix_->next();
  ASSERT_TRUE(before.has_value());
  EXPECT_EQ("gps", before->header.frame_id);
  EXPECT_EQ(0u, publishers("gpsd_json"));

  ASSERT_TRUE(transition(Transition::TRANSITION_DEACTIVATE));
  ASSERT_TRUE(transition(Transition::TRANSITION_CLEANUP));
  ASSERT_TRUE(fake_.waitForClose());
  fake_.disconnect();
  waitForPublishersGone();

  ASSERT_TRUE(node_->set_parameter(rclcpp::Parameter("frame_id", "antenna")).successful);
  ASSERT_TRUE(node_->set_parameter(rclcpp::Parameter("publish_gpsd_json", true)).successful);

  activate();
  waitForDiscovery(false, true);
  ASSERT_TRUE(fake_.send(gpsd_client::test::tpvJson(threeDFix(31.0))));
  auto after = fix_->next();
  ASSERT_TRUE(after.has_value());
  EXPECT_DOUBLE_EQ(31.0, after->latitude);
  EXPECT_EQ("antenna", after->header.frame_id);
  auto json = json_->next();
  ASSERT_TRUE(json.has_value()) << "gpsd_json was not enabled by the new configure";
  EXPECT_EQ("antenna", json->header.frame_id);
}

TEST_F(LifecycleNode, ShutdownFromActiveClosesTheConnection)
{
  activate();
  ASSERT_TRUE(transition(Transition::TRANSITION_ACTIVE_SHUTDOWN));
  EXPECT_TRUE(fake_.waitForClose());
  EXPECT_EQ(lifecycle_msgs::msg::State::PRIMARY_STATE_FINALIZED, state());
}

TEST_F(LifecycleNode, DestroyingAnActiveNodeClosesTheConnection)
{
  // As unloading the component from a container does.
  activate();
  node_spinner_.reset();
  change_state_.reset();
  node_.reset();
  EXPECT_TRUE(fake_.waitForClose());
}

/// A managed node that does not reconnect on its own.
class LifecycleNodeWithoutReconnecting : public LifecycleNode
{
protected:
  void SetUp() override
  {
    startWith({rclcpp::Parameter("reconnect_interval", 0.0)});
  }
};

TEST_F(LifecycleNodeWithoutReconnecting, ActivateFailsOnceGpsdIsGoneAndCleanupRecovers)
{
  activate();
  fake_.disconnect();
  // Give the 10 Hz poll time to notice; with reconnecting off it closes for good.
  std::this_thread::sleep_for(1s);
  EXPECT_FALSE(fake_.acceptClient(500ms)) << "the node reconnected anyway";

  ASSERT_TRUE(transition(Transition::TRANSITION_DEACTIVATE));
  EXPECT_FALSE(transition(Transition::TRANSITION_ACTIVATE))
    << "activated with no connection and nothing to retry it";
  EXPECT_EQ(lifecycle_msgs::msg::State::PRIMARY_STATE_INACTIVE, state());

  // A failed activation leaves the publishers off, not half-enabled.
  waitForDiscovery();
  EXPECT_TRUE(fix_->staysQuiet(500ms));

  ASSERT_TRUE(transition(Transition::TRANSITION_CLEANUP));
  waitForPublishersGone();
  activate();
  waitForDiscovery();
  ASSERT_TRUE(fake_.send(gpsd_client::test::tpvJson(threeDFix())));
  EXPECT_TRUE(fix_->next().has_value()) << "cleanup and configure did not recover the node";
}

TEST_F(ClientNode, ShippedConfigMatchesTheDeclaredParameters)
{
  /* gpsd_client-launch.py passes config/gpsd_client.yaml to the node. Every
   * value is read with get_parameter_or(), so a key the node does not declare
   * -- a typo, or one left behind by a rename -- is dropped without a word and
   * the node quietly runs on its default.
   */
  const rclcpp::ParameterMap map = rclcpp::parameter_map_from_yaml_file(GPSD_CLIENT_CONFIG);
  const auto entry = map.find("/gpsd_client");
  ASSERT_NE(map.end(), entry) << "no /gpsd_client section in " << GPSD_CLIENT_CONFIG;
  const std::vector<rclcpp::Parameter> & shipped = entry->second;

  start(shipped);

  std::set<std::string> shipped_names;
  for (const rclcpp::Parameter & parameter : shipped) {
    SCOPED_TRACE(parameter.get_name());
    shipped_names.insert(parameter.get_name());
    ASSERT_TRUE(node_->has_parameter(parameter.get_name()))
      << "the file sets a parameter the node does not declare";
    // Also catches a value of the wrong type, such as 10.0 for an integer.
    EXPECT_EQ(parameter, node_->get_parameter(parameter.get_name()));
  }

  // And the other way round: everything the node declares is in the file,
  // except what only makes sense per installation, and rclcpp's own.
  const std::set<std::string> not_shipped = {"host", "port"};
  for (const std::string & name : node_->list_parameters({}, 0).names) {
    if (name == "use_sim_time" || name == "start_type_description_service" ||
      name.rfind("qos_overrides.", 0) == 0)
    {
      continue;
    }
    if (not_shipped.count(name) == 0) {
      EXPECT_EQ(1u, shipped_names.count(name)) << name << " is declared but not in the file";
    }
  }
}

TEST_F(ClientNode, PreservesSkyviewAcrossDopOnlySkyReports)
{
  // Mirrors a u-blox receiver in UBX mode where GPSd emits a full SKY (from
  // UBX-NAV-SAT), followed by a DOP-only SKY without "satellites" or "nSat"
  // (from UBX-NAV-DOP), followed by TPV in the same epoch.
  start();
  waitForDiscovery();

  const std::vector<gpsd_client::test::Satellite> satellites = {
    {5, 58.0, 185.0, 29.0, true},
    {13, 64.0, 245.0, 24.0, true},
    {20, 6.0, 159.0, 15.0, false},
  };
  const std::string full_sky = gpsd_client::test::skyJson(satellites);
  const std::string dop_only_sky =
    "{\"class\":\"SKY\",\"device\":\"/dev/ttyS0\","
    "\"gdop\":2.15,\"hdop\":0.85,\"pdop\":1.80,\"vdop\":1.59,\"tdop\":1.17}";
  const std::string tpv = gpsd_client::test::tpvJson(threeDFix(29.55));

  ASSERT_TRUE(fake_.send(full_sky + "\r\n" + dop_only_sky + "\r\n" + tpv + "\r\n"));

  std::optional<GPSFix> extended_fix;
  while ((extended_fix = extended_fix_->next())) {
    if (extended_fix->latitude == 29.55) {
      break;
    }
  }
  ASSERT_TRUE(extended_fix.has_value()) << "no extended_fix published for TPV after DOP-only SKY";
  EXPECT_EQ(3u, extended_fix->status.satellites_visible);
  EXPECT_EQ(2u, extended_fix->status.satellites_used);
  ASSERT_EQ(3u, extended_fix->status.satellite_visible_prn.size());
  EXPECT_EQ(5, extended_fix->status.satellite_visible_prn[0]);
  EXPECT_EQ(13, extended_fix->status.satellite_visible_prn[1]);
  EXPECT_EQ(20, extended_fix->status.satellite_visible_prn[2]);
  ASSERT_EQ(2u, extended_fix->status.satellite_used_prn.size());
  EXPECT_DOUBLE_EQ(0.85, extended_fix->hdop);
  EXPECT_DOUBLE_EQ(1.80, extended_fix->pdop);

  // A subsequent TPV without SKY keeps the cached satellite list.
  ASSERT_TRUE(fake_.send(gpsd_client::test::tpvJson(threeDFix(29.56))));
  while ((extended_fix = extended_fix_->next())) {
    if (extended_fix->latitude == 29.56) {
      break;
    }
  }
  ASSERT_TRUE(extended_fix.has_value());
  EXPECT_EQ(3u, extended_fix->status.satellites_visible);
  EXPECT_EQ(2u, extended_fix->status.satellites_used);

  // An explicit SKY with zero satellites (SATELLITE_SET, nSat: 0) clears it.
  const std::string clear_batch =
    gpsd_client::test::skyJson({}) + "\r\n" + gpsd_client::test::tpvJson(threeDFix(29.57)) +
    "\r\n";
  ASSERT_TRUE(fake_.send(clear_batch));
  while ((extended_fix = extended_fix_->next())) {
    if (extended_fix->latitude == 29.57) {
      break;
    }
  }
  ASSERT_TRUE(extended_fix.has_value());
  EXPECT_EQ(0u, extended_fix->status.satellites_visible);
  EXPECT_EQ(0u, extended_fix->status.satellites_used);
  EXPECT_TRUE(extended_fix->status.satellite_visible_prn.empty());
}

#if GPSD_API_MAJOR_VERSION >= 11
TEST_F(ClientNode, ClearsSkyviewOnZeroSatelliteSkyWithoutArray)
{
  // GPSd 3.22+ reports zero satellites as "nSat":0 with no "satellites"
  // array, and from 3.27 a DOP-only SKY can carry "uSat". The first must
  // clear the cached list; the second must not. libgps before 3.22 rejects
  // both keys, hence the guard.
  start();
  waitForDiscovery();

  const std::vector<gpsd_client::test::Satellite> satellites = {
    {5, 58.0, 185.0, 29.0, true},
    {13, 64.0, 245.0, 24.0, true},
    {20, 6.0, 159.0, 15.0, false},
  };
  const std::string dop_only_sky_with_usat =
    "{\"class\":\"SKY\",\"device\":\"/dev/ttyS0\","
    "\"hdop\":0.85,\"pdop\":1.80,\"uSat\":2}";
  const std::string sky_batch =
    gpsd_client::test::skyJson(satellites) + "\r\n" + dop_only_sky_with_usat + "\r\n" +
    gpsd_client::test::tpvJson(threeDFix(29.55)) + "\r\n";
  ASSERT_TRUE(fake_.send(sky_batch));

  std::optional<GPSFix> extended_fix;
  while ((extended_fix = extended_fix_->next())) {
    if (extended_fix->latitude == 29.55) {
      break;
    }
  }
  ASSERT_TRUE(extended_fix.has_value());
  EXPECT_EQ(3u, extended_fix->status.satellites_visible);
  EXPECT_EQ(2u, extended_fix->status.satellites_used);

  const std::string zero_satellite_sky =
    "{\"class\":\"SKY\",\"device\":\"/dev/ttyS0\",\"hdop\":0.85,\"nSat\":0,\"uSat\":0}";
  const std::string clear_batch =
    zero_satellite_sky + "\r\n" + gpsd_client::test::tpvJson(threeDFix(29.56)) + "\r\n";
  ASSERT_TRUE(fake_.send(clear_batch));
  while ((extended_fix = extended_fix_->next())) {
    if (extended_fix->latitude == 29.56) {
      break;
    }
  }
  ASSERT_TRUE(extended_fix.has_value());
  EXPECT_EQ(0u, extended_fix->status.satellites_visible);
  EXPECT_EQ(0u, extended_fix->status.satellites_used);
  EXPECT_TRUE(extended_fix->status.satellite_visible_prn.empty());
}
#endif

TEST_F(ClientNode, DestroyingTheNodeClosesTheConnection)
{
  start();
  node_spinner_.reset();
  node_.reset();
  EXPECT_TRUE(fake_.waitForClose());
}

int main(int argc, char ** argv)
{
  testing::InitGoogleTest(&argc, argv);
  rclcpp::init(argc, argv);
  const int result = RUN_ALL_TESTS();
  rclcpp::shutdown();
  return result;
}
