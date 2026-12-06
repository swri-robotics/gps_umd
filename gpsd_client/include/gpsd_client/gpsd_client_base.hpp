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

#ifndef GPSD_CLIENT__GPSD_CLIENT_BASE_HPP_
#define GPSD_CLIENT__GPSD_CLIENT_BASE_HPP_

#include <algorithm>
#include <array>
#include <chrono>
#include <cmath>
#include <cstdint>
#include <cstdlib>
#include <memory>
#include <optional>
#include <string>
#include <string_view>
#include <type_traits>
#include <utility>

#include <rclcpp/rclcpp.hpp>
#include <gps_msgs/msg/gps_fix.hpp>
#include <gps_msgs/msg/gnss_fix.hpp>
#include <gps_msgs/msg/gnss_status.hpp>
#include <gps_msgs/msg/gpsd_json.hpp>
#include <sensor_msgs/msg/nav_sat_fix.hpp>

#include <gpsd_client/gps.hpp>
#include <gpsd_client/gpsd_parser_factory.hpp>
#include <gpsd_client/gpsd_raw_message.hpp>

namespace gpsd_client
{
/* Which fix messages are published by default: GNSSFix and GNSSStatus on
 * Rolling, and GPSFix on every released distro, so a release never changes
 * what an existing system receives. CMakeLists.txt sets this from ROS_DISTRO
 * at build time.
 */
#ifndef GPSD_CLIENT_PUBLISH_GNSS_DEFAULT
#define GPSD_CLIENT_PUBLISH_GNSS_DEFAULT 0
#endif
/// Default for publish_gnss: true on Rolling.
inline constexpr bool kPublishGnssByDefault = GPSD_CLIENT_PUBLISH_GNSS_DEFAULT != 0;
/// Default for publish_extended_fix: true everywhere but Rolling.
inline constexpr bool kPublishExtendedFixByDefault = !kPublishGnssByDefault;

/// The highest publish_rate, in Hz, the timer can run at: its period is a
/// whole number of milliseconds.
constexpr int kMaxPublishRate = 1000;

/// Largest reconnect_interval accepted, in seconds, kept well below
/// steady_clock::duration::max() so duration_cast cannot overflow int64_t.
constexpr double kMaxReconnectInterval = 1e9;

/// The publish_rate the node runs at when @p requested is asked for: at least
/// 1 Hz and at most kMaxPublishRate.
inline int clampPublishRate(int requested)
{
  return std::clamp(requested, 1, kMaxPublishRate);
}

/* The publisher type NodeT hands back: rclcpp::Publisher from a plain node,
 * rclcpp_lifecycle::LifecyclePublisher from a lifecycle one.
 *
 * The two cannot be stored in one common pointer. LifecyclePublisher does
 * derive from rclcpp::Publisher, but rclcpp::Publisher::publish() is not
 * virtual -- LifecyclePublisher merely hides it -- so publishing through a
 * base pointer would skip the check that silences a deactivated publisher.
 */
template<typename NodeT, typename MsgT>
using PublisherPtr =
  decltype(std::declval<NodeT &>().template create_publisher<MsgT>(
    std::declval<const std::string &>(), std::declval<const rclcpp::QoS &>()));

/* Everything gpsd_client does, minus the question of when it does it.
 *
 * The work is split along the seam libgps already has -- gps_open() to
 * connect, gps_stream() to start and stop the flow of reports -- so that both
 * node types can drive it. GPSDClientComponent runs the whole sequence from
 * its constructor; GPSDClientLifecycleComponent spreads it across the managed
 * transitions. See doConfigure() and doActivate().
 *
 * The do* names are deliberate: configure(), activate(), deactivate() and
 * cleanup() are all methods on rclcpp_lifecycle::LifecycleNode that trigger
 * state transitions, and declaring those names here would hide them from
 * anything holding a derived pointer.
 */
template<typename NodeT>
class GPSDClientBase : public NodeT
{
public:
  explicit GPSDClientBase(const rclcpp::NodeOptions & options)
  : NodeT("gpsd_client", options),
    use_gps_time_(true),
    check_fix_by_variance_(false),
    override_augmentation_source_(false),
    publish_gpsd_raw_(false),
    publish_gpsd_json_(false),
    publish_extended_fix_(kPublishExtendedFixByDefault),
    publish_gnss_(kPublishGnssByDefault),
    frame_id_("gps"),
    publish_rate_(10)
  {
    /* Declared here rather than in doConfigure() because a lifecycle node can
     * be configured more than once -- cleanup() returns it to unconfigured --
     * and a second declare_parameter() of the same name throws. Parameters
     * exist for as long as the node does; only their values are read at
     * configure time.
     */
    this->declare_parameter("use_gps_time", rclcpp::PARAMETER_BOOL);
    this->declare_parameter("check_fix_by_variance", rclcpp::PARAMETER_BOOL);
    this->declare_parameter("override_augmentation_source", rclcpp::PARAMETER_BOOL);
    this->declare_parameter("publish_gpsd_raw", rclcpp::PARAMETER_BOOL);
    this->declare_parameter("publish_gpsd_json", rclcpp::PARAMETER_BOOL);
    this->declare_parameter("publish_extended_fix", rclcpp::PARAMETER_BOOL);
    this->declare_parameter("publish_gnss", rclcpp::PARAMETER_BOOL);
    this->declare_parameter("frame_id", rclcpp::PARAMETER_STRING);
    this->declare_parameter("publish_rate", rclcpp::PARAMETER_INTEGER);
    this->declare_parameter("uncertainty_to_sigma", rclcpp::PARAMETER_DOUBLE);
    this->declare_parameter("legacy_fix_semantics", rclcpp::PARAMETER_BOOL);
    this->declare_parameter("reconnect_interval", rclcpp::PARAMETER_DOUBLE);
    this->declare_parameter("host", rclcpp::PARAMETER_STRING);
    this->declare_parameter("port", rclcpp::PARAMETER_INTEGER);
  }

  /* libgps allocates a private buffer in gps_open() and frees it in
   * gps_close(). Skipping the close leaks that buffer and the socket every
   * time a container unloads this component.
   */
  ~GPSDClientBase() override
  {
    doDeactivate();
    doCleanup();
  }

protected:
  /// Read the parameters, build the parsers and publishers, connect to GPSd.
  bool doConfigure()
  {
    this->get_parameter_or("use_gps_time", use_gps_time_, use_gps_time_);
    this->get_parameter_or("check_fix_by_variance", check_fix_by_variance_, check_fix_by_variance_);
    this->get_parameter_or(
      "override_augmentation_source", override_augmentation_source_,
      override_augmentation_source_);
    this->get_parameter_or("publish_gpsd_raw", publish_gpsd_raw_, publish_gpsd_raw_);
    this->get_parameter_or("publish_gpsd_json", publish_gpsd_json_, publish_gpsd_json_);
    this->get_parameter_or("publish_extended_fix", publish_extended_fix_, publish_extended_fix_);
    this->get_parameter_or("publish_gnss", publish_gnss_, publish_gnss_);
    this->get_parameter_or("frame_id", frame_id_, frame_id_);
    this->get_parameter_or("publish_rate", publish_rate_, publish_rate_);
    this->get_parameter_or("uncertainty_to_sigma", uncertainty_to_sigma_, uncertainty_to_sigma_);
    this->get_parameter_or("legacy_fix_semantics", legacy_fix_semantics_, legacy_fix_semantics_);
    this->get_parameter_or("reconnect_interval", reconnect_interval_, reconnect_interval_);

    if (!std::isfinite(uncertainty_to_sigma_) || uncertainty_to_sigma_ <= 0.0) {
      RCLCPP_WARN(
        this->get_logger(), "Invalid uncertainty_to_sigma %f; using %.2f",
        uncertainty_to_sigma_, kDefaultUncertaintyToSigma);
      uncertainty_to_sigma_ = kDefaultUncertaintyToSigma;
    }

    if (!std::isfinite(reconnect_interval_)) {
      RCLCPP_WARN(
        this->get_logger(),
        "Invalid non-finite reconnect_interval %f; disabling reconnecting",
        reconnect_interval_);
      reconnect_interval_ = 0.0;
    } else if (reconnect_interval_ > kMaxReconnectInterval) {
      RCLCPP_WARN(
        this->get_logger(),
        "reconnect_interval %.1f exceeds maximum; clamping to %.1f s",
        reconnect_interval_, kMaxReconnectInterval);
      reconnect_interval_ = kMaxReconnectInterval;
    }

    if (legacy_fix_semantics_) {
      RCLCPP_WARN(
        this->get_logger(),
        "legacy_fix_semantics is set: fix (NavSatFix) keeps its old position "
        "covariance, GPSd's uncertainties in meters rather than variances, and "
        "extended_fix reports dead-reckoned, simulated and time-only fixes as "
        "STATUS_FIX and puts eph in err rather than err_horz. This option will "
        "be removed in a future release.");
    }

    /* Above kMaxPublishRate, 1000 / publish_rate_ rounds down to a 0 ms
     * period, and the timer would fire as fast as the executor can run it.
     */
    const int requested_rate = publish_rate_;
    publish_rate_ = clampPublishRate(requested_rate);
    if (publish_rate_ != requested_rate) {
      RCLCPP_WARN(
        this->get_logger(), "Invalid publish_rate %d; using %d Hz", requested_rate,
        publish_rate_);
    }

    publish_period_ms_ = std::chrono::milliseconds{static_cast<int>(1000 / publish_rate_)};

    navsatfix_pub_ = this->template create_publisher<sensor_msgs::msg::NavSatFix>("fix", 1);

    /* GPSFix on extended_fix is on its way out: its status merges a
     * multi-band receiver's signals into one entry per satellite, and its
     * units predate REP 103. GNSSFix and GNSSStatus replace it, published by
     * default on Rolling; released distros keep extended_fix by default.
     */
    if (publish_extended_fix_) {
      gps_fix_pub_ = this->template create_publisher<gps_msgs::msg::GPSFix>("extended_fix", 1);
      RCLCPP_WARN(
        this->get_logger(),
        "Publishing extended_fix (gps_msgs/GPSFix), which will be deprecated in a "
        "future release in favor of gnss_fix (gps_msgs/GNSSFix) and gnss_status "
        "(gps_msgs/GNSSStatus). %s",
        publish_gnss_ ?
        "Set publish_extended_fix to false once nothing needs extended_fix." :
        "Set publish_gnss to true to publish those, and publish_extended_fix to "
        "false once nothing needs extended_fix.");
    }
    if (publish_gnss_) {
      gnss_fix_pub_ = this->template create_publisher<gps_msgs::msg::GNSSFix>("gnss_fix", 1);
      gnss_status_pub_ =
        this->template create_publisher<gps_msgs::msg::GNSSStatus>("gnss_status", 1);
    }

    ParserContext context{frame_id_, use_gps_time_, check_fix_by_variance_,
      override_augmentation_source_, uncertainty_to_sigma_, legacy_fix_semantics_};
    parser_ = GpsdParserFactory::create(context);

    /* Both extra topics are opt-in, and neither the publisher nor the
     * parser exists unless asked for. A full gps_data_t is far larger than a
     * GPSFix -- the skyview alone can run to a couple of hundred satellites
     * -- so nothing is serialized or advertised for the majority of users
     * who want only a fix.
     */
    if (publish_gpsd_raw_) {
      raw_parser_ = GpsdParserFactory::createRaw(context);
    }

    if (publish_gpsd_json_) {
      /* Every report GPSd sends, as the JSON line libgps handed back.
       *
       * This carries more than the typed topic can. libgps decodes 17 report
       * classes and drops the rest silently, but gps_read() copies the line
       * into our buffer before gps_unpack() looks at it -- so SUBFRAME
       * arrives here even though gps_data_t::subframe can never hold it.
       */
      gpsd_json_pub_ =
        this->template create_publisher<gps_msgs::msg::GPSDJson>("gpsd_json", 10);
      RCLCPP_INFO(
        this->get_logger(),
        "Publishing raw GPSd JSON reports on gpsd_json");
    }

    if (publish_gpsd_raw_) {
      gpsd_raw_pub_ = this->template create_publisher<GpsdRawMsg>("gpsd_raw", 10);
      RCLCPP_INFO(
        this->get_logger(),
        "Publishing raw GPSd reports on gpsd_raw as %s "
        "(libgps API %d.%d)",
        GPSD_RAW_MESSAGE_NAME, GPSD_API_MAJOR_VERSION,
        GPSD_API_MINOR_VERSION);
    }

    /* These must be members, not locals. gps_open() stores the host and
     * port pointers verbatim in gps_data_t::source (libgps_core.c) and never
     * copies them, so passing a local's c_str() leaves GPSd's own view of
     * where the data came from pointing at freed stack memory as soon as
     * this function returns.
     *
     * Neither may be reassigned after the connection is opened: that would
     * reallocate and dangle the pointers. A lifecycle node may reach
     * here again after a cleanup, but only with the connection closed.
     */
    host_ = "localhost";
    int port = atoi(DEFAULT_GPSD_PORT);
    this->get_parameter_or("host", host_, host_);
    this->get_parameter_or("port", port, port);
    port_ = std::to_string(port);

    if (0 != gps_open(host_.c_str(), port_.c_str(), &gps_data_)) {
      RCLCPP_ERROR(this->get_logger(), "Failed to open GPSd");
      return false;
    }
    gps_opened_ = true;

    RCLCPP_INFO(this->get_logger(), "GPSd opened");
    return true;
  }

  /// Ask GPSd to start streaming and begin polling it.
  bool doActivate()
  {
    if (!gps_opened_) {
      // The connection was lost while the node was inactive.
      if (!reconnecting()) {
        RCLCPP_ERROR(this->get_logger(), "Cannot activate: GPSd is not open");
        return false;
      }
      startPolling();
      retryNow();
      return true;
    }

    if (-1 == gps_stream(&gps_data_, WATCH_ENABLE, nullptr)) {
      if (!reconnecting()) {
        RCLCPP_ERROR(this->get_logger(), "Failed to start the GPSd stream");
        return false;
      }
      // Most likely GPSd went away while the node was inactive.
      startPolling();
      loseConnection();
      retryNow();
      return true;
    }

    startPolling();
    return true;
  }

  /* Start polling without a connection, retrying it every reconnect_interval,
   * for a node that could not reach GPSd when it was configured. Returns false
   * if reconnecting is disabled, when there is nothing to poll.
   */
  bool doActivateDisconnected()
  {
    if (!reconnecting()) {
      return false;
    }
    RCLCPP_WARN(
      this->get_logger(), "GPSd is not reachable at %s:%s; retrying every %.1f s",
      host_.c_str(), port_.c_str(), reconnect_interval_);
    startPolling();
    scheduleRetry();
    return true;
  }

  /// Stop polling and tell GPSd to stop streaming; the connection stays open.
  void doDeactivate()
  {
    active_ = false;
    timer_.reset();
    if (gps_opened_) {
      gps_stream(&gps_data_, WATCH_DISABLE, nullptr);
    }
  }

  /// Drop the publishers and parsers and close the connection.
  void doCleanup()
  {
    if (gps_opened_) {
      gps_close(&gps_data_);
      gps_opened_ = false;
    }
    skyview_cache_ = {};

    gps_fix_pub_.reset();
    gnss_fix_pub_.reset();
    gnss_status_pub_.reset();
    navsatfix_pub_.reset();
    gpsd_raw_pub_.reset();
    gpsd_json_pub_.reset();
    parser_.reset();
    raw_parser_.reset();
  }

  /* One JSON report, stamped when gps_read() returned it.
   *
   * Stamped per report rather than once per cycle: several reports can
   * arrive in one cycle, and the stamp is meant to say when this line was
   * received. Uses the node clock so use_sim_time still applies.
   */
  void publishJson(const char * message, const rclcpp::Time & stamp)
  {
    if (!gpsd_json_pub_ || nullptr == message || '\0' == message[0]) {
      return;
    }
    gps_msgs::msg::GPSDJson msg;
    msg.header.stamp = stamp;
    msg.header.frame_id = frame_id_;
    msg.json = message;
    gpsd_json_pub_->publish(msg);
  }

  void step()
  {
    /* The timer only exists while the node is active, but a lifecycle
     * deactivation can land between a firing and its callback.
     */
    if (!active_ || !parser_) {
      return;
    }
    if (!gps_opened_ && !retryConnection()) {
      return;
    }

    /* Drains every queued report. fix and extended_fix act on the latest
     * state once per cycle, while gpsd_json and gpsd_raw publish per report:
     * a later TPV/GST/DEVICES report in the same batch clears union bits in
     * gps_data_.set and overwrites union arms, so publishing gpsd_raw after
     * the loop would silently drop earlier union reports (RAW, OSC, VERSION,
     * ERROR).
     *
     * Never waits for a report: the timer is already the poll, and this runs
     * on the executor's thread, so a blocking wait would hold up every other
     * callback the executor serves -- all the other components in a
     * container, for one -- for as long as GPSd stays quiet.
     */
    bool have_report = false;
    rclcpp::Time last_report_time;
    while (gps_waiting(&gps_data_, 0)) {
      message_[0] = '\0';
      const int status = gps_read(&gps_data_, message_, static_cast<int>(sizeof(message_)));
      if (status < 0 && message_[0] == '\0') {
        // libgps returns -1 when GPSd closes the connection, as it does when
        // it exits or restarts, and 0 when there is simply nothing to read.
        loseConnection();
        return;
      }
      if (status < 0) {
        /* A complete report that libgps could not decode: a class it has no
         * decoder for (SUBFRAME), or one its JSON reader rejects. From GPSd
         * 3.28 (API 17) gps_read() passes gps_unpack()'s -1 back for these;
         * older libgps returned the line length. Either way the connection is
         * fine -- libgps copies the line into message_ only once it has a
         * complete one, after every disconnect path -- so carry on exactly as
         * older libgps did. The report still reaches gpsd_json, which exists
         * for what libgps cannot decode.
         */
        RCLCPP_DEBUG_THROTTLE(
          this->get_logger(), *this->get_clock(), 5000,
          "libgps could not decode a GPSd report; continuing, it is still on gpsd_json");
      }
      if (status == 0) {
        break;
      }
      have_report = true;
      last_report_time = this->get_clock()->now();
      publishJson(message_, last_report_time);
      /* check_fix_by_variance does not gate gpsd_raw: that filter hides GPSd's
       * stale-fix behaviour from NavSatFix consumers, and applying it here
       * would make "raw" a filtered topic.
       */
      if (gpsd_raw_pub_ && parser_->isOnline(gps_data_)) {
        RCLCPP_DEBUG(this->get_logger(), "Publishing raw GPSd report...");
        gpsd_raw_pub_->publish(raw_parser_->parseRaw(gps_data_, last_report_time));
      }
      updateSkyviewCache();
    }

    if (!have_report || !parser_->isOnline(gps_data_)) {
      return;
    }

    const rclcpp::Time & now = last_report_time;

    if (gps_fix_pub_) {
      RCLCPP_DEBUG(this->get_logger(), "Publishing gps fix...");
      gps_fix_pub_->publish(parser_->parseGpsFix(gps_data_, now));
    }

    if (gnss_fix_pub_) {
      RCLCPP_DEBUG(this->get_logger(), "Publishing gnss fix and status...");
      gps_msgs::msg::GNSSFix gnss_fix = parser_->parseGnssFix(gps_data_, now);
      gnss_status_pub_->publish(gnss_fix.status);
      gnss_fix_pub_->publish(gnss_fix);
    }

    std::optional<sensor_msgs::msg::NavSatFix> navsat_fix = parser_->parseNavSatFix(gps_data_, now);
    if (navsat_fix.has_value()) {
      RCLCPP_DEBUG(this->get_logger(), "Publishing navsatfix...");
      navsatfix_pub_->publish(*navsat_fix);
    } else {
      RCLCPP_DEBUG_THROTTLE(
        this->get_logger(),
        *this->get_clock(),
        1000,
        "GPS status was reported as OK, but variance was invalid");
    }
  }

private:
  bool reconnecting() const
  {
    return std::isfinite(reconnect_interval_) && reconnect_interval_ > 0.0;
  }

  void startPolling()
  {
    active_ = true;
    timer_ = this->create_wall_timer(
      publish_period_ms_,
      std::bind(&GPSDClientBase::step, this));
  }

  void scheduleRetry()
  {
    next_retry_ = std::chrono::steady_clock::now() +
      std::chrono::duration_cast<std::chrono::steady_clock::duration>(
      std::chrono::duration<double>(reconnect_interval_));
  }

  void retryNow()
  {
    next_retry_ = std::chrono::steady_clock::now();
    retryConnection();
  }

  /* GPSd went away -- it exited or restarted -- so close the connection and,
   * if reconnecting is enabled, retry it from step() every
   * reconnect_interval. host_ and port_ are reused unchanged, so the pointers
   * gps_open() keeps into them stay valid; see doConfigure().
   */
  void loseConnection()
  {
    gps_close(&gps_data_);
    gps_opened_ = false;
    skyview_cache_ = {};
    if (reconnecting()) {
      RCLCPP_WARN(
        this->get_logger(), "Lost the connection to GPSd at %s:%s; retrying every %.1f s",
        host_.c_str(), port_.c_str(), reconnect_interval_);
      scheduleRetry();
    } else {
      RCLCPP_ERROR(
        this->get_logger(), "Lost the connection to GPSd at %s:%s; reconnect_interval is "
        "not positive, so not retrying", host_.c_str(), port_.c_str());
    }
  }

  /* Reopen the connection and restart the stream, at most once per
   * reconnect_interval. Returns true once connected.
   *
   * gps_open() connects over TCP on the executor's thread. Refused connections
   * -- GPSd not running on a reachable host -- fail at once, but a host that
   * does not answer at all can hold the executor for the system's connect
   * timeout on each attempt.
   */
  bool retryConnection()
  {
    if (!reconnecting() || std::chrono::steady_clock::now() < next_retry_) {
      return false;
    }
    scheduleRetry();
    if (0 != gps_open(host_.c_str(), port_.c_str(), &gps_data_)) {
      RCLCPP_WARN_THROTTLE(
        this->get_logger(), *this->get_clock(), 30000,
        "GPSd is still not reachable at %s:%s", host_.c_str(), port_.c_str());
      return false;
    }
    gps_opened_ = true;
    if (-1 == gps_stream(&gps_data_, WATCH_ENABLE, nullptr)) {
      gps_close(&gps_data_);
      gps_opened_ = false;
      return false;
    }
    RCLCPP_INFO(
      this->get_logger(), "Reconnected to GPSd at %s:%s", host_.c_str(), port_.c_str());
    return true;
  }

  /* Keep the most recent SATELLITE_SET satellite data across DOP-only SKY reports.
   *
   * Some receivers (e.g. u-blox in UBX mode emitting UBX-NAV-SAT followed by
   * UBX-NAV-DOP) cause GPSd to send a full SKY report and then a DOP-only SKY
   * report (with no "satellites" / "nSat") in the same epoch. libgps zeroes
   * gps_data_t::skyview, satellites_visible, and satellites_used on every SKY
   * object even when nSat is absent, which would wipe the satellite list before
   * extended_fix is published.
   *
   * SATELLITE_SET alone cannot tell the two kinds of SKY apart: libgps only
   * clears it for a DOP-only SKY from GPSd 3.24 (upstream 683f4165, mid-API
   * 13); older libgps sets it on every SKY, DOP-only or not. So the raw JSON
   * line decides. A SKY that carries satellites names "nSat" (GPSd 3.22+,
   * which reports zero satellites as "nSat":0 with no array) or "satellites"
   * (every version); a DOP-only SKY has neither. A SKY that does carry
   * satellites replaces the cache, so an explicit zero still clears it. With
   * GPSd 3.20/3.21, which send neither key for zero satellites, that case
   * looks DOP-only and the last list is kept.
   */
  static bool reportCarriesSatellites(const char * message)
  {
    const std::string_view line(message);
    return line.find("\"nSat\"") != std::string_view::npos ||
           line.find("\"satellites\"") != std::string_view::npos;
  }

  void updateSkyviewCache()
  {
    if ((gps_data_.set & SATELLITE_SET) != 0 && reportCarriesSatellites(message_)) {
      // int64_t: satellites_visible is int through API 16, unsigned from 17.
      const auto visible =
        std::clamp<std::int64_t>(gps_data_.satellites_visible, 0, MAXCHANNELS);
      std::copy_n(gps_data_.skyview, visible, skyview_cache_.skyview.begin());
      skyview_cache_.satellites_visible = gps_data_.satellites_visible;
      skyview_cache_.satellites_used = gps_data_.satellites_used;
      skyview_cache_.valid = true;
    } else {
      const bool skyview_wiped =
        skyview_cache_.valid &&
        gps_data_.satellites_visible == 0 &&
        skyview_cache_.satellites_visible > 0;
      if (skyview_wiped) {
        const auto visible =
          std::clamp<std::int64_t>(skyview_cache_.satellites_visible, 0, MAXCHANNELS);
        std::copy_n(skyview_cache_.skyview.begin(), visible, gps_data_.skyview);
        gps_data_.satellites_visible = skyview_cache_.satellites_visible;
        gps_data_.satellites_used = skyview_cache_.satellites_used;
      }
    }
  }

  using SatelliteT = std::remove_reference_t<decltype(std::declval<gps_data_t>().skyview[0])>;
  struct SkyviewCache
  {
    std::array<SatelliteT, MAXCHANNELS> skyview{};
    // The libgps member's own type (int through API 16, unsigned from 17), so
    // copying it back into gps_data_t never converts.
    decltype(gps_data_t::satellites_visible) satellites_visible{0};
    int satellites_used{0};
    bool valid{false};
  };

  /// Null unless publish_extended_fix is set; doubles as the enabled flag.
  PublisherPtr<NodeT, gps_msgs::msg::GPSFix> gps_fix_pub_;
  /// Both null unless publish_gnss is set; gnss_fix_pub_ doubles as the flag.
  PublisherPtr<NodeT, gps_msgs::msg::GNSSFix> gnss_fix_pub_;
  PublisherPtr<NodeT, gps_msgs::msg::GNSSStatus> gnss_status_pub_;
  PublisherPtr<NodeT, sensor_msgs::msg::NavSatFix> navsatfix_pub_;
  /// Null unless publish_gpsd_raw is set; doubles as the enabled flag.
  PublisherPtr<NodeT, GpsdRawMsg> gpsd_raw_pub_;
  /// Null unless publish_gpsd_json is set; doubles as the enabled flag.
  PublisherPtr<NodeT, gps_msgs::msg::GPSDJson> gpsd_json_pub_;

  /* Declared before gps_data_ on purpose. Members are destroyed in reverse
   * declaration order, so these outlive the connection that holds pointers
   * into them. See the note in doConfigure().
   */
  std::string host_;
  std::string port_;

  struct gps_data_t gps_data_ {};
  bool gps_opened_{false};
  SkyviewCache skyview_cache_{};

  /* Scratch for the raw JSON line gps_read() copies back, sized to libgps's
   * own buffer rather than to what a report should need.
   *
   * gps_read() overwrites the caller's message_len with the line length it
   * found, then copies that many bytes:
   *
   *     message_len = 1 + eol - PRIVATE(gpsdata)->buffer;
   *     memcpy(message, PRIVATE(gpsdata)->buffer, message_len);
   *
   * The size passed in bounds nothing, so a short buffer overruns. Matching
   * libgps's internal buffer is the only safe size.
   */
#ifdef GPS_JSON_RESPONSE_MAX
  char message_[GPS_JSON_RESPONSE_MAX * 2] {};
#else
  // gps.h only defines it from GPSd 3.25. Every earlier supported release
  // (3.20 through 3.24) defines it privately in gps_json.h as 10240.
  char message_[10240 * 2] {};
#endif

  std::unique_ptr<GpsdParser> parser_;
  std::unique_ptr<GpsdRawParser> raw_parser_;

  bool use_gps_time_;
  bool check_fix_by_variance_;
  bool override_augmentation_source_;
  bool publish_gpsd_raw_;
  bool publish_gpsd_json_;
  bool publish_extended_fix_;
  bool publish_gnss_;
  std::string frame_id_;
  int publish_rate_;
  /// Seconds between attempts to reconnect to GPSd; 0 or less never retries.
  double reconnect_interval_{1.0};
  /// True from activation to deactivation: while polling, and so retrying.
  bool active_{false};
  std::chrono::steady_clock::time_point next_retry_{};
  double uncertainty_to_sigma_{kDefaultUncertaintyToSigma};
  bool legacy_fix_semantics_{false};
  std::chrono::milliseconds publish_period_ms_{};
  rclcpp::TimerBase::SharedPtr timer_;
};
}  // namespace gpsd_client

#endif  // GPSD_CLIENT__GPSD_CLIENT_BASE_HPP_
