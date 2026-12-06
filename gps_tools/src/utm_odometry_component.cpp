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

/*
 * Translates sensor_msgs/NavSat{Fix,Status} into nav_msgs/Odometry using UTM
 */

#include <array>
#include <cmath>
#include <functional>
#include <limits>
#include <memory>
#include <string>

#include <rclcpp/rclcpp.hpp>

#include <sensor_msgs/msg/nav_sat_fix.hpp>
#include <sensor_msgs/msg/nav_sat_status.hpp>
#include "gps_tools/conversions.hpp"
#include <nav_msgs/msg/odometry.hpp>


namespace gps_tools
{
class UtmOdometryComponent : public rclcpp::Node
{
public:
  explicit UtmOdometryComponent(const rclcpp::NodeOptions & options)
  : Node("utm_odometry_node", options),
    fix_sub_(nullptr),
    rot_cov_(99999.0),
    append_zone_(false)
  {
    odom_pub_ = create_publisher<nav_msgs::msg::Odometry>("odom", 10);

    rot_cov_ = declare_parameter("rot_covariance", rot_cov_);
    child_frame_id_ = declare_parameter("child_frame_id", child_frame_id_);
    frame_id_ = declare_parameter("frame_id", frame_id_);
    append_zone_ = declare_parameter("append_zone", append_zone_);

    auto callback = [this](const typename sensor_msgs::msg::NavSatFix::SharedPtr fix) -> void
      {
        if (fix->status.status == sensor_msgs::msg::NavSatStatus::STATUS_NO_FIX) {
          RCLCPP_DEBUG(this->get_logger(), "No fix.");
          return;
        }

        if (fix->header.stamp.nanosec == 0 && fix->header.stamp.sec == 0) {
          return;
        }

        /* A receiver can report a fix status before it has a position, and
         * NavSatFix uses NaN for a position it does not have. There is no UTM
         * zone for NaN. A NaN altitude is only a 2D fix, which is still a
         * position in the UTM plane.
         */
        if (!std::isfinite(fix->latitude) || !std::isfinite(fix->longitude)) {
          RCLCPP_DEBUG(this->get_logger(), "No position in the fix.");
          return;
        }

        double northing, easting;
        std::string zone;

        LLtoUTM(fix->latitude, fix->longitude, northing, easting, zone);

        if (odom_pub_) {
          nav_msgs::msg::Odometry odom;
          odom.header.stamp = fix->header.stamp;

          if (frame_id_.empty()) {
            if (append_zone_) {
              odom.header.frame_id = fix->header.frame_id + "/utm_" + zone;
            } else {
              odom.header.frame_id = fix->header.frame_id;
            }
          } else {
            if (append_zone_) {
              odom.header.frame_id = frame_id_ + "/utm_" + zone;
            } else {
              odom.header.frame_id = frame_id_;
            }
          }

          odom.child_frame_id = child_frame_id_;

          odom.pose.pose.position.x = easting;
          odom.pose.pose.position.y = northing;
          odom.pose.pose.position.z = fix->altitude;

          odom.pose.pose.orientation.x = 0;
          odom.pose.pose.orientation.y = 0;
          odom.pose.pose.orientation.z = 0;
          odom.pose.pose.orientation.w = 1;

          /* NavSatFix marks a covariance it does not have with
           * COVARIANCE_TYPE_UNKNOWN and leaves the matrix zero-filled, as
           * gpsd_client does whenever GPSd lacks an uncertainty the fix needs.
           * Odometry has no such marker, and copying the zeros would claim a
           * perfectly known position, which a filter would trust over
           * everything else. NaN says "unknown" instead. A known matrix is
           * copied as it is, including the NaN vertical variance gpsd_client
           * gives a 2D fix, so its horizontal variances survive.
           */
          std::array<double, 9> position_covariance = fix->position_covariance;
          if (fix->position_covariance_type ==
            sensor_msgs::msg::NavSatFix::COVARIANCE_TYPE_UNKNOWN)
          {
            position_covariance.fill(std::numeric_limits<double>::quiet_NaN());
          }

          // Use ENU covariance to build XYZRPY covariance
          std::array<double, 36> covariance = {{
            position_covariance[0],
            position_covariance[1],
            position_covariance[2],
            0, 0, 0,
            position_covariance[3],
            position_covariance[4],
            position_covariance[5],
            0, 0, 0,
            position_covariance[6],
            position_covariance[7],
            position_covariance[8],
            0, 0, 0,
            0, 0, 0, rot_cov_, 0, 0,
            0, 0, 0, 0, rot_cov_, 0,
            0, 0, 0, 0, 0, rot_cov_
          }};

          odom.pose.covariance = covariance;

          odom_pub_->publish(odom);
        }
      };
    fix_sub_ = create_subscription<sensor_msgs::msg::NavSatFix>("fix", 10, callback);
  }

private:
  rclcpp::Publisher<nav_msgs::msg::Odometry>::SharedPtr odom_pub_;
  rclcpp::Subscription<sensor_msgs::msg::NavSatFix>::SharedPtr fix_sub_;

  std::string frame_id_;
  std::string child_frame_id_;
  double rot_cov_;
  bool append_zone_;
};
}  // namespace gps_tools

#include <rclcpp_components/register_node_macro.hpp>
RCLCPP_COMPONENTS_REGISTER_NODE(gps_tools::UtmOdometryComponent)
