// Copyright (C) 2025 Miguel Ángel González Santamarta
//
// This program is free software: you can redistribute it and/or modify
// it under the terms of the GNU General Public License as published by
// the Free Software Foundation, either version 3 of the License, or
// (at your option) any later version.
//
// This program is distributed in the hope that it will be useful,
// but WITHOUT ANY WARRANTY; without even the implied warranty of
// MERCHANTABILITY or FITNESS FOR A PARTICULAR PURPOSE.  See the
// GNU General Public License for more details.
//
// You should have received a copy of the GNU General Public License
// along with this program.  If not, see <https://www.gnu.org/licenses/>.

#pragma once

#include <memory>
#include <string>
#include <vector>

#include <rclcpp/rclcpp.hpp>
#include <tf2_ros/transform_broadcaster.h>

#include <earth_rover_msgs/msg/rp_ms.hpp>
#include <nav_msgs/msg/odometry.hpp>

#include "earth_rover_ros/odometry_utils.hpp"

class EarthRoverOdometryNode : public rclcpp::Node {
public:
  explicit EarthRoverOdometryNode(
      const rclcpp::NodeOptions &options = rclcpp::NodeOptions());

private:
  void rpms_callback(const earth_rover_msgs::msg::RPMs::SharedPtr msg);
  void publish_odometry(const rclcpp::Time &stamp,
                        const earth_rover_ros::WheelVelocities &velocities);

  double wheel_radius_{0.046965};
  double track_width_{0.148622};
  double yaw_scale_{0.23615316099519165};
  std::string odom_frame_{"odom"};
  std::string base_frame_{"base_footprint"};
  bool publish_tf_{true};
  std::vector<double> pose_covariance_diagonal_;
  std::vector<double> twist_covariance_diagonal_;

  rclcpp::Subscription<earth_rover_msgs::msg::RPMs>::SharedPtr rpms_sub_;
  rclcpp::Publisher<nav_msgs::msg::Odometry>::SharedPtr odom_pub_;
  std::unique_ptr<tf2_ros::TransformBroadcaster> tf_broadcaster_;

  earth_rover_ros::OdometryPose pose_;
  earth_rover_ros::WheelVelocities last_velocities_;
  rclcpp::Time last_stamp_{0, 0, RCL_ROS_TIME};
  bool has_last_stamp_{false};
};
