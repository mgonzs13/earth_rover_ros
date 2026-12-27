// Copyright (C) 2025 Miguel Ángel González Santamarta
//
// Licensed under the Apache License, Version 2.0 (the "License");
// you may not use this file except in compliance with the License.
// You may obtain a copy of the License at
//
//     http://www.apache.org/licenses/LICENSE-2.0
//
// Unless required by applicable law or agreed to in writing, software
// distributed under the License is distributed on an "AS IS" BASIS,
// WITHOUT WARRANTIES OR CONDITIONS OF ANY KIND, either express or implied.
// See the License for the specific language governing permissions and
// limitations under the License.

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
