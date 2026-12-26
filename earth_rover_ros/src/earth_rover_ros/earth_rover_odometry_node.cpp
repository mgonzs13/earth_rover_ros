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

#include "earth_rover_ros/earth_rover_odometry_node.hpp"

#include <cmath>
#include <cstddef>
#include <functional>

#include <geometry_msgs/msg/transform_stamped.hpp>

namespace {

constexpr double kDefaultWheelRadius = 0.046965;
constexpr double kDefaultTrackWidth = 0.148622;
// Calibrated from the 61 s calibration bag against bias-corrected IMU yaw.
// Effective skid-steer track width is kDefaultTrackWidth / kDefaultYawScale.
constexpr double kDefaultYawScale = 0.23615316099519165;
constexpr char kRpmsTopic[] = "rpms";
constexpr char kOdomTopic[] = "odom";
const std::vector<double> kDefaultPoseCovarianceDiagonal = {
    0.001, 0.001, 1000000.0, 1000000.0, 1000000.0, 0.01};
const std::vector<double> kDefaultTwistCovarianceDiagonal = {
    0.001, 0.001, 1000000.0, 1000000.0, 1000000.0, 0.01};

} // namespace

EarthRoverOdometryNode::EarthRoverOdometryNode(
    const rclcpp::NodeOptions &options)
    : rclcpp::Node("earth_rover_odometry_node", options) {
  this->declare_parameter<double>("wheel_radius", kDefaultWheelRadius);
  this->declare_parameter<double>("track_width", kDefaultTrackWidth);
  this->declare_parameter<double>("yaw_scale", kDefaultYawScale);
  this->declare_parameter<std::string>("odom_frame", "odom");
  this->declare_parameter<std::string>("base_frame", "base_footprint");
  this->declare_parameter<bool>("publish_tf", true);
  this->declare_parameter<std::vector<double>>("pose_covariance_diagonal",
                                               kDefaultPoseCovarianceDiagonal);
  this->declare_parameter<std::vector<double>>("twist_covariance_diagonal",
                                               kDefaultTwistCovarianceDiagonal);

  this->wheel_radius_ = this->get_parameter("wheel_radius").as_double();
  this->track_width_ = this->get_parameter("track_width").as_double();
  this->yaw_scale_ = this->get_parameter("yaw_scale").as_double();
  this->odom_frame_ = this->get_parameter("odom_frame").as_string();
  this->base_frame_ = this->get_parameter("base_frame").as_string();
  this->publish_tf_ = this->get_parameter("publish_tf").as_bool();
  this->pose_covariance_diagonal_ =
      this->get_parameter("pose_covariance_diagonal").as_double_array();
  this->twist_covariance_diagonal_ =
      this->get_parameter("twist_covariance_diagonal").as_double_array();

  if (!std::isfinite(this->wheel_radius_) || this->wheel_radius_ <= 0.0) {
    RCLCPP_WARN(this->get_logger(),
                "Invalid wheel_radius parameter; using %.6f m",
                kDefaultWheelRadius);
    this->wheel_radius_ = kDefaultWheelRadius;
  }
  if (!std::isfinite(this->track_width_) || this->track_width_ <= 0.0) {
    RCLCPP_WARN(this->get_logger(),
                "Invalid track_width parameter; using %.6f m",
                kDefaultTrackWidth);
    this->track_width_ = kDefaultTrackWidth;
  }
  if (!std::isfinite(this->yaw_scale_) || this->yaw_scale_ < 0.0) {
    RCLCPP_WARN(this->get_logger(), "Invalid yaw_scale parameter; using %.6f",
                kDefaultYawScale);
    this->yaw_scale_ = kDefaultYawScale;
  }
  if (this->odom_frame_.empty()) {
    RCLCPP_WARN(this->get_logger(),
                "Invalid odom_frame parameter; using 'odom'");
    this->odom_frame_ = "odom";
  }
  if (this->base_frame_.empty()) {
    RCLCPP_WARN(this->get_logger(),
                "Invalid base_frame parameter; using 'base_footprint'");
    this->base_frame_ = "base_footprint";
  }
  if (!earth_rover_ros::valid_covariance_diagonal(
          this->pose_covariance_diagonal_)) {
    RCLCPP_WARN(this->get_logger(),
                "Invalid pose_covariance_diagonal parameter; using defaults");
    this->pose_covariance_diagonal_ = kDefaultPoseCovarianceDiagonal;
  }
  if (!earth_rover_ros::valid_covariance_diagonal(
          this->twist_covariance_diagonal_)) {
    RCLCPP_WARN(this->get_logger(),
                "Invalid twist_covariance_diagonal parameter; using defaults");
    this->twist_covariance_diagonal_ = kDefaultTwistCovarianceDiagonal;
  }

  this->odom_pub_ = this->create_publisher<nav_msgs::msg::Odometry>(
      kOdomTopic, rclcpp::QoS(10));
  this->rpms_sub_ = this->create_subscription<earth_rover_msgs::msg::RPMs>(
      kRpmsTopic, rclcpp::QoS(10),
      std::bind(&EarthRoverOdometryNode::rpms_callback, this,
                std::placeholders::_1));

  if (this->publish_tf_) {
    this->tf_broadcaster_ =
        std::make_unique<tf2_ros::TransformBroadcaster>(*this);
  }

  const double effective_track_width =
      this->yaw_scale_ > 0.0 ? this->track_width_ / this->yaw_scale_ : 0.0;
  RCLCPP_INFO(
      this->get_logger(),
      "Wheel odometry ready: %s -> %s (wheel_radius=%.6f m, "
      "track_width=%.6f m, yaw_scale=%.6f, effective_track_width=%.6f m)",
      this->odom_frame_.c_str(), this->base_frame_.c_str(), this->wheel_radius_,
      this->track_width_, this->yaw_scale_, effective_track_width);
}

void EarthRoverOdometryNode::rpms_callback(
    const earth_rover_msgs::msg::RPMs::SharedPtr msg) {
  earth_rover_ros::WheelVelocities velocities;
  if (!earth_rover_ros::wheel_velocities_from_rpms(
          msg->rpms, this->wheel_radius_, this->track_width_, velocities,
          this->yaw_scale_)) {
    RCLCPP_WARN_THROTTLE(this->get_logger(), *this->get_clock(), 2000,
                         "Ignoring RPM message with invalid wheel data");
    return;
  }

  rclcpp::Time stamp(msg->header.stamp);
  if (msg->header.stamp.sec == 0 && msg->header.stamp.nanosec == 0) {
    stamp = this->now();
  }

  if (!this->has_last_stamp_) {
    this->has_last_stamp_ = true;
    this->last_stamp_ = stamp;
  } else {
    const double dt = (stamp - this->last_stamp_).seconds();
    if (!std::isfinite(dt) || dt < 0.0) {
      RCLCPP_WARN_THROTTLE(
          this->get_logger(), *this->get_clock(), 2000,
          "Ignoring RPM sample with an out-of-order timestamp");
      return;
    }
    if (dt > 0.0) {
      this->pose_ = earth_rover_ros::integrate_odometry(
          this->pose_, this->last_velocities_, velocities, dt);
    }
    this->last_stamp_ = stamp;
  }
  this->last_velocities_ = velocities;

  this->publish_odometry(stamp, velocities);
}

void EarthRoverOdometryNode::publish_odometry(
    const rclcpp::Time &stamp,
    const earth_rover_ros::WheelVelocities &velocities) {
  nav_msgs::msg::Odometry odom_msg;
  odom_msg.header.stamp = stamp;
  odom_msg.header.frame_id = this->odom_frame_;
  odom_msg.child_frame_id = this->base_frame_;

  odom_msg.pose.pose.position.x = this->pose_.x;
  odom_msg.pose.pose.position.y = this->pose_.y;
  const double half_yaw = 0.5 * this->pose_.yaw;
  odom_msg.pose.pose.orientation.z = std::sin(half_yaw);
  odom_msg.pose.pose.orientation.w = std::cos(half_yaw);

  odom_msg.pose.covariance.fill(0.0);
  odom_msg.twist.covariance.fill(0.0);
  for (std::size_t i = 0; i < 6; ++i) {
    odom_msg.pose.covariance[i * 6 + i] = this->pose_covariance_diagonal_[i];
    odom_msg.twist.covariance[i * 6 + i] = this->twist_covariance_diagonal_[i];
  }

  odom_msg.twist.twist.linear.x = velocities.linear;
  odom_msg.twist.twist.angular.z = velocities.angular;

  this->odom_pub_->publish(odom_msg);

  if (this->tf_broadcaster_) {
    geometry_msgs::msg::TransformStamped transform;
    transform.header = odom_msg.header;
    transform.child_frame_id = this->base_frame_;
    transform.transform.translation.x = this->pose_.x;
    transform.transform.translation.y = this->pose_.y;
    transform.transform.rotation = odom_msg.pose.pose.orientation;
    this->tf_broadcaster_->sendTransform(transform);
  }
}
