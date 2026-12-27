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

#include "earth_rover_localization/imu_calibrator_node.hpp"

#include <cmath>
#include <functional>

namespace {

constexpr double kDefaultYawBias = 0.0;
constexpr double kDefaultYawRateCovariance = 0.001;
constexpr char kImuInputTopic[] = "imu";
constexpr char kImuOutputTopic[] = "imu/calibrated";

} // namespace

ImuCalibratorNode::ImuCalibratorNode(const rclcpp::NodeOptions &options)
    : rclcpp::Node("earth_rover_imu_calibrator", options) {
  this->declare_parameter<double>("yaw_bias", kDefaultYawBias);
  this->declare_parameter<double>("yaw_rate_covariance",
                                  kDefaultYawRateCovariance);

  this->yaw_bias_ = this->get_parameter("yaw_bias").as_double();
  this->yaw_rate_covariance_ =
      this->get_parameter("yaw_rate_covariance").as_double();

  if (!std::isfinite(this->yaw_bias_)) {
    RCLCPP_WARN(this->get_logger(),
                "Invalid yaw_bias parameter; using %.6f rad/s",
                kDefaultYawBias);
    this->yaw_bias_ = kDefaultYawBias;
  }
  if (!std::isfinite(this->yaw_rate_covariance_) ||
      this->yaw_rate_covariance_ < 0.0) {
    RCLCPP_WARN(this->get_logger(),
                "Invalid yaw_rate_covariance parameter; using %.6f",
                kDefaultYawRateCovariance);
    this->yaw_rate_covariance_ = kDefaultYawRateCovariance;
  }

  this->imu_pub_ = this->create_publisher<sensor_msgs::msg::Imu>(
      kImuOutputTopic, rclcpp::QoS(10));
  this->imu_sub_ = this->create_subscription<sensor_msgs::msg::Imu>(
      kImuInputTopic, rclcpp::QoS(10),
      std::bind(&ImuCalibratorNode::imu_callback, this, std::placeholders::_1));

  RCLCPP_INFO(this->get_logger(),
              "IMU calibrator ready: %s -> %s (yaw_bias=%.9f rad/s, "
              "yaw_rate_covariance=%.6f)",
              kImuInputTopic, kImuOutputTopic, this->yaw_bias_,
              this->yaw_rate_covariance_);
}

void ImuCalibratorNode::imu_callback(
    const sensor_msgs::msg::Imu::SharedPtr msg) {
  sensor_msgs::msg::Imu calibrated = *msg;
  calibrated.angular_velocity.z -= this->yaw_bias_;
  calibrated.angular_velocity_covariance[8] = this->yaw_rate_covariance_;
  this->imu_pub_->publish(calibrated);
}
