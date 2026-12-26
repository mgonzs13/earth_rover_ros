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

#include <chrono>
#include <cmath>
#include <functional>
#include <memory>
#include <mutex>
#include <string>
#include <thread>
#include <vector>

#include <unistd.h>

#include <gtest/gtest.h>

#include <rclcpp/rclcpp.hpp>

#include <earth_rover_msgs/msg/rp_ms.hpp>
#include <nav_msgs/msg/odometry.hpp>

#include "earth_rover_ros/earth_rover_odometry_node.hpp"

namespace {

using namespace std::chrono_literals;

class EarthRoverOdometryNodeTest : public ::testing::Test {
protected:
  static void SetUpTestSuite() {
    if (!rclcpp::ok()) {
      rclcpp::init(0, nullptr);
    }
  }

  static void TearDownTestSuite() {
    if (rclcpp::ok()) {
      rclcpp::shutdown();
    }
  }
};

TEST_F(EarthRoverOdometryNodeTest,
       PublishesIntegratedOdometryWithConfiguredCovariances) {
  const std::string prefix =
      "/test_earth_rover_odometry_" + std::to_string(getpid());
  const std::string rpms_topic = prefix + "/rpms";
  const std::string odom_topic = prefix + "/odom";
  const std::vector<double> pose_covariance = {0.1, 0.2, 0.3, 0.4, 0.5, 0.6};
  const std::vector<double> twist_covariance = {0.7, 0.8, 0.9, 1.0, 1.1, 1.2};

  rclcpp::NodeOptions options;
  options.arguments({
      "--ros-args",
      "-r",
      "rpms:=" + rpms_topic,
      "-r",
      "odom:=" + odom_topic,
  });
  options.parameter_overrides({
      rclcpp::Parameter("publish_tf", false),
      rclcpp::Parameter("yaw_scale", 0.5),
      rclcpp::Parameter("pose_covariance_diagonal", pose_covariance),
      rclcpp::Parameter("twist_covariance_diagonal", twist_covariance),
  });

  auto odometry_node = std::make_shared<EarthRoverOdometryNode>(options);
  EXPECT_FALSE(odometry_node->has_parameter("rpms_topic"));
  EXPECT_FALSE(odometry_node->has_parameter("odom_topic"));
  EXPECT_TRUE(odometry_node->has_parameter("yaw_scale"));
  auto helper_node =
      std::make_shared<rclcpp::Node>("earth_rover_odometry_test_helper");

  std::mutex received_mutex;
  std::vector<nav_msgs::msg::Odometry> received;
  auto odom_sub = helper_node->create_subscription<nav_msgs::msg::Odometry>(
      odom_topic, rclcpp::QoS(10),
      [&received, &received_mutex](nav_msgs::msg::Odometry::SharedPtr msg) {
        std::lock_guard<std::mutex> lock(received_mutex);
        received.push_back(*msg);
      });
  auto rpms_pub = helper_node->create_publisher<earth_rover_msgs::msg::RPMs>(
      rpms_topic, rclcpp::QoS(10));

  rclcpp::executors::SingleThreadedExecutor executor;
  executor.add_node(odometry_node);
  executor.add_node(helper_node);

  auto spin_until = [&executor](const std::function<bool()> &done,
                                std::chrono::milliseconds timeout) {
    const auto deadline = std::chrono::steady_clock::now() + timeout;
    while (std::chrono::steady_clock::now() < deadline) {
      if (done()) {
        return true;
      }
      executor.spin_some(10ms);
    }
    return done();
  };

  ASSERT_TRUE(spin_until(
      [&rpms_pub, &odom_sub]() {
        return rpms_pub->get_subscription_count() > 0 &&
               odom_sub->get_publisher_count() > 0;
      },
      5s));

  auto received_count = [&received, &received_mutex]() {
    std::lock_guard<std::mutex> lock(received_mutex);
    return received.size();
  };

  earth_rover_msgs::msg::RPMs forward_msg;
  forward_msg.header.stamp.sec = 1;
  forward_msg.header.frame_id = "base_link";
  forward_msg.rpms = {100.0f, 100.0f, 100.0f, 100.0f};
  rpms_pub->publish(forward_msg);
  ASSERT_TRUE(
      spin_until([&received_count]() { return received_count() >= 1u; }, 2s));

  earth_rover_msgs::msg::RPMs second_forward_msg = forward_msg;
  second_forward_msg.header.stamp.sec = 2;
  rpms_pub->publish(second_forward_msg);
  ASSERT_TRUE(
      spin_until([&received_count]() { return received_count() >= 2u; }, 2s));

  earth_rover_msgs::msg::RPMs stop_msg = forward_msg;
  stop_msg.header.stamp.sec = 3;
  stop_msg.rpms = {0.0f, 0.0f, 0.0f, 0.0f};
  rpms_pub->publish(stop_msg);
  ASSERT_TRUE(
      spin_until([&received_count]() { return received_count() >= 3u; }, 2s));

  earth_rover_msgs::msg::RPMs turn_msg = forward_msg;
  turn_msg.header.stamp.sec = 4;
  turn_msg.rpms = {50.0f, 100.0f, 50.0f, 100.0f};
  rpms_pub->publish(turn_msg);
  ASSERT_TRUE(
      spin_until([&received_count]() { return received_count() >= 4u; }, 2s));

  std::vector<nav_msgs::msg::Odometry> messages;
  {
    std::lock_guard<std::mutex> lock(received_mutex);
    messages = received;
  }
  ASSERT_EQ(messages.size(), 4u);

  const double rpm_to_rad_per_sec = 2.0 * 3.14159265358979323846 / 60.0;
  const double expected_linear = 100.0 * rpm_to_rad_per_sec * 0.046965;
  const auto &first = messages[0];
  const auto &second = messages[1];
  const auto &stopped = messages[2];
  const auto &turning = messages[3];

  EXPECT_EQ(first.header.frame_id, "odom");
  EXPECT_EQ(first.child_frame_id, "base_footprint");
  EXPECT_EQ(first.header.stamp.sec, 1);
  EXPECT_NEAR(first.pose.pose.position.x, 0.0, 1e-12);
  EXPECT_NEAR(first.twist.twist.linear.x, expected_linear, 1e-9);

  EXPECT_EQ(second.header.stamp.sec, 2);
  EXPECT_NEAR(second.pose.pose.position.x, expected_linear, 1e-9);
  EXPECT_NEAR(second.pose.pose.position.y, 0.0, 1e-9);
  EXPECT_NEAR(second.pose.pose.orientation.z, 0.0, 1e-9);
  EXPECT_NEAR(second.pose.pose.orientation.w, 1.0, 1e-9);
  EXPECT_NEAR(second.twist.twist.linear.x, expected_linear, 1e-9);
  EXPECT_NEAR(second.twist.twist.angular.z, 0.0, 1e-9);

  for (std::size_t i = 0; i < pose_covariance.size(); ++i) {
    EXPECT_DOUBLE_EQ(second.pose.covariance[i * 6 + i], pose_covariance[i]);
    EXPECT_DOUBLE_EQ(second.twist.covariance[i * 6 + i], twist_covariance[i]);
  }

  EXPECT_EQ(stopped.header.stamp.sec, 3);
  EXPECT_NEAR(stopped.pose.pose.position.x, 1.5 * expected_linear, 1e-9);
  EXPECT_NEAR(stopped.twist.twist.linear.x, 0.0, 1e-12);
  EXPECT_NEAR(stopped.twist.twist.angular.z, 0.0, 1e-12);

  const double left_speed = 50.0 * rpm_to_rad_per_sec * 0.046965;
  const double right_speed = 100.0 * rpm_to_rad_per_sec * 0.046965;
  EXPECT_EQ(turning.header.stamp.sec, 4);
  EXPECT_NEAR(turning.twist.twist.linear.x, 0.5 * (left_speed + right_speed),
              1e-9);
  EXPECT_NEAR(turning.twist.twist.angular.z,
              0.5 * (right_speed - left_speed) / 0.148622, 1e-9);
}

} // namespace
