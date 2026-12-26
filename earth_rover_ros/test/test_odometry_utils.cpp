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

#include <cmath>
#include <limits>
#include <vector>

#include <gtest/gtest.h>

#include "earth_rover_ros/odometry_utils.hpp"

namespace {

using earth_rover_ros::integrate_odometry;
using earth_rover_ros::OdometryPose;
using earth_rover_ros::valid_covariance_diagonal;
using earth_rover_ros::wheel_velocities_from_rpms;
using earth_rover_ros::WheelVelocities;

constexpr double kPi = 3.14159265358979323846;
constexpr double kWheelRadius = 0.046965;
constexpr double kTrackWidth = 0.148622;
constexpr double kRpmToRadPerSec = 2.0 * kPi / 60.0;

TEST(OdometryUtils, ConvertsEqualSideRpmsToStraightMotion) {
  const std::vector<float> rpms = {100.0f, 100.0f, 100.0f, 100.0f};

  WheelVelocities velocities;
  ASSERT_TRUE(
      wheel_velocities_from_rpms(rpms, kWheelRadius, kTrackWidth, velocities));

  const double expected_linear = 100.0 * kRpmToRadPerSec * kWheelRadius;
  EXPECT_NEAR(velocities.linear, expected_linear, 1e-9);
  EXPECT_NEAR(velocities.angular, 0.0, 1e-9);
}

TEST(OdometryUtils, AveragesLeftAndRightWheelPairs) {
  const std::vector<float> four_wheel_rpms = {100.0f, 50.0f, 100.0f, 50.0f};
  const std::vector<float> two_wheel_rpms = {100.0f, 50.0f};

  WheelVelocities four_wheel;
  WheelVelocities two_wheel;
  ASSERT_TRUE(wheel_velocities_from_rpms(four_wheel_rpms, kWheelRadius,
                                         kTrackWidth, four_wheel));
  ASSERT_TRUE(wheel_velocities_from_rpms(two_wheel_rpms, kWheelRadius,
                                         kTrackWidth, two_wheel));

  const double left = 100.0 * kRpmToRadPerSec * kWheelRadius;
  const double right = 50.0 * kRpmToRadPerSec * kWheelRadius;
  const double expected_linear = 0.5 * (left + right);
  const double expected_angular = (right - left) / kTrackWidth;

  EXPECT_NEAR(four_wheel.linear, expected_linear, 1e-9);
  EXPECT_NEAR(four_wheel.angular, expected_angular, 1e-9);
  EXPECT_NEAR(two_wheel.linear, expected_linear, 1e-9);
  EXPECT_NEAR(two_wheel.angular, expected_angular, 1e-9);
}

TEST(OdometryUtils, TurnsLeftWhenTheRightSideIsFaster) {
  const std::vector<float> rpms = {50.0f, 100.0f, 50.0f, 100.0f};

  WheelVelocities velocities;
  ASSERT_TRUE(
      wheel_velocities_from_rpms(rpms, kWheelRadius, kTrackWidth, velocities));

  const double left = 50.0 * kRpmToRadPerSec * kWheelRadius;
  const double right = 100.0 * kRpmToRadPerSec * kWheelRadius;
  EXPECT_NEAR(velocities.angular, (right - left) / kTrackWidth, 1e-9);
  EXPECT_GT(velocities.angular, 0.0);
}

TEST(OdometryUtils, AppliesSkidSteerYawScaleToAngularVelocity) {
  const std::vector<float> rpms = {50.0f, 100.0f, 50.0f, 100.0f};

  WheelVelocities velocities;
  ASSERT_TRUE(wheel_velocities_from_rpms(rpms, kWheelRadius, kTrackWidth,
                                         velocities, 0.25));

  const double left = 50.0 * kRpmToRadPerSec * kWheelRadius;
  const double right = 100.0 * kRpmToRadPerSec * kWheelRadius;
  EXPECT_NEAR(velocities.linear, 0.5 * (left + right), 1e-9);
  EXPECT_NEAR(velocities.angular, 0.25 * (right - left) / kTrackWidth, 1e-9);
}

TEST(OdometryUtils, HandlesReverseMotion) {
  const std::vector<float> rpms = {-50.0f, -50.0f, -50.0f, -50.0f};

  WheelVelocities velocities;
  ASSERT_TRUE(
      wheel_velocities_from_rpms(rpms, kWheelRadius, kTrackWidth, velocities));

  const double expected_linear = -50.0 * kRpmToRadPerSec * kWheelRadius;
  EXPECT_NEAR(velocities.linear, expected_linear, 1e-9);
  EXPECT_NEAR(velocities.angular, 0.0, 1e-9);
}

TEST(OdometryUtils, RejectsInvalidRpmsAndGeometry) {
  WheelVelocities velocities;

  EXPECT_FALSE(
      wheel_velocities_from_rpms({}, kWheelRadius, kTrackWidth, velocities));
  EXPECT_FALSE(wheel_velocities_from_rpms({1.0f}, kWheelRadius, kTrackWidth,
                                          velocities));
  EXPECT_FALSE(wheel_velocities_from_rpms({1.0f, 2.0f, 3.0f}, kWheelRadius,
                                          kTrackWidth, velocities));
  EXPECT_FALSE(wheel_velocities_from_rpms(
      {1.0f, std::numeric_limits<float>::quiet_NaN()}, kWheelRadius,
      kTrackWidth, velocities));
  EXPECT_FALSE(
      wheel_velocities_from_rpms({1.0f, std::numeric_limits<float>::infinity()},
                                 kWheelRadius, kTrackWidth, velocities));
  EXPECT_FALSE(
      wheel_velocities_from_rpms({1.0f, 1.0f}, 0.0, kTrackWidth, velocities));
  EXPECT_FALSE(
      wheel_velocities_from_rpms({1.0f, 1.0f}, kWheelRadius, 0.0, velocities));
  EXPECT_FALSE(wheel_velocities_from_rpms(
      {1.0f, 1.0f}, std::numeric_limits<double>::quiet_NaN(), kTrackWidth,
      velocities));
  EXPECT_FALSE(wheel_velocities_from_rpms({1.0f, 1.0f}, kWheelRadius,
                                          kTrackWidth, velocities, -0.1));
  EXPECT_FALSE(wheel_velocities_from_rpms(
      {1.0f, 1.0f}, kWheelRadius, kTrackWidth, velocities,
      std::numeric_limits<double>::quiet_NaN()));
}

TEST(OdometryUtils, IntegratesStraightMotion) {
  const OdometryPose start{0.1, -0.2, 0.0};
  const WheelVelocities velocities{0.5, 0.0};

  const OdometryPose result = integrate_odometry(start, velocities, 2.0);

  EXPECT_NEAR(result.x, 1.1, 1e-12);
  EXPECT_NEAR(result.y, -0.2, 1e-12);
  EXPECT_NEAR(result.yaw, 0.0, 1e-12);
}

TEST(OdometryUtils, IntegratesCurvedMotionWithMidpointHeading) {
  const OdometryPose start{0.0, 0.0, 0.0};
  const WheelVelocities velocities{1.0, 1.0};

  const OdometryPose result = integrate_odometry(start, velocities, 0.5);

  EXPECT_NEAR(result.x, 0.5 * std::cos(0.25), 1e-12);
  EXPECT_NEAR(result.y, 0.5 * std::sin(0.25), 1e-12);
  EXPECT_NEAR(result.yaw, 0.5, 1e-12);
}

TEST(OdometryUtils, WrapsYawIntoMinusPiToPi) {
  const OdometryPose start{0.0, 0.0, 3.0};
  const WheelVelocities velocities{0.0, 1.0};

  const OdometryPose result = integrate_odometry(start, velocities, 0.5);

  EXPECT_NEAR(result.yaw, 3.5 - 2.0 * kPi, 1e-12);
  EXPECT_NEAR(result.x, 0.0, 1e-12);
  EXPECT_NEAR(result.y, 0.0, 1e-12);
}

TEST(OdometryUtils, IntegratesWithTrapezoidalVelocities) {
  const OdometryPose start{0.0, 0.0, 0.0};
  const WheelVelocities previous{1.0, 0.0};
  const WheelVelocities current{2.0, 2.0};

  const OdometryPose result = integrate_odometry(start, previous, current, 0.5);

  EXPECT_NEAR(result.x, 0.75 * std::cos(0.25), 1e-12);
  EXPECT_NEAR(result.y, 0.75 * std::sin(0.25), 1e-12);
  EXPECT_NEAR(result.yaw, 0.5, 1e-12);
}

TEST(OdometryUtils, IgnoresNonPositiveOrInvalidTimesteps) {
  const OdometryPose start{0.2, 0.3, 0.4};
  const WheelVelocities velocities{1.0, 1.0};

  const OdometryPose zero_dt = integrate_odometry(start, velocities, 0.0);
  EXPECT_DOUBLE_EQ(zero_dt.x, start.x);
  EXPECT_DOUBLE_EQ(zero_dt.y, start.y);
  EXPECT_DOUBLE_EQ(zero_dt.yaw, start.yaw);

  const OdometryPose negative_dt = integrate_odometry(start, velocities, -1.0);
  EXPECT_DOUBLE_EQ(negative_dt.x, start.x);
  EXPECT_DOUBLE_EQ(negative_dt.y, start.y);
  EXPECT_DOUBLE_EQ(negative_dt.yaw, start.yaw);

  const OdometryPose nan_dt = integrate_odometry(
      start, velocities, std::numeric_limits<double>::quiet_NaN());
  EXPECT_DOUBLE_EQ(nan_dt.x, start.x);
  EXPECT_DOUBLE_EQ(nan_dt.y, start.y);
  EXPECT_DOUBLE_EQ(nan_dt.yaw, start.yaw);

  const OdometryPose invalid_velocity = integrate_odometry(
      start, {std::numeric_limits<double>::infinity(), 0.0}, 1.0);
  EXPECT_DOUBLE_EQ(invalid_velocity.x, start.x);
  EXPECT_DOUBLE_EQ(invalid_velocity.y, start.y);
  EXPECT_DOUBLE_EQ(invalid_velocity.yaw, start.yaw);
}

TEST(OdometryUtils, ValidatesCovarianceDiagonal) {
  EXPECT_TRUE(valid_covariance_diagonal(
      {0.001, 0.001, 1000000.0, 1000000.0, 1000000.0, 0.01}));
  EXPECT_FALSE(valid_covariance_diagonal({0.001, 0.001, 0.001}));
  EXPECT_FALSE(
      valid_covariance_diagonal({0.001, 0.001, 0.001, 0.001, 0.001, -0.01}));
  EXPECT_FALSE(
      valid_covariance_diagonal({0.001, 0.001, 0.001, 0.001, 0.001,
                                 std::numeric_limits<double>::quiet_NaN()}));
}

} // namespace
