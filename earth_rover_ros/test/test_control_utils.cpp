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
#include <limits>

#include <gtest/gtest.h>

#include "earth_rover_ros/control_utils.hpp"

namespace {

using earth_rover_ros::cmd_vel_watchdog_expired;
using earth_rover_ros::make_lamp_command;
using earth_rover_ros::normalize_twist;

constexpr float kDiagonal = 0.70710678f;

TEST(ControlUtils, NormalizesDiagonalCommand) {
  float linear = 0.0f;
  float angular = 0.0f;
  ASSERT_TRUE(normalize_twist(1.0, 1.57, 1.0, 1.57, linear, angular));
  EXPECT_NEAR(linear, kDiagonal, 1e-5f);
  EXPECT_NEAR(angular, kDiagonal, 1e-5f);
}

TEST(ControlUtils, KeepsCommandsInsideUnitCircleUnchanged) {
  float linear = 0.0f;
  float angular = 0.0f;
  ASSERT_TRUE(normalize_twist(0.5, 0.5, 1.0, 1.0, linear, angular));
  EXPECT_NEAR(linear, 0.5f, 1e-6f);
  EXPECT_NEAR(angular, 0.5f, 1e-6f);
}

TEST(ControlUtils, ClampsToConfiguredMaxima) {
  float linear = 0.0f;
  float angular = 0.0f;
  ASSERT_TRUE(normalize_twist(2.0, -4.0, 1.0, 2.0, linear, angular));
  EXPECT_NEAR(linear, kDiagonal, 1e-5f);
  EXPECT_NEAR(angular, -kDiagonal, 1e-5f);
}

TEST(ControlUtils, RejectsInvalidMaximaAndNonFiniteCommands) {
  float linear = 0.0f;
  float angular = 0.0f;
  EXPECT_FALSE(normalize_twist(1.0, 1.0, 0.0, 1.0, linear, angular));
  EXPECT_FALSE(normalize_twist(1.0, 1.0, -1.0, 1.0, linear, angular));
  EXPECT_FALSE(normalize_twist(1.0, 1.0, 1.0, 0.0, linear, angular));
  EXPECT_FALSE(normalize_twist(std::numeric_limits<double>::quiet_NaN(),
                               1.0, 1.0, 1.0, linear, angular));
  EXPECT_FALSE(normalize_twist(1.0, std::numeric_limits<double>::infinity(),
                               1.0, 1.0, linear, angular));
}

TEST(ControlUtils, BuildsLampCommandPreservingMotion) {
  const auto on = make_lamp_command(true, 0.25f, -0.5f);
  EXPECT_EQ(on.at("lamp"), 1);
  EXPECT_FLOAT_EQ(on.at("linear").get<float>(), 0.25f);
  EXPECT_FLOAT_EQ(on.at("angular").get<float>(), -0.5f);

  const auto off = make_lamp_command(false, 0.0f, 0.0f);
  EXPECT_EQ(off.at("lamp"), 0);
}

TEST(ControlUtils, DetectsWatchdogExpiry) {
  using Clock = std::chrono::steady_clock;
  const Clock::time_point start;
  const auto after_half_second = start + std::chrono::milliseconds(500);
  const auto after_one_second = start + std::chrono::seconds(1);

  EXPECT_FALSE(
      cmd_vel_watchdog_expired(false, start, after_one_second, 0.5));
  EXPECT_FALSE(
      cmd_vel_watchdog_expired(true, start, after_half_second, 1.0));
  EXPECT_TRUE(cmd_vel_watchdog_expired(true, start, after_one_second, 1.0));
  EXPECT_FALSE(cmd_vel_watchdog_expired(true, start, after_one_second, 0.0));
}

} // namespace
