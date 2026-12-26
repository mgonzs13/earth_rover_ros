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

#include "earth_rover_ros/odometry_utils.hpp"

#include <cmath>

namespace earth_rover_ros {
namespace {

constexpr double kPi = 3.14159265358979323846;
constexpr double kTwoPi = 2.0 * kPi;

double normalize_angle(double angle) {
  return std::atan2(std::sin(angle), std::cos(angle));
}

} // namespace

bool wheel_velocities_from_rpms(const std::vector<float> &rpms,
                                double wheel_radius, double track_width,
                                WheelVelocities &velocities, double yaw_scale) {

  if (!std::isfinite(wheel_radius) || wheel_radius <= 0.0 ||
      !std::isfinite(track_width) || track_width <= 0.0 ||
      !std::isfinite(yaw_scale) || yaw_scale < 0.0) {
    return false;
  }

  if (rpms.size() != 2 && rpms.size() != 4) {
    return false;
  }

  double left_rpm_sum = 0.0;
  double right_rpm_sum = 0.0;
  std::size_t left_count = 0;
  std::size_t right_count = 0;

  for (std::size_t i = 0; i < rpms.size(); ++i) {
    if (!std::isfinite(rpms[i])) {
      return false;
    }

    if (i % 2 == 0) {
      left_rpm_sum += rpms[i];
      ++left_count;
    } else {
      right_rpm_sum += rpms[i];
      ++right_count;
    }
  }

  const double rpm_to_rad_per_sec = kTwoPi / 60.0;
  const double left_speed = (left_rpm_sum / static_cast<double>(left_count)) *
                            rpm_to_rad_per_sec * wheel_radius;
  const double right_speed =
      (right_rpm_sum / static_cast<double>(right_count)) * rpm_to_rad_per_sec *
      wheel_radius;

  velocities.linear = 0.5 * (left_speed + right_speed);
  velocities.angular = yaw_scale * (right_speed - left_speed) / track_width;
  return true;
}

OdometryPose integrate_odometry(const OdometryPose &pose,
                                const WheelVelocities &velocities, double dt) {
  if (!std::isfinite(dt) || dt <= 0.0 || !std::isfinite(pose.x) ||
      !std::isfinite(pose.y) || !std::isfinite(pose.yaw) ||
      !std::isfinite(velocities.linear) || !std::isfinite(velocities.angular)) {
    return pose;
  }

  const double delta_yaw = velocities.angular * dt;
  const double midpoint_yaw = pose.yaw + 0.5 * delta_yaw;
  const double delta_distance = velocities.linear * dt;

  OdometryPose next;
  next.x = pose.x + delta_distance * std::cos(midpoint_yaw);
  next.y = pose.y + delta_distance * std::sin(midpoint_yaw);
  next.yaw = normalize_angle(pose.yaw + delta_yaw);
  return next;
}

OdometryPose integrate_odometry(const OdometryPose &pose,
                                const WheelVelocities &previous_velocities,
                                const WheelVelocities &current_velocities,
                                double dt) {
  WheelVelocities midpoint_velocities;
  midpoint_velocities.linear =
      0.5 * (previous_velocities.linear + current_velocities.linear);
  midpoint_velocities.angular =
      0.5 * (previous_velocities.angular + current_velocities.angular);
  return integrate_odometry(pose, midpoint_velocities, dt);
}

bool valid_covariance_diagonal(const std::vector<double> &diagonal) {
  if (diagonal.size() != 6) {
    return false;
  }
  for (const double value : diagonal) {
    if (!std::isfinite(value) || value < 0.0) {
      return false;
    }
  }
  return true;
}

} // namespace earth_rover_ros
