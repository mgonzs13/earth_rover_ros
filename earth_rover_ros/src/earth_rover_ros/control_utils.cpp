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

#include "earth_rover_ros/control_utils.hpp"

#include <algorithm>
#include <cmath>

namespace earth_rover_ros {

bool normalize_twist(double linear_x, double angular_z, double max_linear_speed,
                     double max_angular_speed, float &normalized_linear,
                     float &normalized_angular) {
  if (!std::isfinite(linear_x) || !std::isfinite(angular_z) ||
      !std::isfinite(max_linear_speed) || !std::isfinite(max_angular_speed) ||
      max_linear_speed <= 0.0 || max_angular_speed <= 0.0) {
    return false;
  }

  const double clamped_linear =
      std::clamp(linear_x, -max_linear_speed, max_linear_speed);
  const double clamped_angular =
      std::clamp(angular_z, -max_angular_speed, max_angular_speed);

  double linear = clamped_linear / max_linear_speed;
  double angular = clamped_angular / max_angular_speed;

  const double magnitude = std::hypot(linear, angular);
  if (magnitude > 1.0) {
    linear /= magnitude;
    angular /= magnitude;
  }

  normalized_linear = static_cast<float>(linear);
  normalized_angular = static_cast<float>(angular);
  return true;
}

nlohmann::json make_lamp_command(bool lamp_on, float linear, float angular) {
  nlohmann::json command;
  command["linear"] = linear;
  command["angular"] = angular;
  command["lamp"] = lamp_on ? 1 : 0;
  return command;
}

bool cmd_vel_watchdog_expired(
    bool armed, std::chrono::steady_clock::time_point last_command_time,
    std::chrono::steady_clock::time_point now, double timeout_seconds) {
  if (!armed || !std::isfinite(timeout_seconds) || timeout_seconds <= 0.0) {
    return false;
  }
  const double elapsed =
      std::chrono::duration<double>(now - last_command_time).count();
  return elapsed >= timeout_seconds;
}

} // namespace earth_rover_ros
