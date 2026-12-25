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

#include <chrono>

#include <nlohmann/json.hpp>

namespace earth_rover_ros {

/**
 * @brief Clamps and normalizes linear/angular velocities for the rover.
 *
 * Inputs are clamped to the configured maxima, normalized to [-1, 1], and
 * scaled together when their combined magnitude exceeds 1.
 */
bool normalize_twist(double linear_x, double angular_z, double max_linear_speed,
                     double max_angular_speed, float &normalized_linear,
                     float &normalized_angular);

/**
 * @brief Builds a command that changes the lamp without changing motion.
 */
nlohmann::json make_lamp_command(bool lamp_on, float linear, float angular);

/**
 * @brief Returns true when an armed cmd_vel watchdog has expired.
 */
bool cmd_vel_watchdog_expired(
    bool armed, std::chrono::steady_clock::time_point last_command_time,
    std::chrono::steady_clock::time_point now, double timeout_seconds);

} // namespace earth_rover_ros
