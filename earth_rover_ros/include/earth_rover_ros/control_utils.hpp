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
