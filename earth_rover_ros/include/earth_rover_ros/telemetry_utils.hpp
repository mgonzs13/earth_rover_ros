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

#include <array>
#include <vector>

#include <nlohmann/json.hpp>

namespace earth_rover_ros {

struct ImuSample {
  std::array<float, 3> accel{};
  std::array<float, 3> gyro{};
  double timestamp{0.0};
};

struct RpmSample {
  std::vector<float> rpms;
  double timestamp{0.0};
};

/**
 * @brief Returns the rover capture timestamp from a telemetry packet.
 *
 * The packet timestamp is in seconds since the Unix epoch. Missing or invalid
 * values return zero so callers can choose their own fallback.
 */
double packet_capture_timestamp(const nlohmann::json &packet);

/**
 * @brief Returns the trailing capture timestamp from a sampled record.
 *
 * Sensor records store their capture time as the final array element after
 * the measured values. Missing or invalid timestamps return zero.
 */
double record_capture_timestamp(const nlohmann::json &record);

/**
 * @brief Parses all matching accelerometer/gyroscope samples from a packet.
 *
 * Samples are paired by index up to the shorter array length. A timestamp is
 * taken from the accelerometer record when present, otherwise from the gyro
 * record. Malformed records are skipped.
 */
bool parse_imu_samples(const nlohmann::json &packet,
                       std::vector<ImuSample> &samples);

/**
 * @brief Parses all RPM records from a telemetry packet.
 *
 * Records containing four RPM values and a trailing timestamp are parsed with
 * that timestamp. Records without a timestamp keep zero as their timestamp.
 */
bool parse_rpm_samples(const nlohmann::json &rpms,
                       std::vector<RpmSample> &samples);

} // namespace earth_rover_ros
