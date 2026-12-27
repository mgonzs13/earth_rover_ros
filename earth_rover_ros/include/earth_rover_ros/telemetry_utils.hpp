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
