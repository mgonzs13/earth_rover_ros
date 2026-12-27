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

#include "earth_rover_ros/telemetry_utils.hpp"

#include <algorithm>
#include <cmath>
#include <cstddef>
#include <utility>

namespace earth_rover_ros {
namespace {

bool valid_capture_timestamp(const nlohmann::json &value, double &timestamp) {
  if (!value.is_number()) {
    return false;
  }
  timestamp = value.get<double>();
  return std::isfinite(timestamp) && timestamp > 0.0;
}

} // namespace

double packet_capture_timestamp(const nlohmann::json &packet) {
  double timestamp = 0.0;
  if (!packet.is_object() || !packet.contains("timestamp") ||
      !valid_capture_timestamp(packet["timestamp"], timestamp)) {
    return 0.0;
  }
  return timestamp;
}

double record_capture_timestamp(const nlohmann::json &record) {
  double timestamp = 0.0;
  if (!record.is_array() || record.size() < 4 ||
      !valid_capture_timestamp(record.back(), timestamp)) {
    return 0.0;
  }
  return timestamp;
}

namespace {

bool parse_axis_record(const nlohmann::json &record, std::array<float, 3> &axes,
                       double &timestamp, bool &has_timestamp) {
  if (!record.is_array() || record.size() < 2) {
    return false;
  }

  for (std::size_t i = 0; i < axes.size(); ++i) {
    if (i < record.size() && !record[i].is_number()) {
      return false;
    }
  }
  for (std::size_t i = 0; i < record.size() && i < axes.size(); ++i) {
    if (record[i].is_number()) {
      axes[i] = record[i].get<float>();
    }
  }

  has_timestamp = record.size() >= 4 && record.back().is_number();
  if (has_timestamp) {
    timestamp = record.back().get<double>();
  }
  return true;
}

} // namespace

bool parse_imu_samples(const nlohmann::json &packet,
                       std::vector<ImuSample> &samples) {
  samples.clear();

  if (!packet.is_object() || !packet.contains("accels") ||
      !packet.contains("gyros") || !packet["accels"].is_array() ||
      !packet["gyros"].is_array()) {
    return false;
  }

  const auto &accels = packet["accels"];
  const auto &gyros = packet["gyros"];
  const std::size_t count = std::min(accels.size(), gyros.size());

  for (std::size_t i = 0; i < count; ++i) {
    ImuSample sample;
    double accel_timestamp = 0.0;
    double gyro_timestamp = 0.0;
    bool accel_has_timestamp = false;
    bool gyro_has_timestamp = false;

    if (!parse_axis_record(accels[i], sample.accel, accel_timestamp,
                           accel_has_timestamp) ||
        !parse_axis_record(gyros[i], sample.gyro, gyro_timestamp,
                           gyro_has_timestamp)) {
      continue;
    }

    if (accel_has_timestamp) {
      sample.timestamp = accel_timestamp;
    } else if (gyro_has_timestamp) {
      sample.timestamp = gyro_timestamp;
    }
    samples.push_back(sample);
  }

  return !samples.empty();
}

bool parse_rpm_samples(const nlohmann::json &rpms,
                       std::vector<RpmSample> &samples) {
  samples.clear();

  if (!rpms.is_array()) {
    return false;
  }

  for (const auto &record : rpms) {
    if (!record.is_array() || record.size() < 2) {
      continue;
    }

    bool all_numbers = true;
    for (const auto &value : record) {
      if (!value.is_number()) {
        all_numbers = false;
        break;
      }
    }
    if (!all_numbers) {
      continue;
    }

    RpmSample sample;
    const bool has_timestamp = record.size() >= 5;
    const std::size_t rpm_count =
        has_timestamp ? record.size() - 1 : record.size();
    sample.rpms.reserve(rpm_count);
    for (std::size_t i = 0; i < rpm_count; ++i) {
      sample.rpms.push_back(record[i].get<float>());
    }
    if (has_timestamp) {
      sample.timestamp = record.back().get<double>();
    }
    if (!sample.rpms.empty()) {
      samples.push_back(std::move(sample));
    }
  }

  return !samples.empty();
}

} // namespace earth_rover_ros
