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

#include <gtest/gtest.h>

#include "earth_rover_ros/telemetry_utils.hpp"

namespace {

using earth_rover_ros::ImuSample;
using earth_rover_ros::packet_capture_timestamp;
using earth_rover_ros::parse_imu_samples;
using earth_rover_ros::parse_rpm_samples;
using earth_rover_ros::record_capture_timestamp;
using earth_rover_ros::RpmSample;

TEST(TelemetryUtils, ParsesAllImuSamplesFromPacket) {
  const nlohmann::json packet = {
      {"accels", {{0.1, 0.2, 0.3, 100.5}, {0.4, 0.5, 0.6, 100.6}}},
      {"gyros", {{1.0, 2.0, 3.0, 100.5}, {4.0, 5.0, 6.0, 100.6}}},
  };

  std::vector<ImuSample> samples;
  ASSERT_TRUE(parse_imu_samples(packet, samples));
  ASSERT_EQ(samples.size(), 2u);

  EXPECT_FLOAT_EQ(samples[0].accel[0], 0.1f);
  EXPECT_FLOAT_EQ(samples[0].accel[1], 0.2f);
  EXPECT_FLOAT_EQ(samples[0].accel[2], 0.3f);
  EXPECT_FLOAT_EQ(samples[0].gyro[0], 1.0f);
  EXPECT_FLOAT_EQ(samples[0].gyro[1], 2.0f);
  EXPECT_FLOAT_EQ(samples[0].gyro[2], 3.0f);
  EXPECT_DOUBLE_EQ(samples[0].timestamp, 100.5);

  EXPECT_FLOAT_EQ(samples[1].accel[0], 0.4f);
  EXPECT_FLOAT_EQ(samples[1].gyro[2], 6.0f);
  EXPECT_DOUBLE_EQ(samples[1].timestamp, 100.6);
}

TEST(TelemetryUtils, SkipsMalformedImuSamplesAndUsesMatchingLength) {
  const nlohmann::json packet = {
      {"accels", {{0.1, 0.2, 0.3, 100.5}, {0.4, 0.5}, {0.7, 0.8, 0.9, 100.7}}},
      {"gyros", {{1.0, 2.0, 3.0, 100.5}, {4.0, 5.0, 6.0, 100.6}}},
  };

  std::vector<ImuSample> samples;
  ASSERT_TRUE(parse_imu_samples(packet, samples));
  ASSERT_EQ(samples.size(), 2u);
  EXPECT_DOUBLE_EQ(samples[0].timestamp, 100.5);
  EXPECT_DOUBLE_EQ(samples[1].timestamp, 100.6);
  EXPECT_FLOAT_EQ(samples[1].accel[0], 0.4f);
}

TEST(TelemetryUtils, ParsesAllRpmRecords) {
  const nlohmann::json rpms =
      nlohmann::json::array({{1, 2, 3, 4, 100.5}, {5, 6, 7, 8, 100.6}});

  std::vector<RpmSample> samples;
  ASSERT_TRUE(parse_rpm_samples(rpms, samples));
  ASSERT_EQ(samples.size(), 2u);

  ASSERT_EQ(samples[0].rpms.size(), 4u);
  EXPECT_FLOAT_EQ(samples[0].rpms[0], 1.0f);
  EXPECT_FLOAT_EQ(samples[0].rpms[3], 4.0f);
  EXPECT_DOUBLE_EQ(samples[0].timestamp, 100.5);

  ASSERT_EQ(samples[1].rpms.size(), 4u);
  EXPECT_FLOAT_EQ(samples[1].rpms[0], 5.0f);
  EXPECT_FLOAT_EQ(samples[1].rpms[3], 8.0f);
  EXPECT_DOUBLE_EQ(samples[1].timestamp, 100.6);
}

TEST(TelemetryUtils, HandlesRpmRecordsWithoutTimestamp) {
  const nlohmann::json rpms = nlohmann::json::array({{1, 2, 3, 4}});

  std::vector<RpmSample> samples;
  ASSERT_TRUE(parse_rpm_samples(rpms, samples));
  ASSERT_EQ(samples.size(), 1u);
  EXPECT_EQ(samples[0].rpms.size(), 4u);
  EXPECT_DOUBLE_EQ(samples[0].timestamp, 0.0);
}

TEST(TelemetryUtils, ParsesPacketCaptureTimestamp) {
  const nlohmann::json packet = {{"timestamp", 1724189733.208559}};

  EXPECT_DOUBLE_EQ(packet_capture_timestamp(packet), 1724189733.208559);
}

TEST(TelemetryUtils, RejectsMissingOrInvalidPacketTimestamp) {
  EXPECT_EQ(packet_capture_timestamp(nlohmann::json::object()), 0.0);
  EXPECT_EQ(packet_capture_timestamp({{"timestamp", "not-a-number"}}), 0.0);
  EXPECT_EQ(packet_capture_timestamp({{"timestamp", 0.0}}), 0.0);
  EXPECT_EQ(packet_capture_timestamp({{"timestamp", -1.0}}), 0.0);
}

TEST(TelemetryUtils, ParsesTrailingRecordTimestamp) {
  const nlohmann::json record = {-1002, 967, 12, 1725434621.194};

  EXPECT_DOUBLE_EQ(record_capture_timestamp(record), 1725434621.194);
}

TEST(TelemetryUtils, RejectsRecordWithoutValidTimestamp) {
  EXPECT_EQ(record_capture_timestamp({-1002, 967, 12}), 0.0);
  EXPECT_EQ(record_capture_timestamp({-1002, 967, 12, "bad"}), 0.0);
  EXPECT_EQ(record_capture_timestamp({-1002, 967, 12, 0.0}), 0.0);
  EXPECT_EQ(record_capture_timestamp(nlohmann::json::object()), 0.0);
}

TEST(TelemetryUtils, RejectsInvalidPayloads) {
  std::vector<ImuSample> imu_samples;
  EXPECT_FALSE(parse_imu_samples(nlohmann::json::object(), imu_samples));

  const nlohmann::json invalid_packet = {{"accels", "not-an-array"},
                                         {"gyros", {}}};
  EXPECT_FALSE(parse_imu_samples(invalid_packet, imu_samples));

  std::vector<RpmSample> rpm_samples;
  EXPECT_FALSE(parse_rpm_samples(nlohmann::json::object(), rpm_samples));
  EXPECT_FALSE(
      parse_rpm_samples(nlohmann::json::array({"not-an-array"}), rpm_samples));
}

} // namespace
