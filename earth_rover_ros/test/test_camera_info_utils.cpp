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

#include <filesystem>
#include <fstream>
#include <string>
#include <unistd.h>

#include "earth_rover_ros/camera_info_utils.hpp"

namespace {

using earth_rover_ros::load_camera_info_file;
using earth_rover_ros::prepare_camera_info;

const char kCalibrationYaml[] = R"(
image_width: 1024
image_height: 576
camera_name: front_camera
camera_matrix:
  rows: 3
  cols: 3
  data: [600.0, 0.0, 512.0, 0.0, 600.0, 288.0, 0.0, 0.0, 1.0]
distortion_model: plumb_bob
distortion_coefficients:
  rows: 1
  cols: 5
  data: [0.1, -0.2, 0.001, -0.002, 0.03]
rectification_matrix:
  rows: 3
  cols: 3
  data: [1.0, 0.0, 0.0, 0.0, 1.0, 0.0, 0.0, 0.0, 1.0]
projection_matrix:
  rows: 3
  cols: 4
  data: [600.0, 0.0, 512.0, 0.0, 0.0, 600.0, 288.0, 0.0, 0.0, 0.0, 1.0, 0.0]
)";

class TempCalibrationFile {
public:
  explicit TempCalibrationFile(const std::string &contents) {
    const auto path =
        std::filesystem::temp_directory_path() /
        ("earth_rover_camera_info_" + std::to_string(getpid()) + "_" +
         std::to_string(counter_++) + ".yaml");
    this->path_ = path.string();
    std::ofstream output(this->path_);
    output << contents;
  }

  ~TempCalibrationFile() {
    std::error_code error;
    std::filesystem::remove(this->path_, error);
  }

  const std::string &path() const { return this->path_; }

private:
  static int counter_;
  std::string path_;
};

int TempCalibrationFile::counter_ = 0;

TEST(CameraInfoUtils, LoadsCalibrationFromAbsolutePath) {
  TempCalibrationFile file(kCalibrationYaml);
  sensor_msgs::msg::CameraInfo info;

  ASSERT_TRUE(load_camera_info_file(file.path(), info));

  EXPECT_EQ(info.width, 1024u);
  EXPECT_EQ(info.height, 576u);
  EXPECT_EQ(info.distortion_model, "plumb_bob");
  ASSERT_EQ(info.d.size(), 5u);
  EXPECT_DOUBLE_EQ(info.k[0], 600.0);
  EXPECT_DOUBLE_EQ(info.k[2], 512.0);
  EXPECT_DOUBLE_EQ(info.d[0], 0.1);
}

TEST(CameraInfoUtils, LoadsCalibrationFromFileUrl) {
  TempCalibrationFile file(kCalibrationYaml);
  sensor_msgs::msg::CameraInfo info;

  ASSERT_TRUE(load_camera_info_file("file://" + file.path(), info));

  EXPECT_EQ(info.width, 1024u);
  EXPECT_EQ(info.height, 576u);
  EXPECT_DOUBLE_EQ(info.k[4], 600.0);
}

TEST(CameraInfoUtils, RejectsMissingOrInvalidCalibration) {
  sensor_msgs::msg::CameraInfo info;

  EXPECT_FALSE(load_camera_info_file("", info));
  EXPECT_FALSE(load_camera_info_file(
      "/tmp/earth_rover_missing_camera_info_file.yaml", info));

  TempCalibrationFile invalid_file(
      "image_width: 1024\nimage_height: 576\ncamera_name: front_camera\n"
      "camera_matrix:\n  rows: 3\n  cols: 3\n"
      "  data: [0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0]\n"
      "distortion_model: plumb_bob\ndistortion_coefficients:\n"
      "  rows: 1\n  cols: 5\n  data: [0.0, 0.0, 0.0, 0.0, 0.0]\n");
  EXPECT_FALSE(load_camera_info_file(invalid_file.path(), info));
}

TEST(CameraInfoUtils, PreparesCalibrationWithImageHeaderAndSize) {
  TempCalibrationFile file(kCalibrationYaml);
  sensor_msgs::msg::CameraInfo calibration;
  ASSERT_TRUE(load_camera_info_file(file.path(), calibration));

  builtin_interfaces::msg::Time stamp;
  stamp.sec = 123;
  stamp.nanosec = 456;
  sensor_msgs::msg::CameraInfo prepared;

  ASSERT_TRUE(prepare_camera_info(calibration, stamp,
                                  "front_camera_optical_frame", 1024, 576,
                                  prepared));

  EXPECT_EQ(prepared.header.stamp.sec, 123);
  EXPECT_EQ(prepared.header.stamp.nanosec, 456u);
  EXPECT_EQ(prepared.header.frame_id, "front_camera_optical_frame");
  EXPECT_EQ(prepared.width, 1024u);
  EXPECT_EQ(prepared.height, 576u);
  EXPECT_EQ(prepared.distortion_model, "plumb_bob");
  EXPECT_DOUBLE_EQ(prepared.k[0], 600.0);
  EXPECT_DOUBLE_EQ(prepared.d[0], 0.1);
  EXPECT_DOUBLE_EQ(prepared.p[0], 600.0);
}

TEST(CameraInfoUtils, RejectsCalibrationForDifferentImageSize) {
  TempCalibrationFile file(kCalibrationYaml);
  sensor_msgs::msg::CameraInfo calibration;
  ASSERT_TRUE(load_camera_info_file(file.path(), calibration));

  builtin_interfaces::msg::Time stamp;
  sensor_msgs::msg::CameraInfo prepared;
  EXPECT_FALSE(prepare_camera_info(calibration, stamp,
                                   "rear_camera_optical_frame", 480, 270,
                                   prepared));
  EXPECT_FALSE(
      prepare_camera_info(calibration, stamp, "front_camera_optical_frame", 0,
                          576, prepared));
}

TEST(CameraInfoUtils, RejectsUncalibratedCameraInfo) {
  sensor_msgs::msg::CameraInfo calibration;
  calibration.width = 1024;
  calibration.height = 576;
  calibration.distortion_model = "plumb_bob";
  calibration.k = {0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0};
  calibration.d = {0.0, 0.0, 0.0, 0.0, 0.0};

  builtin_interfaces::msg::Time stamp;
  sensor_msgs::msg::CameraInfo prepared;
  EXPECT_FALSE(prepare_camera_info(calibration, stamp,
                                   "front_camera_optical_frame", 1024, 576,
                                   prepared));
}

} // namespace
