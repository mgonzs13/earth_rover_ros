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

#include <rclcpp/rclcpp.hpp>

#include <ament_index_cpp/get_package_share_directory.hpp>

#include "earth_rover_ros/earth_rover_media_node.hpp"

namespace {

using CallbackReturn =
    rclcpp_lifecycle::node_interfaces::LifecycleNodeInterface::CallbackReturn;

const char kCalibrationYaml[] = R"(
image_width: 1024
image_height: 576
camera_name: camera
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
        ("earth_rover_media_node_camera_info_" + std::to_string(getpid()) +
         "_" + std::to_string(counter_++) + ".yaml");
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

class EarthRoverMediaNodeTest : public ::testing::Test {
protected:
  static void SetUpTestSuite() {
    if (!rclcpp::ok()) {
      rclcpp::init(0, nullptr);
    }
  }

  static void TearDownTestSuite() {
    if (rclcpp::ok()) {
      rclcpp::shutdown();
    }
  }
};

TEST_F(EarthRoverMediaNodeTest, ConfiguresWithoutCameraInfoFiles) {
  auto node = std::make_shared<EarthRoverMediaNode>();

  EXPECT_EQ(node->on_configure(rclcpp_lifecycle::State()), CallbackReturn::SUCCESS);
}

TEST_F(EarthRoverMediaNodeTest, DefaultsToPackageConfigDirectory) {
  auto node = std::make_shared<EarthRoverMediaNode>();
  std::string front_path;
  std::string rear_path;
  ASSERT_TRUE(
      node->get_parameter("front_camera_info_url", front_path));
  ASSERT_TRUE(node->get_parameter("rear_camera_info_url", rear_path));

  const auto config_dir =
      std::filesystem::path(
          ament_index_cpp::get_package_share_directory("earth_rover_ros")) /
      "config";
  EXPECT_EQ(front_path, (config_dir / "front_camera.yaml").string());
  EXPECT_EQ(rear_path, (config_dir / "rear_camera.yaml").string());
}

TEST_F(EarthRoverMediaNodeTest, DisablesMissingFrontCameraInfoFile) {
  auto node = std::make_shared<EarthRoverMediaNode>();
  const auto set_result = node->set_parameter(rclcpp::Parameter(
      "front_camera_info_url",
      "/tmp/earth_rover_missing_front_camera_info.yaml"));
  ASSERT_TRUE(set_result.successful);

  EXPECT_EQ(node->on_configure(rclcpp_lifecycle::State()),
            CallbackReturn::SUCCESS);
}

TEST_F(EarthRoverMediaNodeTest, DisablesMissingRearCameraInfoFile) {
  auto node = std::make_shared<EarthRoverMediaNode>();
  const auto set_result = node->set_parameter(rclcpp::Parameter(
      "rear_camera_info_url",
      "/tmp/earth_rover_missing_rear_camera_info.yaml"));
  ASSERT_TRUE(set_result.successful);

  EXPECT_EQ(node->on_configure(rclcpp_lifecycle::State()),
            CallbackReturn::SUCCESS);
}

TEST_F(EarthRoverMediaNodeTest, ConfiguresWithValidCameraInfoFiles) {
  TempCalibrationFile front_file(kCalibrationYaml);
  TempCalibrationFile rear_file(kCalibrationYaml);
  auto node = std::make_shared<EarthRoverMediaNode>();
  ASSERT_TRUE(node
                  ->set_parameter(rclcpp::Parameter(
                      "front_camera_info_url", front_file.path()))
                  .successful);
  ASSERT_TRUE(node
                  ->set_parameter(rclcpp::Parameter(
                      "rear_camera_info_url", "file://" + rear_file.path()))
                  .successful);

  EXPECT_EQ(node->on_configure(rclcpp_lifecycle::State()),
            CallbackReturn::SUCCESS);
}

TEST_F(EarthRoverMediaNodeTest, RejectsUncalibratedCameraInfoFile) {
  TempCalibrationFile file(
      "image_width: 1024\nimage_height: 576\ncamera_name: camera\n"
      "camera_matrix:\n  rows: 3\n  cols: 3\n"
      "  data: [0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0]\n"
      "distortion_model: plumb_bob\ndistortion_coefficients:\n"
      "  rows: 1\n  cols: 5\n  data: [0.0, 0.0, 0.0, 0.0, 0.0]\n");
  auto node = std::make_shared<EarthRoverMediaNode>();
  ASSERT_TRUE(node
                  ->set_parameter(
                      rclcpp::Parameter("front_camera_info_url", file.path()))
                  .successful);

  EXPECT_EQ(node->on_configure(rclcpp_lifecycle::State()), CallbackReturn::ERROR);
}

TEST_F(EarthRoverMediaNodeTest, RejectsInvalidRearCameraInfoFile) {
  TempCalibrationFile file(
      "image_width: 1024\nimage_height: 576\ncamera_name: rear_camera\n"
      "camera_matrix:\n  rows: 3\n  cols: 3\n"
      "  data: [600.0, 0.0, 512.0, 0.0, 0.0, 288.0, 0.0, 0.0, 1.0]\n"
      "distortion_model: plumb_bob\ndistortion_coefficients:\n"
      "  rows: 1\n  cols: 5\n  data: [0.0, 0.0, 0.0, 0.0, 0.0]\n");
  auto node = std::make_shared<EarthRoverMediaNode>();
  ASSERT_TRUE(node
                  ->set_parameter(
                      rclcpp::Parameter("rear_camera_info_url", file.path()))
                  .successful);

  EXPECT_EQ(node->on_configure(rclcpp_lifecycle::State()), CallbackReturn::ERROR);
}

} // namespace
