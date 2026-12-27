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

#include "earth_rover_ros/camera_utils.hpp"

TEST(CameraUtils, FrontCameraUsesOpticalFrame) {
  EXPECT_STREQ(earth_rover_ros::camera_optical_frame_id(true),
               "front_camera_optical_frame");
}

TEST(CameraUtils, RearCameraUsesOpticalFrame) {
  EXPECT_STREQ(earth_rover_ros::camera_optical_frame_id(false),
               "rear_camera_optical_frame");
}

TEST(CameraUtils, CameraInfoTopicsMatchCameraNamespaces) {
  EXPECT_STREQ(earth_rover_ros::camera_info_topic_name(true),
               "camera/front/camera_info");
  EXPECT_STREQ(earth_rover_ros::camera_info_topic_name(false),
               "camera/rear/camera_info");
}
