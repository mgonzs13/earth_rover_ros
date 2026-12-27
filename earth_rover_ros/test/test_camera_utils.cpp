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
