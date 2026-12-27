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

namespace earth_rover_ros {

/**
 * @brief Returns the ROS optical frame for a rover camera.
 *
 * @param is_front True for the front camera, false for the rear camera.
 * @return Optical frame name matching earth_rover.urdf.xacro.
 */
constexpr const char *camera_optical_frame_id(bool is_front) noexcept {
  return is_front ? "front_camera_optical_frame" : "rear_camera_optical_frame";
}

/**
 * @brief Returns the CameraInfo topic for a rover camera.
 *
 * @param is_front True for the front camera, false for the rear camera.
 * @return CameraInfo topic name matching the image topic namespace.
 */
constexpr const char *camera_info_topic_name(bool is_front) noexcept {
  return is_front ? "camera/front/camera_info" : "camera/rear/camera_info";
}

} // namespace earth_rover_ros
