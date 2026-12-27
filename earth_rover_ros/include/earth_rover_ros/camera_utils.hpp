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
