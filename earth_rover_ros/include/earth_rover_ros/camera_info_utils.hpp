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

#include <string>

#include <builtin_interfaces/msg/time.hpp>
#include <sensor_msgs/msg/camera_info.hpp>

namespace earth_rover_ros {

/**
 * @brief Loads a camera calibration file into a CameraInfo message.
 *
 * Accepts an absolute path or a file:// URL. Empty, missing, malformed, or
 * uncalibrated files are rejected.
 */
bool load_camera_info_file(const std::string &path_or_url,
                           sensor_msgs::msg::CameraInfo &info);

/**
 * @brief Copies calibration into a CameraInfo stamped for an image frame.
 *
 * Returns false when the calibration is invalid or its image dimensions do
 * not match the image being published.
 */
bool prepare_camera_info(const sensor_msgs::msg::CameraInfo &calibration,
                         const builtin_interfaces::msg::Time &stamp,
                         const std::string &frame_id, uint32_t image_width,
                         uint32_t image_height,
                         sensor_msgs::msg::CameraInfo &info);

} // namespace earth_rover_ros
