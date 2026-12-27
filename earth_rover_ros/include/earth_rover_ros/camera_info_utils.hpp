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
