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

#include "earth_rover_ros/camera_info_utils.hpp"

#include <cmath>

#include "camera_calibration_parsers/parse.hpp"

namespace earth_rover_ros {
namespace {

bool valid_camera_info(const sensor_msgs::msg::CameraInfo &info) {
  if (info.width == 0 || info.height == 0) {
    return false;
  }
  if (info.distortion_model.empty() || info.d.size() < 4) {
    return false;
  }
  return std::isfinite(info.k[0]) && info.k[0] > 0.0 &&
         std::isfinite(info.k[4]) && info.k[4] > 0.0;
}

} // namespace

bool load_camera_info_file(const std::string &path_or_url,
                           sensor_msgs::msg::CameraInfo &info) {
  std::string path = path_or_url;
  if (path.rfind("file://", 0) == 0) {
    path = path.substr(7);
  }
  if (path.empty()) {
    return false;
  }

  std::string camera_name;
  sensor_msgs::msg::CameraInfo loaded;
  if (!camera_calibration_parsers::readCalibration(path, camera_name, loaded) ||
      !valid_camera_info(loaded)) {
    return false;
  }

  info = loaded;
  return true;
}

bool prepare_camera_info(const sensor_msgs::msg::CameraInfo &calibration,
                         const builtin_interfaces::msg::Time &stamp,
                         const std::string &frame_id, uint32_t image_width,
                         uint32_t image_height,
                         sensor_msgs::msg::CameraInfo &info) {
  if (!valid_camera_info(calibration) || calibration.width != image_width ||
      calibration.height != image_height) {
    return false;
  }

  info = calibration;
  info.header.stamp = stamp;
  info.header.frame_id = frame_id;
  return true;
}

} // namespace earth_rover_ros
