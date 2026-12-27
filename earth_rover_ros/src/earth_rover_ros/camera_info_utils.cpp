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
  if (!valid_camera_info(calibration) ||
      calibration.width != image_width ||
      calibration.height != image_height) {
    return false;
  }

  info = calibration;
  info.header.stamp = stamp;
  info.header.frame_id = frame_id;
  return true;
}

} // namespace earth_rover_ros
