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

#include <cstdint>
#include <vector>

#include "agora_rtc_sdk/AgoraMediaBase.h"

namespace earth_rover_ros {

struct RgbImage {
  int width = 0;
  int height = 0;
  std::vector<uint8_t> data;
};

/**
 * @brief Converts an Agora video frame to an rgb8 image.
 *
 * Supports I420, NV12, NV21, RGBA and BGRA frames and applies the frame's
 * clockwise rotation.
 *
 * @param frame The Agora video frame.
 * @param image The converted rgb8 image.
 * @return true on success, false for invalid or unsupported frames.
 */
bool video_frame_to_rgb8(const agora::media::base::VideoFrame &frame,
                         RgbImage &image);

} // namespace earth_rover_ros
