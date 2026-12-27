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
