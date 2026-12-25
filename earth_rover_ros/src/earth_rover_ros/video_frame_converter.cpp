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

#include "earth_rover_ros/video_frame_converter.hpp"

#include <algorithm>

namespace earth_rover_ros {

namespace {

inline uint8_t clamp_uint8(int value) {
  return static_cast<uint8_t>(std::clamp(value, 0, 255));
}

inline void destination_coordinates(int x, int y, int width, int height,
                                    int rotation, int &dst_x, int &dst_y) {
  switch (rotation) {
  case 90:
    dst_x = height - 1 - y;
    dst_y = x;
    break;
  case 180:
    dst_x = width - 1 - x;
    dst_y = height - 1 - y;
    break;
  case 270:
    dst_x = y;
    dst_y = width - 1 - x;
    break;
  default:
    dst_x = x;
    dst_y = y;
    break;
  }
}

inline void write_rgb_pixel(RgbImage &image, int x, int y, int width,
                            int height, int rotation, uint8_t red,
                            uint8_t green, uint8_t blue) {
  int dst_x = 0;
  int dst_y = 0;
  destination_coordinates(x, y, width, height, rotation, dst_x, dst_y);
  const size_t offset = (static_cast<size_t>(dst_y) * image.width + dst_x) * 3u;
  image.data[offset] = red;
  image.data[offset + 1] = green;
  image.data[offset + 2] = blue;
}

inline bool yuv_to_rgb(int y, int u, int v, uint8_t &red, uint8_t &green,
                       uint8_t &blue) {
  const int u_centered = u - 128;
  const int v_centered = v - 128;
  red = clamp_uint8(static_cast<int>(y + 1.402f * v_centered));
  green = clamp_uint8(
      static_cast<int>(y - 0.344136f * u_centered - 0.714136f * v_centered));
  blue = clamp_uint8(static_cast<int>(y + 1.772f * u_centered));
  return true;
}

} // namespace

bool video_frame_to_rgb8(const agora::media::base::VideoFrame &frame,
                         RgbImage &image) {
  if (frame.width <= 0 || frame.height <= 0 || frame.yBuffer == nullptr) {
    return false;
  }

  const int rotation = ((frame.rotation % 360) + 360) % 360;
  if (rotation != 0 && rotation != 90 && rotation != 180 && rotation != 270) {
    return false;
  }

  const bool rotate_quarter_turn = rotation == 90 || rotation == 270;
  const int output_width = rotate_quarter_turn ? frame.height : frame.width;
  const int output_height = rotate_quarter_turn ? frame.width : frame.height;

  image.width = output_width;
  image.height = output_height;
  image.data.resize(static_cast<size_t>(output_width) * output_height * 3u);

  const auto type = frame.type;
  if (type == agora::media::base::VIDEO_PIXEL_DEFAULT ||
      type == agora::media::base::VIDEO_PIXEL_I420) {
    if (frame.uBuffer == nullptr || frame.vBuffer == nullptr ||
        frame.yStride <= 0 || frame.uStride <= 0 || frame.vStride <= 0) {
      return false;
    }
    for (int y = 0; y < frame.height; ++y) {
      for (int x = 0; x < frame.width; ++x) {
        const int y_value = frame.yBuffer[y * frame.yStride + x];
        const int chroma_x = x / 2;
        const int chroma_y = y / 2;
        const int u_value = frame.uBuffer[chroma_y * frame.uStride + chroma_x];
        const int v_value = frame.vBuffer[chroma_y * frame.vStride + chroma_x];
        uint8_t red = 0;
        uint8_t green = 0;
        uint8_t blue = 0;
        yuv_to_rgb(y_value, u_value, v_value, red, green, blue);
        write_rgb_pixel(image, x, y, frame.width, frame.height, rotation, red,
                        green, blue);
      }
    }
    return true;
  }

  if (type == agora::media::base::VIDEO_PIXEL_NV12 ||
      type == agora::media::base::VIDEO_PIXEL_NV21) {
    if (frame.uBuffer == nullptr || frame.yStride <= 0 || frame.uStride <= 0) {
      return false;
    }
    for (int y = 0; y < frame.height; ++y) {
      for (int x = 0; x < frame.width; ++x) {
        const int y_value = frame.yBuffer[y * frame.yStride + x];
        const int chroma_y = y / 2;
        const int chroma_offset = chroma_y * frame.uStride + (x / 2) * 2;
        const int first = frame.uBuffer[chroma_offset];
        const int second = frame.uBuffer[chroma_offset + 1];
        const int u_value =
            type == agora::media::base::VIDEO_PIXEL_NV12 ? first : second;
        const int v_value =
            type == agora::media::base::VIDEO_PIXEL_NV12 ? second : first;
        uint8_t red = 0;
        uint8_t green = 0;
        uint8_t blue = 0;
        yuv_to_rgb(y_value, u_value, v_value, red, green, blue);
        write_rgb_pixel(image, x, y, frame.width, frame.height, rotation, red,
                        green, blue);
      }
    }
    return true;
  }

  if (type == agora::media::base::VIDEO_PIXEL_RGBA ||
      type == agora::media::base::VIDEO_PIXEL_BGRA) {
    const int stride = frame.yStride > 0 ? frame.yStride : frame.width * 4;
    if (stride < frame.width * 4) {
      return false;
    }
    for (int y = 0; y < frame.height; ++y) {
      for (int x = 0; x < frame.width; ++x) {
        const uint8_t *pixel = frame.yBuffer + y * stride + x * 4;
        const uint8_t red =
            type == agora::media::base::VIDEO_PIXEL_RGBA ? pixel[0] : pixel[2];
        const uint8_t green = pixel[1];
        const uint8_t blue =
            type == agora::media::base::VIDEO_PIXEL_RGBA ? pixel[2] : pixel[0];
        write_rgb_pixel(image, x, y, frame.width, frame.height, rotation, red,
                        green, blue);
      }
    }
    return true;
  }

  return false;
}

} // namespace earth_rover_ros
