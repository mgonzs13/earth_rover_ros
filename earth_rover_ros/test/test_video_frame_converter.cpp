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

#include <cstdint>
#include <vector>

#include <gtest/gtest.h>

#include "agora_rtc_sdk/AgoraMediaBase.h"
#include "earth_rover_ros/video_frame_converter.hpp"

namespace {

using agora::media::base::VideoFrame;
using earth_rover_ros::RgbImage;
using earth_rover_ros::video_frame_to_rgb8;

VideoFrame make_i420_frame(int width, int height,
                           const std::vector<uint8_t> &y_values,
                           std::vector<uint8_t> &y_storage,
                           std::vector<uint8_t> &u_storage,
                           std::vector<uint8_t> &v_storage, uint8_t u = 128,
                           uint8_t v = 128) {
  const int chroma_width = (width + 1) / 2;
  const int chroma_height = (height + 1) / 2;

  y_storage = y_values;
  u_storage.assign(static_cast<size_t>(chroma_width * chroma_height), u);
  v_storage.assign(static_cast<size_t>(chroma_width * chroma_height), v);

  VideoFrame frame;
  frame.type = agora::media::base::VIDEO_PIXEL_I420;
  frame.width = width;
  frame.height = height;
  frame.yStride = width;
  frame.uStride = chroma_width;
  frame.vStride = chroma_width;
  frame.yBuffer = y_storage.data();
  frame.uBuffer = u_storage.data();
  frame.vBuffer = v_storage.data();
  frame.rotation = 0;
  return frame;
}

TEST(VideoFrameConverter, ConvertsI420ToRgb8) {
  std::vector<uint8_t> y, u, v;
  VideoFrame frame = make_i420_frame(2, 2, {128, 128, 128, 128}, y, u, v);

  RgbImage image;
  ASSERT_TRUE(video_frame_to_rgb8(frame, image));
  ASSERT_EQ(image.width, 2);
  ASSERT_EQ(image.height, 2);
  ASSERT_EQ(image.data.size(), 2u * 2u * 3u);
  for (uint8_t pixel : image.data) {
    EXPECT_EQ(pixel, 128);
  }
}

TEST(VideoFrameConverter, AppliesClockwiseRotation) {
  std::vector<uint8_t> y, u, v;
  VideoFrame frame =
      make_i420_frame(2, 4, {10, 20, 30, 40, 50, 60, 70, 80}, y, u, v);

  frame.rotation = 90;
  RgbImage rotated_90;
  ASSERT_TRUE(video_frame_to_rgb8(frame, rotated_90));
  ASSERT_EQ(rotated_90.width, 4);
  ASSERT_EQ(rotated_90.height, 2);
  const std::vector<uint8_t> expected_90 = {70, 50, 30, 10, 80, 60, 40, 20};
  for (size_t i = 0; i < expected_90.size(); ++i) {
    EXPECT_EQ(rotated_90.data[i * 3], expected_90[i]);
    EXPECT_EQ(rotated_90.data[i * 3 + 1], expected_90[i]);
    EXPECT_EQ(rotated_90.data[i * 3 + 2], expected_90[i]);
  }

  frame.rotation = 270;
  RgbImage rotated_270;
  ASSERT_TRUE(video_frame_to_rgb8(frame, rotated_270));
  ASSERT_EQ(rotated_270.width, 4);
  ASSERT_EQ(rotated_270.height, 2);
  const std::vector<uint8_t> expected_270 = {20, 40, 60, 80, 10, 30, 50, 70};
  for (size_t i = 0; i < expected_270.size(); ++i) {
    EXPECT_EQ(rotated_270.data[i * 3], expected_270[i]);
    EXPECT_EQ(rotated_270.data[i * 3 + 1], expected_270[i]);
    EXPECT_EQ(rotated_270.data[i * 3 + 2], expected_270[i]);
  }
}

TEST(VideoFrameConverter, ConvertsRgbaAndBgraToRgb8) {
  std::vector<uint8_t> pixels = {255, 0, 0, 255, 0, 255, 0, 255};
  VideoFrame frame;
  frame.width = 2;
  frame.height = 1;
  frame.yStride = 8;
  frame.yBuffer = pixels.data();

  frame.type = agora::media::base::VIDEO_PIXEL_RGBA;
  RgbImage rgba_image;
  ASSERT_TRUE(video_frame_to_rgb8(frame, rgba_image));
  const std::vector<uint8_t> expected_rgba = {255, 0, 0, 0, 255, 0};
  EXPECT_EQ(rgba_image.data, expected_rgba);

  std::vector<uint8_t> bgra_pixels = {0, 0, 255, 255, 0, 255, 0, 255};
  frame.type = agora::media::base::VIDEO_PIXEL_BGRA;
  frame.yBuffer = bgra_pixels.data();
  RgbImage bgra_image;
  ASSERT_TRUE(video_frame_to_rgb8(frame, bgra_image));
  EXPECT_EQ(bgra_image.data, expected_rgba);
}

TEST(VideoFrameConverter, ConvertsNv12ToRgb8) {
  std::vector<uint8_t> y_values = {128, 128, 128, 128};
  std::vector<uint8_t> uv_values = {128, 128};

  VideoFrame frame;
  frame.type = agora::media::base::VIDEO_PIXEL_NV12;
  frame.width = 2;
  frame.height = 2;
  frame.yStride = 2;
  frame.uStride = 2;
  frame.yBuffer = y_values.data();
  frame.uBuffer = uv_values.data();

  RgbImage image;
  ASSERT_TRUE(video_frame_to_rgb8(frame, image));
  ASSERT_EQ(image.width, 2);
  ASSERT_EQ(image.height, 2);
  for (uint8_t pixel : image.data) {
    EXPECT_EQ(pixel, 128);
  }
}

TEST(VideoFrameConverter, RejectsUnsupportedOrEmptyFrames) {
  VideoFrame frame;
  frame.type = agora::media::base::VIDEO_TEXTURE_2D;
  frame.width = 2;
  frame.height = 2;
  frame.yBuffer = nullptr;
  RgbImage image;
  EXPECT_FALSE(video_frame_to_rgb8(frame, image));

  frame.type = agora::media::base::VIDEO_PIXEL_I420;
  frame.width = 0;
  frame.height = 0;
  EXPECT_FALSE(video_frame_to_rgb8(frame, image));
}

} // namespace
