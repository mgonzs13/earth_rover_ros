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

#include <algorithm>
#include <chrono>
#include <cstdint>
#include <vector>

#include <gtest/gtest.h>

#include "AgoraMediaBase.h"
#include "earth_rover_msgs/msg/audio_chunk.hpp"
#include "earth_rover_ros/audio_utils.hpp"

using namespace std::chrono_literals;

using earth_rover_ros::MicrophoneUidFilter;
using earth_rover_ros::PcmFrame;
using earth_rover_ros::SpeakerPcmQueue;
using earth_rover_ros::audio_chunk_is_valid;
using earth_rover_ros::audio_frame_to_chunk;
using earth_rover_ros::make_silence_chunk;
using earth_rover_ros::valid_audio_format;

TEST(AudioUtils, ValidatesSupportedAudioFormat) {
  EXPECT_TRUE(valid_audio_format(48000, 1, 480));
  EXPECT_TRUE(valid_audio_format(44100, 2, 882));
  EXPECT_FALSE(valid_audio_format(0, 1, 480));
  EXPECT_FALSE(valid_audio_format(12345, 1, 123));
  EXPECT_FALSE(valid_audio_format(48000, 3, 480));
  EXPECT_FALSE(valid_audio_format(48000, 2, 3));
  EXPECT_FALSE(valid_audio_format(48000, 1, 0));
}

TEST(AudioUtils, ConvertsPcm16AudioFrameToChunk) {
  std::vector<int16_t> samples = {1, -2, 3, -4};
  agora::media::IAudioFrameObserverBase::AudioFrame frame;
  frame.type = agora::media::IAudioFrameObserverBase::FRAME_TYPE_PCM16;
  frame.bytesPerSample = agora::rtc::TWO_BYTES_PER_SAMPLE;
  frame.channels = 1;
  frame.samplesPerSec = 48000;
  frame.samplesPerChannel = 4;
  frame.buffer = samples.data();
  earth_rover_msgs::msg::AudioChunk chunk;
  ASSERT_TRUE(audio_frame_to_chunk(frame, chunk));
  EXPECT_EQ(chunk.sample_rate, 48000u);
  EXPECT_EQ(chunk.channels, 1u);
  EXPECT_EQ(chunk.samples, samples);
}

TEST(AudioUtils, RejectsInvalidAudioFrames) {
  earth_rover_msgs::msg::AudioChunk chunk;
  agora::media::IAudioFrameObserverBase::AudioFrame frame;
  frame.type = agora::media::IAudioFrameObserverBase::FRAME_TYPE_PCM16;
  frame.bytesPerSample = agora::rtc::TWO_BYTES_PER_SAMPLE;
  frame.channels = 1;
  frame.samplesPerSec = 48000;
  frame.samplesPerChannel = 0;
  EXPECT_FALSE(audio_frame_to_chunk(frame, chunk));
  frame.samplesPerChannel = 4;
  frame.buffer = nullptr;
  EXPECT_FALSE(audio_frame_to_chunk(frame, chunk));
}

TEST(AudioUtils, ValidatesAudioChunks) {
  earth_rover_msgs::msg::AudioChunk chunk;
  chunk.sample_rate = 48000;
  chunk.channels = 1;
  chunk.samples = {1, 2};
  EXPECT_TRUE(audio_chunk_is_valid(chunk));
  chunk.samples = {1, 2, 3};
  chunk.channels = 2;
  EXPECT_FALSE(audio_chunk_is_valid(chunk));
  chunk.samples = {1, 2, 3, 4};
  chunk.sample_rate = 12345;
  EXPECT_FALSE(audio_chunk_is_valid(chunk));
}

TEST(AudioUtils, PrefersFrontMicrophoneUidAndFallsBackAfterIdle) {
  MicrophoneUidFilter filter(1000ms);
  const auto t0 = std::chrono::steady_clock::time_point{};
  EXPECT_TRUE(filter.accept("1001", t0));
  EXPECT_TRUE(filter.accept("1000", t0));
  EXPECT_FALSE(filter.accept("2000", t0));
  EXPECT_FALSE(filter.accept("1001", t0 + 500ms));
  EXPECT_TRUE(filter.accept("1001", t0 + 1500ms));
}

TEST(AudioUtils, SpeakerQueueSplitsChunksInto10msFrames) {
  SpeakerPcmQueue queue;
  earth_rover_msgs::msg::AudioChunk chunk;
  chunk.sample_rate = 48000;
  chunk.channels = 1;
  chunk.samples.assign(500, 7);
  ASSERT_TRUE(queue.push(chunk));
  PcmFrame frame;
  ASSERT_TRUE(queue.pop_10ms_frame(frame));
  EXPECT_EQ(frame.sample_rate, 48000u);
  EXPECT_EQ(frame.channels, 1u);
  EXPECT_EQ(frame.samples.size(), 480u);
  EXPECT_FALSE(queue.pop_10ms_frame(frame));
  ASSERT_TRUE(queue.pop_partial_frame(frame));
  EXPECT_EQ(frame.samples.size(), 20u);
  EXPECT_FALSE(queue.pop_10ms_frame(frame));
  EXPECT_FALSE(queue.pop_partial_frame(frame));
}

TEST(AudioUtils, SpeakerQueueBuffersSubTenMillisecondChunks) {
  SpeakerPcmQueue queue;
  earth_rover_msgs::msg::AudioChunk chunk;
  chunk.sample_rate = 48000;
  chunk.channels = 1;
  chunk.samples.assign(240, 1);
  ASSERT_TRUE(queue.push(chunk));
  EXPECT_FALSE(queue.has_full_frame());
  EXPECT_FALSE(queue.empty());
  PcmFrame frame;
  EXPECT_FALSE(queue.pop_10ms_frame(frame));

  chunk.samples.assign(240, 2);
  ASSERT_TRUE(queue.push(chunk));
  EXPECT_TRUE(queue.has_full_frame());
  ASSERT_TRUE(queue.pop_10ms_frame(frame));
  ASSERT_EQ(frame.samples.size(), 480u);
  EXPECT_TRUE(std::all_of(frame.samples.begin(), frame.samples.begin() + 240,
                          [](int16_t value) { return value == 1; }));
  EXPECT_TRUE(std::all_of(frame.samples.begin() + 240, frame.samples.end(),
                          [](int16_t value) { return value == 2; }));
  EXPECT_TRUE(queue.empty());
}

TEST(AudioUtils, SpeakerQueueRejectsMidStreamFormatChangeUntilDrained) {
  SpeakerPcmQueue queue;
  earth_rover_msgs::msg::AudioChunk chunk;
  chunk.sample_rate = 48000;
  chunk.channels = 1;
  chunk.samples.assign(480, 1);
  ASSERT_TRUE(queue.push(chunk));
  chunk.sample_rate = 16000;
  chunk.samples.assign(160, 2);
  EXPECT_FALSE(queue.push(chunk));
  PcmFrame frame;
  ASSERT_TRUE(queue.pop_10ms_frame(frame));
  EXPECT_TRUE(queue.push(chunk));
}

TEST(AudioUtils, SpeakerQueueDropsOldestAudioWhenOverCapacity) {
  SpeakerPcmQueue queue(20ms);
  earth_rover_msgs::msg::AudioChunk chunk;
  chunk.sample_rate = 48000;
  chunk.channels = 1;
  chunk.samples.assign(480, 1);
  bool dropped = false;
  ASSERT_TRUE(queue.push(chunk, &dropped));
  EXPECT_FALSE(dropped);
  chunk.samples.assign(480, 2);
  ASSERT_TRUE(queue.push(chunk, &dropped));
  EXPECT_FALSE(dropped);
  chunk.samples.assign(480, 3);
  ASSERT_TRUE(queue.push(chunk, &dropped));
  EXPECT_TRUE(dropped);
  PcmFrame frame;
  ASSERT_TRUE(queue.pop_10ms_frame(frame));
  EXPECT_EQ(frame.samples.front(), 2);
}

TEST(AudioUtils, SpeakerQueueReportsFrontFormat) {
  SpeakerPcmQueue queue;
  earth_rover_msgs::msg::AudioChunk chunk;
  chunk.sample_rate = 16000;
  chunk.channels = 2;
  chunk.samples.assign(320, 0);
  ASSERT_TRUE(queue.push(chunk));
  uint32_t rate = 0;
  uint8_t channels = 0;
  ASSERT_TRUE(queue.front_format(rate, channels));
  EXPECT_EQ(rate, 16000u);
  EXPECT_EQ(channels, 2u);
}

TEST(AudioUtils, BuildsTenMillisecondsOfSilence) {
  const auto chunk = make_silence_chunk(48000, 1);
  EXPECT_EQ(chunk.sample_rate, 48000u);
  EXPECT_EQ(chunk.channels, 1u);
  EXPECT_EQ(chunk.samples.size(), 480u);
  EXPECT_TRUE(std::all_of(chunk.samples.begin(), chunk.samples.end(),
                          [](int16_t sample) { return sample == 0; }));
}
