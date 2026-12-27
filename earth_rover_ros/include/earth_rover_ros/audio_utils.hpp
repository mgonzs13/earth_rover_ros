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

#include <chrono>
#include <cstddef>
#include <cstdint>
#include <deque>
#include <vector>

#include "AgoraMediaBase.h"
#include "earth_rover_msgs/msg/audio_chunk.hpp"

namespace earth_rover_ros {

struct PcmFrame {
  uint32_t sample_rate = 0;
  uint8_t channels = 0;
  std::vector<int16_t> samples;
};

bool valid_audio_format(uint32_t sample_rate, uint8_t channels,
                        size_t sample_count);

bool audio_frame_to_chunk(
    const agora::media::IAudioFrameObserverBase::AudioFrame &frame,
    earth_rover_msgs::msg::AudioChunk &chunk);

bool audio_chunk_is_valid(const earth_rover_msgs::msg::AudioChunk &chunk);

earth_rover_msgs::msg::AudioChunk make_silence_chunk(uint32_t sample_rate,
                                                     uint8_t channels);

class MicrophoneUidFilter {
public:
  explicit MicrophoneUidFilter(std::chrono::milliseconds front_idle_timeout =
                                   std::chrono::milliseconds(1000));

  bool accept(const char *uid, std::chrono::steady_clock::time_point now);
  void reset();

private:
  std::chrono::milliseconds front_idle_timeout_;
  std::chrono::steady_clock::time_point last_front_{};
  bool front_seen_{false};
};

class SpeakerPcmQueue {
public:
  explicit SpeakerPcmQueue(
      std::chrono::milliseconds max_buffer = std::chrono::milliseconds(30000));

  bool push(const earth_rover_msgs::msg::AudioChunk &chunk,
            bool *dropped = nullptr);
  bool pop_10ms_frame(PcmFrame &frame);
  bool pop_partial_frame(PcmFrame &frame);
  bool has_full_frame() const;
  bool front_format(uint32_t &sample_rate, uint8_t &channels) const;
  bool empty() const;
  void clear();

private:
  bool extract_frame(PcmFrame &frame, size_t target_samples);

  struct Segment {
    uint32_t sample_rate = 0;
    uint8_t channels = 0;
    std::vector<int16_t> samples;
    size_t offset = 0;
  };

  std::chrono::milliseconds max_buffer_;
  std::deque<Segment> segments_;
  size_t buffered_frames_{0};
  uint32_t sample_rate_{0};
  uint8_t channels_{0};
};

} // namespace earth_rover_ros
