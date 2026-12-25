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
  explicit MicrophoneUidFilter(
      std::chrono::milliseconds front_idle_timeout =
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
