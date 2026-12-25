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

#include "earth_rover_ros/audio_utils.hpp"

#include <algorithm>
#include <cstring>

namespace earth_rover_ros {

namespace {

bool supported_sample_rate(uint32_t sample_rate) {
  switch (sample_rate) {
  case 8000:
  case 16000:
  case 32000:
  case 44100:
  case 48000:
    return true;
  default:
    return false;
  }
}

} // namespace

bool valid_audio_format(uint32_t sample_rate, uint8_t channels,
                        size_t sample_count) {
  if (!supported_sample_rate(sample_rate) || channels < 1 || channels > 2 ||
      sample_count == 0 || sample_count % channels != 0) {
    return false;
  }
  return true;
}

bool audio_frame_to_chunk(
    const agora::media::IAudioFrameObserverBase::AudioFrame &frame,
    earth_rover_msgs::msg::AudioChunk &chunk) {
  if (frame.type !=
          agora::media::IAudioFrameObserverBase::FRAME_TYPE_PCM16 ||
      frame.bytesPerSample != agora::rtc::TWO_BYTES_PER_SAMPLE ||
      frame.samplesPerChannel <= 0 || frame.samplesPerSec <= 0 ||
      frame.channels < 1 || frame.channels > 2 || frame.buffer == nullptr) {
    return false;
  }

  const uint32_t sample_rate = static_cast<uint32_t>(frame.samplesPerSec);
  const uint8_t channels = static_cast<uint8_t>(frame.channels);
  const size_t sample_count =
      static_cast<size_t>(frame.samplesPerChannel) * channels;
  if (!valid_audio_format(sample_rate, channels, sample_count)) {
    return false;
  }

  chunk.sample_rate = sample_rate;
  chunk.channels = channels;
  chunk.samples.resize(sample_count);
  std::memcpy(chunk.samples.data(), frame.buffer,
              sample_count * sizeof(int16_t));
  return true;
}

bool audio_chunk_is_valid(const earth_rover_msgs::msg::AudioChunk &chunk) {
  return valid_audio_format(chunk.sample_rate, chunk.channels,
                            chunk.samples.size());
}

earth_rover_msgs::msg::AudioChunk make_silence_chunk(uint32_t sample_rate,
                                                     uint8_t channels) {
  earth_rover_msgs::msg::AudioChunk chunk;
  chunk.sample_rate = sample_rate;
  chunk.channels = channels;
  if (valid_audio_format(sample_rate, channels,
                         sample_rate / 100 * channels)) {
    chunk.samples.assign(static_cast<size_t>(sample_rate / 100) * channels, 0);
  }
  return chunk;
}

MicrophoneUidFilter::MicrophoneUidFilter(
    std::chrono::milliseconds front_idle_timeout)
    : front_idle_timeout_(front_idle_timeout) {}

bool MicrophoneUidFilter::accept(const char *uid,
                                 std::chrono::steady_clock::time_point now) {
  if (uid == nullptr) {
    return false;
  }

  if (std::strcmp(uid, "1000") == 0) {
    front_seen_ = true;
    last_front_ = now;
    return true;
  }

  if (std::strcmp(uid, "1001") == 0) {
    if (!front_seen_) {
      return true;
    }
    return now - last_front_ >= front_idle_timeout_;
  }

  return false;
}

void MicrophoneUidFilter::reset() {
  front_seen_ = false;
  last_front_ = std::chrono::steady_clock::time_point{};
}

SpeakerPcmQueue::SpeakerPcmQueue(std::chrono::milliseconds max_buffer)
    : max_buffer_(max_buffer) {}

bool SpeakerPcmQueue::push(const earth_rover_msgs::msg::AudioChunk &chunk,
                           bool *dropped) {
  if (dropped != nullptr) {
    *dropped = false;
  }
  if (!audio_chunk_is_valid(chunk)) {
    return false;
  }

  if (!segments_.empty() && (chunk.sample_rate != sample_rate_ ||
                             chunk.channels != channels_)) {
    return false;
  }

  if (segments_.empty()) {
    sample_rate_ = chunk.sample_rate;
    channels_ = chunk.channels;
    buffered_frames_ = 0;
  }

  Segment segment;
  segment.sample_rate = chunk.sample_rate;
  segment.channels = chunk.channels;
  segment.samples = chunk.samples;
  segments_.push_back(std::move(segment));
  buffered_frames_ += chunk.samples.size() / channels_;

  const size_t max_frames = static_cast<size_t>(
      static_cast<double>(sample_rate_) * max_buffer_.count() / 1000.0);
  bool trimmed = false;
  while (buffered_frames_ > max_frames && !segments_.empty()) {
    trimmed = true;
    Segment &front = segments_.front();
    const size_t available = front.samples.size() - front.offset;
    const size_t remaining_frames = available / front.channels;
    const size_t excess = buffered_frames_ - max_frames;
    if (remaining_frames <= excess) {
      buffered_frames_ -= remaining_frames;
      segments_.pop_front();
    } else {
      front.offset += excess * front.channels;
      buffered_frames_ -= excess;
    }
  }

  if (segments_.empty()) {
    buffered_frames_ = 0;
    sample_rate_ = 0;
    channels_ = 0;
  }
  if (dropped != nullptr) {
    *dropped = trimmed;
  }
  return true;
}

bool SpeakerPcmQueue::has_full_frame() const {
  if (segments_.empty()) {
    return false;
  }
  const size_t required_frames =
      static_cast<size_t>(segments_.front().sample_rate / 100);
  return buffered_frames_ >= required_frames;
}

bool SpeakerPcmQueue::extract_frame(PcmFrame &frame, size_t target_samples) {
  if (segments_.empty()) {
    return false;
  }

  const uint32_t sample_rate = segments_.front().sample_rate;
  const uint8_t channels = segments_.front().channels;
  frame.sample_rate = sample_rate;
  frame.channels = channels;
  frame.samples.clear();
  frame.samples.reserve(target_samples);

  while (!segments_.empty() && frame.samples.size() < target_samples) {
    Segment &front = segments_.front();
    const size_t available = front.samples.size() - front.offset;
    const size_t needed = target_samples - frame.samples.size();
    const size_t take = std::min(available, needed);
    frame.samples.insert(frame.samples.end(),
                         front.samples.begin() + front.offset,
                         front.samples.begin() + front.offset + take);
    front.offset += take;
    buffered_frames_ -= take / front.channels;
    if (front.offset >= front.samples.size()) {
      segments_.pop_front();
    }
  }

  if (segments_.empty()) {
    buffered_frames_ = 0;
    sample_rate_ = 0;
    channels_ = 0;
  }
  return true;
}

bool SpeakerPcmQueue::pop_10ms_frame(PcmFrame &frame) {
  if (!has_full_frame()) {
    return false;
  }
  const size_t target_samples =
      static_cast<size_t>(segments_.front().sample_rate / 100) *
      segments_.front().channels;
  return extract_frame(frame, target_samples);
}

bool SpeakerPcmQueue::pop_partial_frame(PcmFrame &frame) {
  if (segments_.empty()) {
    return false;
  }
  const size_t target_samples =
      static_cast<size_t>(segments_.front().sample_rate / 100) *
      segments_.front().channels;
  return extract_frame(frame, target_samples);
}

bool SpeakerPcmQueue::front_format(uint32_t &sample_rate,
                                   uint8_t &channels) const {
  if (segments_.empty()) {
    return false;
  }
  sample_rate = segments_.front().sample_rate;
  channels = segments_.front().channels;
  return true;
}

bool SpeakerPcmQueue::empty() const { return segments_.empty(); }

void SpeakerPcmQueue::clear() {
  segments_.clear();
  buffered_frames_ = 0;
  sample_rate_ = 0;
  channels_ = 0;
}

} // namespace earth_rover_ros
