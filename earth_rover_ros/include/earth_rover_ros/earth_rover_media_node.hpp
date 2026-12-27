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

#include <atomic>
#include <chrono>
#include <condition_variable>
#include <memory>
#include <mutex>
#include <string>
#include <thread>
#include <vector>

#include <nlohmann/json.hpp>

#include <rclcpp/rclcpp.hpp>
#include <rclcpp_lifecycle/lifecycle_node.hpp>
#include <sensor_msgs/msg/camera_info.hpp>
#include <sensor_msgs/msg/image.hpp>

#include <earth_rover_msgs/msg/audio_chunk.hpp>

#include "agora_rtc_sdk/AgoraMediaBase.h"
#include "agora_rtc_sdk/IAgoraService.h"
#include "agora_rtc_sdk/NGIAgoraAudioTrack.h"
#include "agora_rtc_sdk/NGIAgoraLocalUser.h"
#include "agora_rtc_sdk/NGIAgoraMediaNode.h"
#include "agora_rtc_sdk/NGIAgoraMediaNodeFactory.h"
#include "agora_rtc_sdk/NGIAgoraRtcConnection.h"
#include "agora_rtc_sdk/NGIAgoraVideoTrack.h"
#include "earth_rover_ros/audio_utils.hpp"

class EarthRoverMediaNode : public rclcpp_lifecycle::LifecycleNode,
                            public agora::media::IVideoEncodedFrameObserver,
                            public agora::rtc::IVideoFrameObserver2,
                            public agora::media::IAudioFrameObserverBase {

public:
  EarthRoverMediaNode();
  ~EarthRoverMediaNode() override;

  /**
   * @brief Callback for the "configure" lifecycle transition.
   *
   * This method is called when the node transitions to the "configured" state.
   *
   * @param state The current lifecycle state.
   * @return The result of the transition, indicating success or failure.
   */
  rclcpp_lifecycle::node_interfaces::LifecycleNodeInterface::CallbackReturn
  on_configure(const rclcpp_lifecycle::State &state);

  /**
   * @brief Callback for the "activate" lifecycle transition.
   *
   * This method is called when the node transitions to the "active" state.
   *
   * @param state The current lifecycle state.
   * @return The result of the transition, indicating success or failure.
   */
  rclcpp_lifecycle::node_interfaces::LifecycleNodeInterface::CallbackReturn
  on_activate(const rclcpp_lifecycle::State &state);

  /**
   * @brief Callback for the "deactivate" lifecycle transition.
   *
   * This method is called when the node transitions to the "inactive" state.
   *
   * @param state The current lifecycle state.
   * @return The result of the transition, indicating success or failure.
   */
  rclcpp_lifecycle::node_interfaces::LifecycleNodeInterface::CallbackReturn
  on_deactivate(const rclcpp_lifecycle::State &state);

  /**
   * @brief Callback for the "cleanup" lifecycle transition.
   *
   * This method is called when the node transitions to the "cleaned up" state.
   *
   * @param state The current lifecycle state.
   * @return The result of the transition, indicating success or failure.
   */
  rclcpp_lifecycle::node_interfaces::LifecycleNodeInterface::CallbackReturn
  on_cleanup(const rclcpp_lifecycle::State &state);

  /**
   * @brief Callback for the "shutdown" lifecycle transition.
   *
   * This method is called when the node transitions to the "shutdown" state.
   *
   * @param state The current lifecycle state.
   * @return The result of the transition, indicating success or failure.
   */
  rclcpp_lifecycle::node_interfaces::LifecycleNodeInterface::CallbackReturn
  on_shutdown(const rclcpp_lifecycle::State &state);

  bool onEncodedVideoFrameReceived(
      agora::rtc::uid_t uid, const uint8_t *imageBuffer, size_t length,
      const agora::rtc::EncodedVideoFrameInfo &videoEncodedFrameInfo) override;

  void onFrame(const char *channelId, agora::user_id_t remoteUid,
               const agora::media::base::VideoFrame *frame) override;

  bool onPlaybackAudioFrameBeforeMixing(const char *channelId,
                                        agora::media::base::user_id_t userId,
                                        AudioFrame &audioFrame) override;
  bool onRecordAudioFrame(const char *channelId,
                          AudioFrame &audioFrame) override;
  bool onPlaybackAudioFrame(const char *channelId,
                            AudioFrame &audioFrame) override;
  bool onMixedAudioFrame(const char *channelId,
                         AudioFrame &audioFrame) override;
  bool onEarMonitoringAudioFrame(AudioFrame &audioFrame) override;
  int getObservedAudioFramePosition() override;
  AudioParams getPlaybackAudioParams() override;
  AudioParams getRecordAudioParams() override;
  AudioParams getMixedAudioParams() override;
  AudioParams getEarMonitoringAudioParams() override;

private:
  void cleanup_agora_and_audio();
  void speaker_audio_callback(
      const earth_rover_msgs::msg::AudioChunk::SharedPtr msg);
  void speaker_worker_loop();
  void stop_speaker_worker();
  bool ensure_speaker_track();
  void unpublish_speaker_track();

  std::string agora_app_id_;
  std::string agora_user_id_;
  std::string agora_token_;
  std::string agora_channel_name_;
  std::string agora_bot_uid_;
  agora::base::IAgoraService *agora_service_;
  agora::agora_refptr<agora::rtc::IRtcConnection> connection_;

  std::mutex image_mutex_;
  rclcpp::Publisher<sensor_msgs::msg::Image>::SharedPtr front_image_pub_;
  rclcpp::Publisher<sensor_msgs::msg::Image>::SharedPtr rear_image_pub_;
  rclcpp::Publisher<sensor_msgs::msg::CameraInfo>::SharedPtr
      front_camera_info_pub_;
  rclcpp::Publisher<sensor_msgs::msg::CameraInfo>::SharedPtr
      rear_camera_info_pub_;
  sensor_msgs::msg::CameraInfo front_calibration_;
  sensor_msgs::msg::CameraInfo rear_calibration_;
  bool front_calibration_enabled_{false};
  bool rear_calibration_enabled_{false};

  uint32_t audio_sample_rate_{48000};
  uint8_t audio_channels_{1};
  std::mutex audio_mutex_;
  rclcpp::Publisher<earth_rover_msgs::msg::AudioChunk>::SharedPtr mic_pub_;
  earth_rover_ros::MicrophoneUidFilter microphone_uid_filter_;

  rclcpp::Subscription<earth_rover_msgs::msg::AudioChunk>::SharedPtr
      speaker_sub_;
  std::mutex speaker_mutex_;
  std::condition_variable speaker_cv_;
  earth_rover_ros::SpeakerPcmQueue speaker_queue_;
  bool speaker_stop_{false};
  std::thread speaker_worker_;
  agora::agora_refptr<agora::rtc::IMediaNodeFactory> media_node_factory_;
  agora::agora_refptr<agora::rtc::IAudioPcmDataSender> speaker_sender_;
  agora::agora_refptr<agora::rtc::ILocalAudioTrack> speaker_track_;
};
