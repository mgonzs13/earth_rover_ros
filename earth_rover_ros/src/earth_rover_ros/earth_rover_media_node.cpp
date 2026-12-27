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
#include <cstring>
#include <filesystem>
#include <utility>

#include <ament_index_cpp/get_package_share_directory.hpp>

#include "agora_rtc_sdk/NGIAgoraRtcConnection.h"
#include "earth_rover_ros/camera_info_utils.hpp"
#include "earth_rover_ros/camera_utils.hpp"
#include "earth_rover_ros/earth_rover_media_node.hpp"
#include "earth_rover_ros/video_frame_converter.hpp"

namespace {
constexpr const char *FRONT_CAMERA_UID = "1000";
constexpr const char *REAR_CAMERA_UID = "1001";

bool uid_equals(agora::user_id_t uid, const char *expected) {
  return uid != nullptr && std::strcmp(uid, expected) == 0;
}

std::string camera_info_config_path(const char *filename) {
  try {
    const auto share_dir =
        ament_index_cpp::get_package_share_directory("earth_rover_ros");
    return (std::filesystem::path(share_dir) / "config" / filename).string();
  } catch (const std::exception &) {
    return "";
  }
}

bool camera_info_file_exists(const std::string &path_or_url) {
  std::string path = path_or_url;
  if (path.rfind("file://", 0) == 0) {
    path = path.substr(7);
  }
  if (path.empty()) {
    return false;
  }
  std::error_code error;
  return std::filesystem::is_regular_file(path, error) && !error;
}

agora::media::IAudioFrameObserverBase::AudioParams
make_audio_params(uint32_t sample_rate, uint8_t channels) {
  return agora::media::IAudioFrameObserverBase::AudioParams(
      static_cast<int>(sample_rate), static_cast<int>(channels),
      agora::rtc::RAW_AUDIO_FRAME_OP_MODE_READ_ONLY,
      static_cast<int>(sample_rate / 100));
}
} // namespace

EarthRoverMediaNode::EarthRoverMediaNode()
    : rclcpp_lifecycle::LifecycleNode("earth_rover_media_node"),
      agora::media::IVideoEncodedFrameObserver(),
      agora::rtc::IVideoFrameObserver2(), agora_service_(nullptr) {

  this->declare_parameter<std::string>("agora_app_id", "");
  this->declare_parameter<std::string>("agora_user_id", "");
  this->declare_parameter<std::string>("agora_rtc_token", "");
  this->declare_parameter<std::string>("agora_channel_name", "");
  this->declare_parameter<std::string>("agora_bot_uid", "");

  this->declare_parameter<int64_t>("audio_sample_rate", 48000);
  this->declare_parameter<int64_t>("audio_channels", 1);

  this->declare_parameter<std::string>(
      "front_camera_info_url",
      camera_info_config_path("front_camera.yaml"));
  this->declare_parameter<std::string>(
      "rear_camera_info_url", camera_info_config_path("rear_camera.yaml"));

  RCLCPP_INFO(this->get_logger(),
              "Earth Rover Media Node has been initialized.");
}

EarthRoverMediaNode::~EarthRoverMediaNode() { this->stop_speaker_worker(); }

void EarthRoverMediaNode::cleanup_agora_and_audio() {
  this->stop_speaker_worker();
  this->unpublish_speaker_track();

  if (this->connection_) {
    auto *local_user = this->connection_->getLocalUser();
    if (local_user != nullptr) {
      local_user->unregisterVideoFrameObserver(this);
      local_user->unregisterAudioFrameObserver(this);
    }
    this->connection_->disconnect();
    this->connection_ = nullptr;
  }

  {
    std::lock_guard<std::mutex> lock(this->image_mutex_);
    this->front_image_pub_.reset();
    this->rear_image_pub_.reset();
    this->front_camera_info_pub_.reset();
    this->rear_camera_info_pub_.reset();
  }

  {
    std::lock_guard<std::mutex> lock(this->audio_mutex_);
    this->mic_pub_.reset();
    this->speaker_sub_.reset();
  }

  {
    std::lock_guard<std::mutex> lock(this->speaker_mutex_);
    this->speaker_queue_.clear();
  }
  this->media_node_factory_.reset();

  if (this->agora_service_) {
    this->agora_service_->release();
    this->agora_service_ = nullptr;
  }
}

rclcpp_lifecycle::node_interfaces::LifecycleNodeInterface::CallbackReturn
EarthRoverMediaNode::on_configure(const rclcpp_lifecycle::State &) {

  RCLCPP_INFO(get_logger(), "[%s] Configuring...", this->get_name());

  this->get_parameter("agora_app_id", this->agora_app_id_);
  this->get_parameter("agora_user_id", this->agora_user_id_);
  this->get_parameter("agora_rtc_token", this->agora_token_);
  this->get_parameter("agora_channel_name", this->agora_channel_name_);
  this->get_parameter("agora_bot_uid", this->agora_bot_uid_);

  int64_t audio_sample_rate = 48000;
  int64_t audio_channels = 1;
  this->get_parameter("audio_sample_rate", audio_sample_rate);
  this->get_parameter("audio_channels", audio_channels);

  if (audio_sample_rate <= 0 ||
      audio_sample_rate > static_cast<int64_t>(UINT32_MAX) ||
      audio_channels < 1 || audio_channels > 2 ||
      !earth_rover_ros::valid_audio_format(
          static_cast<uint32_t>(audio_sample_rate),
          static_cast<uint8_t>(audio_channels),
          static_cast<size_t>(audio_channels))) {
    RCLCPP_ERROR(get_logger(),
                 "Invalid audio configuration: audio_sample_rate=%ld, "
                 "audio_channels=%ld",
                 static_cast<long>(audio_sample_rate),
                 static_cast<long>(audio_channels));
    return rclcpp_lifecycle::node_interfaces::LifecycleNodeInterface::
        CallbackReturn::ERROR;
  }

  this->audio_sample_rate_ = static_cast<uint32_t>(audio_sample_rate);
  this->audio_channels_ = static_cast<uint8_t>(audio_channels);

  std::string front_camera_info_url;
  std::string rear_camera_info_url;
  this->get_parameter("front_camera_info_url", front_camera_info_url);
  this->get_parameter("rear_camera_info_url", rear_camera_info_url);

  {
    std::lock_guard<std::mutex> lock(this->image_mutex_);
    this->front_calibration_ = sensor_msgs::msg::CameraInfo();
    this->rear_calibration_ = sensor_msgs::msg::CameraInfo();
    this->front_calibration_enabled_ = false;
    this->rear_calibration_enabled_ = false;
  }

  sensor_msgs::msg::CameraInfo front_calibration;
  sensor_msgs::msg::CameraInfo rear_calibration;
  const bool front_enabled = camera_info_file_exists(front_camera_info_url);
  const bool rear_enabled = camera_info_file_exists(rear_camera_info_url);

  if (!front_enabled) {
    RCLCPP_INFO(get_logger(),
                "Front camera calibration file not found (%s); CameraInfo "
                "disabled",
                front_camera_info_url.c_str());
  } else if (!earth_rover_ros::load_camera_info_file(front_camera_info_url,
                                                     front_calibration)) {
    RCLCPP_ERROR(get_logger(), "Invalid front camera calibration file: %s",
                 front_camera_info_url.c_str());
    return rclcpp_lifecycle::node_interfaces::LifecycleNodeInterface::
        CallbackReturn::ERROR;
  }
  if (!rear_enabled) {
    RCLCPP_INFO(get_logger(),
                "Rear camera calibration file not found (%s); CameraInfo "
                "disabled",
                rear_camera_info_url.c_str());
  } else if (!earth_rover_ros::load_camera_info_file(rear_camera_info_url,
                                                     rear_calibration)) {
    RCLCPP_ERROR(get_logger(), "Invalid rear camera calibration file: %s",
                 rear_camera_info_url.c_str());
    return rclcpp_lifecycle::node_interfaces::LifecycleNodeInterface::
        CallbackReturn::ERROR;
  }

  {
    std::lock_guard<std::mutex> lock(this->image_mutex_);
    this->front_calibration_ = front_calibration;
    this->rear_calibration_ = rear_calibration;
    this->front_calibration_enabled_ = front_enabled;
    this->rear_calibration_enabled_ = rear_enabled;
  }

  RCLCPP_INFO(get_logger(), "[%s] Configured", this->get_name());

  return rclcpp_lifecycle::node_interfaces::LifecycleNodeInterface::
      CallbackReturn::SUCCESS;
}

rclcpp_lifecycle::node_interfaces::LifecycleNodeInterface::CallbackReturn
EarthRoverMediaNode::on_activate(const rclcpp_lifecycle::State &) {

  RCLCPP_INFO(get_logger(), "[%s] Activating...", this->get_name());

  this->agora_service_ = createAgoraService();
  if (!this->agora_service_) {
    RCLCPP_ERROR(this->get_logger(), "Failed to create Agora service object!");
    return rclcpp_lifecycle::node_interfaces::LifecycleNodeInterface::
        CallbackReturn::ERROR;
  }

  agora::base::AgoraServiceConfiguration config;
  config.enableAudioProcessor = true;
  config.enableAudioDevice = false;
  config.enableVideo = true;
  config.appId = this->agora_app_id_.c_str();
  config.useStringUid = true;
  //   config.serviceObserver = (agora::base::IServiceObserver *)this;
  if (this->agora_service_->initialize(config) < 0) {
    RCLCPP_ERROR(this->get_logger(), "Failed to initialize Agora service!");
    return rclcpp_lifecycle::node_interfaces::LifecycleNodeInterface::
        CallbackReturn::ERROR;
  }

  this->media_node_factory_ = this->agora_service_->createMediaNodeFactory();
  if (!this->media_node_factory_) {
    RCLCPP_ERROR(this->get_logger(),
                 "Failed to create Agora media node factory!");
    this->agora_service_->release();
    this->agora_service_ = nullptr;
    return rclcpp_lifecycle::node_interfaces::LifecycleNodeInterface::
        CallbackReturn::ERROR;
  }

  // Create Agora connection
  agora::rtc::RtcConnectionConfiguration ccfg;
  ccfg.clientRoleType = agora::rtc::CLIENT_ROLE_BROADCASTER;
  ccfg.autoSubscribeAudio = true;
  ccfg.autoSubscribeVideo = true;
  ccfg.enableAudioRecordingOrPlayout = true;
  this->microphone_uid_filter_.reset();
  this->connection_ = this->agora_service_->createRtcConnection(ccfg);
  if (!this->connection_) {
    RCLCPP_ERROR(this->get_logger(), "Failed to creating Agora connection!");
    return rclcpp_lifecycle::node_interfaces::LifecycleNodeInterface::
        CallbackReturn::ERROR;
  }

  // Connect to Agora channel
  if (this->connection_->connect(this->agora_token_.c_str(),
                                 this->agora_channel_name_.c_str(),
                                 this->agora_user_id_.c_str()) < 0) {
    RCLCPP_ERROR(this->get_logger(), "Failed to connect to Agora channel!");
    return rclcpp_lifecycle::node_interfaces::LifecycleNodeInterface::
        CallbackReturn::ERROR;
  }

  {
    std::lock_guard<std::mutex> lock(this->image_mutex_);
    this->front_image_pub_ = this->create_publisher<sensor_msgs::msg::Image>(
        "camera/front/image_raw", 10);
    this->rear_image_pub_ = this->create_publisher<sensor_msgs::msg::Image>(
        "camera/rear/image_raw", 10);
    if (this->front_calibration_enabled_) {
      this->front_camera_info_pub_ =
          this->create_publisher<sensor_msgs::msg::CameraInfo>(
              earth_rover_ros::camera_info_topic_name(true), 10);
    }
    if (this->rear_calibration_enabled_) {
      this->rear_camera_info_pub_ =
          this->create_publisher<sensor_msgs::msg::CameraInfo>(
              earth_rover_ros::camera_info_topic_name(false), 10);
    }
  }

  {
    std::lock_guard<std::mutex> lock(this->audio_mutex_);
    this->mic_pub_ =
        this->create_publisher<earth_rover_msgs::msg::AudioChunk>("audio/mic",
                                                                 10);
    this->speaker_sub_ =
        this->create_subscription<earth_rover_msgs::msg::AudioChunk>(
            "audio/speaker", rclcpp::QoS(10),
            [this](const earth_rover_msgs::msg::AudioChunk::SharedPtr msg) {
              this->speaker_audio_callback(msg);
            });
  }

  auto *local_user = this->connection_->getLocalUser();
  if (local_user == nullptr) {
    RCLCPP_ERROR(this->get_logger(), "Failed to get Agora local user!");
    return rclcpp_lifecycle::node_interfaces::LifecycleNodeInterface::
        CallbackReturn::ERROR;
  }

  if (local_user->registerVideoFrameObserver(this) < 0) {
    RCLCPP_ERROR(this->get_logger(),
                 "Failed to register Agora video frame observer!");
    return rclcpp_lifecycle::node_interfaces::LifecycleNodeInterface::
        CallbackReturn::ERROR;
  }

  if (local_user->setPlaybackAudioFrameBeforeMixingParameters(
          static_cast<size_t>(this->audio_channels_), this->audio_sample_rate_,
          static_cast<int>(this->audio_sample_rate_ / 100)) < 0) {
    RCLCPP_ERROR(this->get_logger(),
                 "Failed to set Agora audio frame parameters!");
    local_user->unregisterVideoFrameObserver(this);
    this->connection_->disconnect();
    this->connection_ = nullptr;
    {
      std::lock_guard<std::mutex> lock(this->image_mutex_);
      this->front_image_pub_.reset();
      this->rear_image_pub_.reset();
      this->front_camera_info_pub_.reset();
      this->rear_camera_info_pub_.reset();
    }
    {
      std::lock_guard<std::mutex> lock(this->audio_mutex_);
      this->mic_pub_.reset();
      this->speaker_sub_.reset();
    }
    this->media_node_factory_.reset();
    this->agora_service_->release();
    this->agora_service_ = nullptr;
    return rclcpp_lifecycle::node_interfaces::LifecycleNodeInterface::
        CallbackReturn::ERROR;
  }

  if (local_user->registerAudioFrameObserver(this) < 0) {
    RCLCPP_ERROR(this->get_logger(),
                 "Failed to register Agora audio frame observer!");
    local_user->unregisterVideoFrameObserver(this);
    this->connection_->disconnect();
    this->connection_ = nullptr;
    {
      std::lock_guard<std::mutex> lock(this->image_mutex_);
      this->front_image_pub_.reset();
      this->rear_image_pub_.reset();
      this->front_camera_info_pub_.reset();
      this->rear_camera_info_pub_.reset();
    }
    {
      std::lock_guard<std::mutex> lock(this->audio_mutex_);
      this->mic_pub_.reset();
      this->speaker_sub_.reset();
    }
    this->media_node_factory_.reset();
    this->agora_service_->release();
    this->agora_service_ = nullptr;
    return rclcpp_lifecycle::node_interfaces::LifecycleNodeInterface::
        CallbackReturn::ERROR;
  }

  {
    std::lock_guard<std::mutex> lock(this->speaker_mutex_);
    this->speaker_stop_ = false;
    this->speaker_queue_.clear();
  }
  this->speaker_worker_ =
      std::thread(&EarthRoverMediaNode::speaker_worker_loop, this);

  RCLCPP_INFO(this->get_logger(), "[%s] Activated", this->get_name());

  return rclcpp_lifecycle::node_interfaces::LifecycleNodeInterface::
      CallbackReturn::SUCCESS;
}

rclcpp_lifecycle::node_interfaces::LifecycleNodeInterface::CallbackReturn
EarthRoverMediaNode::on_deactivate(const rclcpp_lifecycle::State &) {

  RCLCPP_INFO(this->get_logger(), "[%s] Deactivating...", this->get_name());
  this->cleanup_agora_and_audio();
  RCLCPP_INFO(this->get_logger(), "[%s] Deactivated", this->get_name());

  return rclcpp_lifecycle::node_interfaces::LifecycleNodeInterface::
      CallbackReturn::SUCCESS;
}

rclcpp_lifecycle::node_interfaces::LifecycleNodeInterface::CallbackReturn
EarthRoverMediaNode::on_cleanup(const rclcpp_lifecycle::State &) {

  RCLCPP_INFO(this->get_logger(), "[%s] Cleaning up...", this->get_name());
  RCLCPP_INFO(this->get_logger(), "[%s] Cleaned up", this->get_name());

  return rclcpp_lifecycle::node_interfaces::LifecycleNodeInterface::
      CallbackReturn::SUCCESS;
}

rclcpp_lifecycle::node_interfaces::LifecycleNodeInterface::CallbackReturn
EarthRoverMediaNode::on_shutdown(const rclcpp_lifecycle::State &) {

  RCLCPP_INFO(this->get_logger(), "[%s] Shutting down...", this->get_name());
  this->cleanup_agora_and_audio();
  RCLCPP_INFO(this->get_logger(), "[%s] Shuttered down", this->get_name());

  return rclcpp_lifecycle::node_interfaces::LifecycleNodeInterface::
      CallbackReturn::SUCCESS;
}

bool EarthRoverMediaNode::onEncodedVideoFrameReceived(
    agora::rtc::uid_t uid, const uint8_t *imageBuffer, size_t length,
    const agora::rtc::EncodedVideoFrameInfo &videoEncodedFrameInfo) {

  RCLCPP_INFO(this->get_logger(),
              "Received encoded video frame from UID: %u, Length: %zu", uid,
              length);

  return true;
}

void EarthRoverMediaNode::onFrame(const char *, agora::user_id_t remoteUid,
                                  const agora::media::base::VideoFrame *frame) {

  if (frame == nullptr) {
    return;
  }

  const bool is_front = uid_equals(remoteUid, FRONT_CAMERA_UID);
  const bool is_rear = uid_equals(remoteUid, REAR_CAMERA_UID);
  if (!is_front && !is_rear) {
    return;
  }

  rclcpp::Publisher<sensor_msgs::msg::Image>::SharedPtr publisher;
  rclcpp::Publisher<sensor_msgs::msg::CameraInfo>::SharedPtr info_publisher;
  sensor_msgs::msg::CameraInfo calibration;
  {
    std::lock_guard<std::mutex> lock(this->image_mutex_);
    publisher = is_front ? this->front_image_pub_ : this->rear_image_pub_;
    if (is_front && this->front_calibration_enabled_) {
      info_publisher = this->front_camera_info_pub_;
      calibration = this->front_calibration_;
    } else if (!is_front && this->rear_calibration_enabled_) {
      info_publisher = this->rear_camera_info_pub_;
      calibration = this->rear_calibration_;
    }
  }
  if (!publisher) {
    return;
  }

  earth_rover_ros::RgbImage rgb;
  if (!earth_rover_ros::video_frame_to_rgb8(*frame, rgb)) {
    RCLCPP_WARN_THROTTLE(this->get_logger(), *this->get_clock(), 5000,
                         "Unsupported video frame from UID: %s (type: %d)",
                         remoteUid == nullptr ? "<null>" : remoteUid,
                         static_cast<int>(frame->type));
    return;
  }

  // Agora's receive timestamps are receiver-side clocks, not rover capture
  // time, so keep the local receipt time for decoded frames.
  const auto stamp = this->now();
  const char *frame_id = earth_rover_ros::camera_optical_frame_id(is_front);

  sensor_msgs::msg::Image image;
  image.header.stamp = stamp;
  image.header.frame_id = frame_id;
  image.width = static_cast<uint32_t>(rgb.width);
  image.height = static_cast<uint32_t>(rgb.height);
  image.encoding = "rgb8";
  image.is_bigendian = 0;
  image.step = static_cast<uint32_t>(rgb.width * 3);
  image.data = std::move(rgb.data);
  publisher->publish(image);

  if (info_publisher) {
    sensor_msgs::msg::CameraInfo info;
    if (earth_rover_ros::prepare_camera_info(calibration, stamp, frame_id,
                                             image.width, image.height, info)) {
      info_publisher->publish(info);
    } else {
      RCLCPP_WARN_THROTTLE(
          this->get_logger(), *this->get_clock(), 5000,
          "Camera calibration size (%ux%u) does not match %s image size "
          "(%ux%u); not publishing CameraInfo",
          calibration.width, calibration.height, frame_id, image.width,
          image.height);
    }
  }
}

bool EarthRoverMediaNode::onPlaybackAudioFrameBeforeMixing(
    const char *channelId, agora::media::base::user_id_t userId,
    agora::media::IAudioFrameObserverBase::AudioFrame &audioFrame) {
  (void)channelId;
  if (userId == nullptr) {
    return true;
  }

  bool accepted = false;
  {
    std::lock_guard<std::mutex> lock(this->audio_mutex_);
    accepted = this->microphone_uid_filter_.accept(
        userId, std::chrono::steady_clock::now());
  }
  if (!accepted) {
    return true;
  }

  earth_rover_msgs::msg::AudioChunk chunk;
  if (!earth_rover_ros::audio_frame_to_chunk(audioFrame, chunk)) {
    RCLCPP_WARN_THROTTLE(this->get_logger(), *this->get_clock(), 5000,
                         "Ignoring invalid Agora audio frame from UID: %s",
                         userId);
    return true;
  }

  chunk.header.stamp = this->now();
  rclcpp::Publisher<earth_rover_msgs::msg::AudioChunk>::SharedPtr publisher;
  {
    std::lock_guard<std::mutex> lock(this->audio_mutex_);
    publisher = this->mic_pub_;
  }
  if (publisher) {
    publisher->publish(chunk);
  }
  return true;
}

bool EarthRoverMediaNode::onRecordAudioFrame(
    const char *, agora::media::IAudioFrameObserverBase::AudioFrame &) {
  return true;
}

bool EarthRoverMediaNode::onPlaybackAudioFrame(
    const char *, agora::media::IAudioFrameObserverBase::AudioFrame &) {
  return true;
}

bool EarthRoverMediaNode::onMixedAudioFrame(
    const char *, agora::media::IAudioFrameObserverBase::AudioFrame &) {
  return true;
}

bool EarthRoverMediaNode::onEarMonitoringAudioFrame(
    agora::media::IAudioFrameObserverBase::AudioFrame &) {
  return true;
}

int EarthRoverMediaNode::getObservedAudioFramePosition() {
  return AUDIO_FRAME_POSITION_BEFORE_MIXING;
}

agora::media::IAudioFrameObserverBase::AudioParams
EarthRoverMediaNode::getPlaybackAudioParams() {
  return make_audio_params(this->audio_sample_rate_, this->audio_channels_);
}

agora::media::IAudioFrameObserverBase::AudioParams
EarthRoverMediaNode::getRecordAudioParams() {
  return make_audio_params(this->audio_sample_rate_, this->audio_channels_);
}

agora::media::IAudioFrameObserverBase::AudioParams
EarthRoverMediaNode::getMixedAudioParams() {
  return make_audio_params(this->audio_sample_rate_, this->audio_channels_);
}

agora::media::IAudioFrameObserverBase::AudioParams
EarthRoverMediaNode::getEarMonitoringAudioParams() {
  return make_audio_params(this->audio_sample_rate_, this->audio_channels_);
}

void EarthRoverMediaNode::speaker_audio_callback(
    const earth_rover_msgs::msg::AudioChunk::SharedPtr msg) {
  if (!msg) {
    return;
  }
  if (!earth_rover_ros::audio_chunk_is_valid(*msg)) {
    RCLCPP_WARN_THROTTLE(
        this->get_logger(), *this->get_clock(), 5000,
        "Ignoring invalid speaker audio chunk (rate=%u, channels=%u, "
        "samples=%zu)",
        static_cast<unsigned int>(msg->sample_rate),
        static_cast<unsigned int>(msg->channels), msg->samples.size());
    return;
  }

  bool pushed = false;
  bool dropped_oldest = false;
  {
    std::lock_guard<std::mutex> lock(this->speaker_mutex_);
    pushed = this->speaker_queue_.push(*msg, &dropped_oldest);
  }
  if (!pushed) {
    RCLCPP_WARN_THROTTLE(
        this->get_logger(), *this->get_clock(), 5000,
        "Ignoring speaker audio chunk: format change while audio is queued "
        "or queue rejected the chunk");
    return;
  }
  if (dropped_oldest) {
    RCLCPP_WARN_THROTTLE(
        this->get_logger(), *this->get_clock(), 5000,
        "Speaker audio buffer full; dropped oldest queued audio");
  }
  this->speaker_cv_.notify_one();
}

void EarthRoverMediaNode::stop_speaker_worker() {
  {
    std::lock_guard<std::mutex> lock(this->speaker_mutex_);
    this->speaker_stop_ = true;
  }
  this->speaker_cv_.notify_all();
  if (this->speaker_worker_.joinable()) {
    this->speaker_worker_.join();
  }
}

bool EarthRoverMediaNode::ensure_speaker_track() {
  if (this->speaker_track_ && this->speaker_sender_) {
    return true;
  }
  if (!this->connection_ || !this->media_node_factory_ ||
      !this->agora_service_) {
    return false;
  }

  auto *local_user = this->connection_->getLocalUser();
  if (local_user == nullptr) {
    RCLCPP_WARN_THROTTLE(this->get_logger(), *this->get_clock(), 5000,
                         "Cannot publish speaker audio: no Agora local user");
    return false;
  }

  this->speaker_sender_ = this->media_node_factory_->createAudioPcmDataSender();
  if (!this->speaker_sender_) {
    RCLCPP_WARN_THROTTLE(this->get_logger(), *this->get_clock(), 5000,
                         "Failed to create Agora PCM audio sender");
    return false;
  }

  this->speaker_track_ =
      this->agora_service_->createCustomAudioTrack(this->speaker_sender_);
  if (!this->speaker_track_) {
    RCLCPP_WARN_THROTTLE(this->get_logger(), *this->get_clock(), 5000,
                         "Failed to create Agora custom audio track");
    this->speaker_sender_.reset();
    return false;
  }

  if (local_user->publishAudio(this->speaker_track_) < 0) {
    RCLCPP_WARN_THROTTLE(this->get_logger(), *this->get_clock(), 5000,
                         "Failed to publish Agora speaker audio track");
    this->speaker_track_.reset();
    this->speaker_sender_.reset();
    return false;
  }
  return true;
}

void EarthRoverMediaNode::unpublish_speaker_track() {
  if (this->connection_ && this->speaker_track_) {
    auto *local_user = this->connection_->getLocalUser();
    if (local_user != nullptr) {
      local_user->unpublishAudio(this->speaker_track_);
    }
  }
  this->speaker_track_.reset();
  this->speaker_sender_.reset();
}

void EarthRoverMediaNode::speaker_worker_loop() {
  using Clock = std::chrono::steady_clock;
  constexpr int kLeadFrames = 100;
  constexpr int kTailFrames = 100;

  while (true) {
    uint32_t sample_rate = 0;
    uint8_t channels = 0;
    {
      std::unique_lock<std::mutex> lock(this->speaker_mutex_);
      this->speaker_cv_.wait(lock, [this] {
        return this->speaker_stop_ || !this->speaker_queue_.empty();
      });
      if (this->speaker_stop_) {
        return;
      }
      if (!this->speaker_queue_.front_format(sample_rate, channels)) {
        continue;
      }
    }

    if (!this->ensure_speaker_track()) {
      std::unique_lock<std::mutex> lock(this->speaker_mutex_);
      this->speaker_cv_.wait_for(
          lock, std::chrono::milliseconds(100),
          [this] { return this->speaker_stop_; });
      if (this->speaker_stop_) {
        return;
      }
      continue;
    }

    auto send_frame = [this](const std::vector<int16_t> &samples,
                             uint32_t rate, uint8_t frame_channels,
                             size_t samples_per_channel) -> bool {
      if (!this->speaker_sender_) {
        return false;
      }
      const auto now_ms =
          std::chrono::duration_cast<std::chrono::milliseconds>(
              std::chrono::system_clock::now().time_since_epoch())
              .count();
      const int result = this->speaker_sender_->sendAudioPcmData(
          samples.data(), static_cast<uint32_t>(now_ms), now_ms,
          samples_per_channel, agora::rtc::TWO_BYTES_PER_SAMPLE,
          static_cast<size_t>(frame_channels), rate);
      if (result < 0) {
        RCLCPP_WARN_THROTTLE(this->get_logger(), *this->get_clock(), 5000,
                             "Failed to send speaker audio PCM data: %d",
                             result);
        return false;
      }
      return true;
    };

    auto next_tick = Clock::now();
    auto pace = [&next_tick]() {
      next_tick += std::chrono::milliseconds(10);
      std::this_thread::sleep_until(next_tick);
    };

    const size_t samples_per_channel =
        static_cast<size_t>(sample_rate / 100);
    const size_t silence_samples = samples_per_channel * channels;
    std::vector<int16_t> silence(silence_samples, 0);

    bool stop_requested = false;
    bool send_failed = false;
    for (int i = 0; i < kLeadFrames; ++i) {
      {
        std::lock_guard<std::mutex> lock(this->speaker_mutex_);
        if (this->speaker_stop_) {
          stop_requested = true;
          break;
        }
      }
      if (!send_frame(silence, sample_rate, channels,
                      samples_per_channel)) {
        send_failed = true;
        break;
      }
      pace();
    }
    if (stop_requested) {
      return;
    }
    if (send_failed) {
      this->unpublish_speaker_track();
      std::lock_guard<std::mutex> lock(this->speaker_mutex_);
      this->speaker_queue_.clear();
      continue;
    }

    uint32_t last_rate = sample_rate;
    uint8_t last_channels = channels;
    std::vector<int16_t> last_silence = std::move(silence);
    int tail_ticks = 0;

    while (true) {
      earth_rover_ros::PcmFrame frame;
      bool have_frame = false;
      {
        std::unique_lock<std::mutex> lock(this->speaker_mutex_);
        if (this->speaker_stop_) {
          return;
        }
        have_frame = this->speaker_queue_.pop_10ms_frame(frame);
        if (!have_frame && !this->speaker_queue_.empty()) {
          this->speaker_cv_.wait_for(
              lock, std::chrono::milliseconds(10), [this] {
                return this->speaker_stop_ ||
                       this->speaker_queue_.has_full_frame();
              });
          if (this->speaker_stop_) {
            return;
          }
          have_frame = this->speaker_queue_.pop_10ms_frame(frame);
          if (!have_frame) {
            have_frame = this->speaker_queue_.pop_partial_frame(frame);
          }
        }
      }

      if (have_frame) {
        tail_ticks = 0;
        last_rate = frame.sample_rate;
        last_channels = frame.channels;
        const size_t spc = static_cast<size_t>(last_rate / 100);
        const size_t expected_samples = spc * last_channels;
        if (frame.samples.size() < expected_samples) {
          frame.samples.resize(expected_samples, 0);
        }
        if (!send_frame(frame.samples, last_rate, last_channels, spc)) {
          this->unpublish_speaker_track();
          std::lock_guard<std::mutex> lock(this->speaker_mutex_);
          this->speaker_queue_.clear();
          break;
        }
        last_silence.assign(expected_samples, 0);
      } else {
        ++tail_ticks;
        if (tail_ticks > kTailFrames) {
          this->unpublish_speaker_track();
          break;
        }
        const size_t spc = static_cast<size_t>(last_rate / 100);
        const size_t expected_samples = spc * last_channels;
        if (last_silence.size() != expected_samples) {
          last_silence.assign(expected_samples, 0);
        }
        if (!send_frame(last_silence, last_rate, last_channels, spc)) {
          this->unpublish_speaker_track();
          std::lock_guard<std::mutex> lock(this->speaker_mutex_);
          this->speaker_queue_.clear();
          break;
        }
      }
      pace();
    }
  }
}