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
#include <utility>

#include "agora_rtc_sdk/NGIAgoraRtcConnection.h"
#include "earth_rover_ros/earth_rover_media_node.hpp"
#include "earth_rover_ros/video_frame_converter.hpp"

namespace {
constexpr const char *FRONT_CAMERA_UID = "1000";
constexpr const char *REAR_CAMERA_UID = "1001";

bool uid_equals(agora::user_id_t uid, const char *expected) {
  return uid != nullptr && std::strcmp(uid, expected) == 0;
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

  RCLCPP_INFO(this->get_logger(),
              "Earth Rover Media Node has been initialized.");
}

rclcpp_lifecycle::node_interfaces::LifecycleNodeInterface::CallbackReturn
EarthRoverMediaNode::on_configure(const rclcpp_lifecycle::State &) {

  RCLCPP_INFO(get_logger(), "[%s] Configuring...", this->get_name());

  this->get_parameter("agora_app_id", this->agora_app_id_);
  this->get_parameter("agora_user_id", this->agora_user_id_);
  this->get_parameter("agora_rtc_token", this->agora_token_);
  this->get_parameter("agora_channel_name", this->agora_channel_name_);
  this->get_parameter("agora_bot_uid", this->agora_bot_uid_);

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

  // Create Agora connection
  agora::rtc::RtcConnectionConfiguration ccfg;
  ccfg.clientRoleType = agora::rtc::CLIENT_ROLE_BROADCASTER;
  ccfg.autoSubscribeAudio = false;
  ccfg.autoSubscribeVideo = true;
  ccfg.enableAudioRecordingOrPlayout = false;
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

  RCLCPP_INFO(this->get_logger(), "[%s] Activated", this->get_name());

  return rclcpp_lifecycle::node_interfaces::LifecycleNodeInterface::
      CallbackReturn::SUCCESS;
}

rclcpp_lifecycle::node_interfaces::LifecycleNodeInterface::CallbackReturn
EarthRoverMediaNode::on_deactivate(const rclcpp_lifecycle::State &) {

  RCLCPP_INFO(this->get_logger(), "[%s] Deactivating...", this->get_name());

  if (this->connection_) {
    auto *local_user = this->connection_->getLocalUser();
    if (local_user != nullptr) {
      local_user->unregisterVideoFrameObserver(this);
    }
    this->connection_->disconnect();
    this->connection_ = nullptr;
  }

  {
    std::lock_guard<std::mutex> lock(this->image_mutex_);
    this->front_image_pub_.reset();
    this->rear_image_pub_.reset();
  }

  if (this->agora_service_) {
    this->agora_service_->release();
    this->agora_service_ = nullptr;
  }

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
  {
    std::lock_guard<std::mutex> lock(this->image_mutex_);
    publisher = is_front ? this->front_image_pub_ : this->rear_image_pub_;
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

  sensor_msgs::msg::Image image;
  image.header.stamp = this->now();
  image.header.frame_id = is_front ? "front_camera_link" : "rear_camera_link";
  image.width = static_cast<uint32_t>(rgb.width);
  image.height = static_cast<uint32_t>(rgb.height);
  image.encoding = "rgb8";
  image.is_bigendian = 0;
  image.step = static_cast<uint32_t>(rgb.width * 3);
  image.data = std::move(rgb.data);
  publisher->publish(image);
}