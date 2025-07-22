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

#include "agora_rtc_sdk/NGIAgoraRtcConnection.h"
#include "earth_rover_ros/earth_rover_media_node.hpp"

EarthRoverMediaNode::EarthRoverMediaNode()
    : rclcpp_lifecycle::LifecycleNode("earth_rover_media_node"),
      agora::media::IVideoEncodedFrameObserver() {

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
  ccfg.clientRoleType = agora::rtc::CLIENT_ROLE_AUDIENCE;
  ccfg.autoSubscribeAudio = false;
  ccfg.autoSubscribeVideo = true;
  ccfg.enableAudioRecordingOrPlayout = false;
  agora::agora_refptr<agora::rtc::IRtcConnection> connection =
      this->agora_service_->createRtcConnection(ccfg);
  if (!connection) {
    RCLCPP_ERROR(this->get_logger(), "Failed to creating Agora connection!");
    return rclcpp_lifecycle::node_interfaces::LifecycleNodeInterface::
        CallbackReturn::ERROR;
  }

  // Connect to Agora channel
  if (connection->connect(this->agora_token_.c_str(),
                          this->agora_channel_name_.c_str(),
                          this->agora_user_id_.c_str()) < 0) {
    RCLCPP_ERROR(this->get_logger(), "Failed to connect to Agora channel!");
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