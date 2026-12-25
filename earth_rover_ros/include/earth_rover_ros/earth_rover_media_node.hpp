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

#include <memory>
#include <mutex>
#include <string>

#include <nlohmann/json.hpp>

#include <rclcpp/rclcpp.hpp>
#include <rclcpp_lifecycle/lifecycle_node.hpp>
#include <sensor_msgs/msg/image.hpp>

#include "agora_rtc_sdk/AgoraMediaBase.h"
#include "agora_rtc_sdk/IAgoraService.h"
#include "agora_rtc_sdk/NGIAgoraLocalUser.h"
#include "agora_rtc_sdk/NGIAgoraRtcConnection.h"
#include "agora_rtc_sdk/NGIAgoraVideoTrack.h"

class EarthRoverMediaNode : public rclcpp_lifecycle::LifecycleNode,
                            public agora::media::IVideoEncodedFrameObserver,
                            public agora::rtc::IVideoFrameObserver2 {

public:
  EarthRoverMediaNode();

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

private:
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
};
