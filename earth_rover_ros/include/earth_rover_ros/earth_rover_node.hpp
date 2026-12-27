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

#include <chrono>
#include <condition_variable>
#include <memory>
#include <mutex>
#include <string>

#include <nlohmann/json.hpp>

#include <rclcpp/rclcpp.hpp>
#include <rclcpp_lifecycle/lifecycle_node.hpp>

#include <earth_rover_msgs/msg/data.hpp>
#include <earth_rover_msgs/msg/rp_ms.hpp>
#include <geometry_msgs/msg/twist.hpp>
#include <sensor_msgs/msg/battery_state.hpp>
#include <sensor_msgs/msg/imu.hpp>
#include <sensor_msgs/msg/magnetic_field.hpp>
#include <sensor_msgs/msg/nav_sat_fix.hpp>
#include <std_msgs/msg/float32.hpp>
#include <std_srvs/srv/set_bool.hpp>

#include "agora_rtm_sdk/IAgoraRtmClient.h"

#define GRAVITY 9.80665
#define GAUS_PER_TESLA 10000.0

class EarthRoverNode : public rclcpp_lifecycle::LifecycleNode,
                       agora::rtm::IRtmEventHandler {

public:
  EarthRoverNode();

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

  void onLoginResult(const uint64_t requestId,
                     agora::rtm::RTM_ERROR_CODE errorCode) override;
  void onLogoutResult(const uint64_t requestId,
                      agora::rtm::RTM_ERROR_CODE errorCode) override;
  void onConnectionStateChanged(
      const char *channelName, agora::rtm::RTM_CONNECTION_STATE state,
      agora::rtm::RTM_CONNECTION_CHANGE_REASON reason) override;
  void onLinkStateEvent(const LinkStateEvent &event) override;
  void onPublishResult(const uint64_t requestId,
                       agora::rtm::RTM_ERROR_CODE errorCode) override;
  void onMessageEvent(const MessageEvent &event) override;
  void onSubscribeResult(const uint64_t requestId, const char *channelName,
                         agora::rtm::RTM_ERROR_CODE errorCode) override;
  void onUnsubscribeResult(const uint64_t requestId, const char *channelName,
                           agora::rtm::RTM_ERROR_CODE errorCode) override;

protected:
  bool send_message_to_peer(const nlohmann::json &json_obj);

private:
  std::string agora_app_id_;
  std::string agora_user_id_;
  std::string agora_token_;
  std::string agora_channel_name_;
  std::string agora_bot_uid_;
  agora::rtm::IRtmClient *rtm_client_;

  float lsb_per_gauss_;
  float max_linear_speed_;
  float max_angular_speed_;
  double cmd_vel_timeout_{0.5};

  rclcpp::Publisher<sensor_msgs::msg::BatteryState>::SharedPtr battery_pub_;
  rclcpp::Publisher<sensor_msgs::msg::Imu>::SharedPtr imu_pub_;
  rclcpp::Publisher<sensor_msgs::msg::MagneticField>::SharedPtr mag_pub_;
  rclcpp::Publisher<sensor_msgs::msg::NavSatFix>::SharedPtr gps_pub_;
  rclcpp::Publisher<earth_rover_msgs::msg::RPMs>::SharedPtr rpms_pub_;
  rclcpp::Publisher<earth_rover_msgs::msg::Data>::SharedPtr data_pub_;
  rclcpp::Service<std_srvs::srv::SetBool>::SharedPtr lamp_service_;

  rclcpp::Subscription<geometry_msgs::msg::Twist>::SharedPtr cmd_vel_sub_;
  rclcpp::TimerBase::SharedPtr watchdog_timer_;

  std::mutex rtm_mutex_;
  std::condition_variable rtm_state_cv_;
  bool login_complete_{false};
  bool login_ok_{false};
  bool logout_complete_{false};
  bool logged_in_{false};
  bool rtm_connected_{false};

  std::mutex publisher_mutex_;

  std::mutex command_mutex_;
  std::chrono::steady_clock::time_point last_cmd_time_{};
  bool watchdog_armed_{false};
  float last_linear_cmd_{0.0f};
  float last_angular_cmd_{0.0f};

  void cmd_vel_callback(const geometry_msgs::msg::Twist::SharedPtr msg);
  void set_lamp_callback(
      const std::shared_ptr<std_srvs::srv::SetBool::Request> request,
      std::shared_ptr<std_srvs::srv::SetBool::Response> response);
  void watchdog_timer_callback();
  bool send_stop_command();
  void cleanup_resources(bool send_stop);

  template <typename MessageT>
  typename rclcpp::Publisher<MessageT>::SharedPtr get_publisher(
      const typename rclcpp::Publisher<MessageT>::SharedPtr &publisher) {
    std::lock_guard<std::mutex> lock(this->publisher_mutex_);
    return publisher;
  }
};
