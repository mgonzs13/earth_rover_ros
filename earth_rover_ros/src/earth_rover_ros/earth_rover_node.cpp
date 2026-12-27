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
#include <cmath>
#include <cstdint>
#include <limits>

#include "earth_rover_ros/control_utils.hpp"
#include "earth_rover_ros/earth_rover_node.hpp"
#include "earth_rover_ros/telemetry_utils.hpp"

namespace {

rclcpp::Time sample_stamp_to_ros_time(double timestamp_seconds,
                                      const rclcpp::Time &fallback) {
  if (!std::isfinite(timestamp_seconds) || timestamp_seconds <= 0.0) {
    return fallback;
  }

  const double whole_seconds = std::floor(timestamp_seconds);
  const double fractional_seconds = timestamp_seconds - whole_seconds;
  int64_t seconds = static_cast<int64_t>(whole_seconds);
  int64_t nanoseconds =
      static_cast<int64_t>(std::llround(fractional_seconds * 1e9));
  if (nanoseconds >= 1000000000LL) {
    nanoseconds -= 1000000000LL;
    ++seconds;
  }
  if (seconds < 0 ||
      seconds > static_cast<int64_t>(std::numeric_limits<int32_t>::max())) {
    return fallback;
  }

  return rclcpp::Time(static_cast<int32_t>(seconds),
                      static_cast<uint32_t>(nanoseconds), RCL_SYSTEM_TIME);
}

} // namespace

EarthRoverNode::EarthRoverNode()
    : rclcpp_lifecycle::LifecycleNode("earth_rover_node"),
      agora::rtm::IRtmEventHandler(), rtm_client_(nullptr) {

  this->declare_parameter<std::string>("agora_app_id", "");
  this->declare_parameter<std::string>("agora_user_id", "");
  this->declare_parameter<std::string>("agora_rtm_token", "");
  this->declare_parameter<std::string>("agora_channel_name", "");
  this->declare_parameter<std::string>("agora_bot_uid", "");

  this->declare_parameter<float>("lsb_per_gauss", 3000.0);
  this->declare_parameter<float>("max_linear_speed", 1.0);
  this->declare_parameter<float>("max_angular_speed", 1.57);
  this->declare_parameter<double>("cmd_vel_timeout", 0.5);

  RCLCPP_INFO(this->get_logger(), "Earth Rover Node has been initialized.");
}

rclcpp_lifecycle::node_interfaces::LifecycleNodeInterface::CallbackReturn
EarthRoverNode::on_configure(const rclcpp_lifecycle::State &) {

  RCLCPP_INFO(this->get_logger(), "[%s] Configuring...", this->get_name());

  this->get_parameter("agora_app_id", this->agora_app_id_);
  this->get_parameter("agora_user_id", this->agora_user_id_);
  this->get_parameter("agora_rtm_token", this->agora_token_);
  this->get_parameter("agora_channel_name", this->agora_channel_name_);
  this->get_parameter("agora_bot_uid", this->agora_bot_uid_);

  this->get_parameter("lsb_per_gauss", this->lsb_per_gauss_);
  this->get_parameter("max_linear_speed", this->max_linear_speed_);
  this->get_parameter("max_angular_speed", this->max_angular_speed_);
  this->get_parameter("cmd_vel_timeout", this->cmd_vel_timeout_);

  if (this->agora_app_id_.empty() || this->agora_user_id_.empty() ||
      this->agora_token_.empty() || this->agora_channel_name_.empty() ||
      this->agora_bot_uid_.empty()) {
    RCLCPP_ERROR(this->get_logger(),
                 "Missing required Agora parameters (app id, user id, token, "
                 "channel name or bot uid)");
    return rclcpp_lifecycle::node_interfaces::LifecycleNodeInterface::
        CallbackReturn::ERROR;
  }

  if (!std::isfinite(this->max_linear_speed_) ||
      this->max_linear_speed_ <= 0.0f ||
      !std::isfinite(this->max_angular_speed_) ||
      this->max_angular_speed_ <= 0.0f) {
    RCLCPP_ERROR(
        this->get_logger(),
        "max_linear_speed and max_angular_speed must be positive numbers");
    return rclcpp_lifecycle::node_interfaces::LifecycleNodeInterface::
        CallbackReturn::ERROR;
  }

  if (!std::isfinite(this->cmd_vel_timeout_) || this->cmd_vel_timeout_ < 0.0) {
    RCLCPP_ERROR(this->get_logger(),
                 "cmd_vel_timeout must be non-negative (0 disables the "
                 "watchdog)");
    return rclcpp_lifecycle::node_interfaces::LifecycleNodeInterface::
        CallbackReturn::ERROR;
  }

  if (!std::isfinite(this->lsb_per_gauss_) || this->lsb_per_gauss_ <= 0.0f) {
    RCLCPP_ERROR(this->get_logger(), "lsb_per_gauss must be a positive number");
    return rclcpp_lifecycle::node_interfaces::LifecycleNodeInterface::
        CallbackReturn::ERROR;
  }

  RCLCPP_INFO(this->get_logger(), "[%s] Configured", this->get_name());

  return rclcpp_lifecycle::node_interfaces::LifecycleNodeInterface::
      CallbackReturn::SUCCESS;
}

rclcpp_lifecycle::node_interfaces::LifecycleNodeInterface::CallbackReturn
EarthRoverNode::on_activate(const rclcpp_lifecycle::State &) {

  RCLCPP_INFO(this->get_logger(), "[%s] Activating...", this->get_name());

  agora::rtm::RtmConfig config;
  config.appId = this->agora_app_id_.c_str();
  config.userId = this->agora_user_id_.c_str();
  config.eventHandler = this;

  // Create an IRtmClient instance
  int errorCode = 0;
  agora::rtm::IRtmClient *client = createAgoraRtmClient(config, errorCode);
  if (!client || errorCode != 0) {
    RCLCPP_ERROR(this->get_logger(),
                 "[%s] Failed to create RTM client, error: %d",
                 this->get_name(), errorCode);
    return rclcpp_lifecycle::node_interfaces::LifecycleNodeInterface::
        CallbackReturn::ERROR;
  }

  {
    std::lock_guard<std::mutex> lock(this->rtm_mutex_);
    this->rtm_client_ = client;
    this->login_complete_ = false;
    this->login_ok_ = false;
    this->logout_complete_ = false;
    this->logged_in_ = false;
    this->rtm_connected_ = false;
  }

  // Login to the RTM service and wait for the result so activation fails
  // clearly instead of leaving the node active without a connection.
  uint64_t requestId = 0;
  client->login(this->agora_token_.c_str(), requestId);

  bool login_ok = false;
  {
    std::unique_lock<std::mutex> lock(this->rtm_mutex_);
    const bool completed =
        this->rtm_state_cv_.wait_for(lock, std::chrono::seconds(10),
                                     [this] { return this->login_complete_; });
    login_ok = completed && this->login_ok_;
  }

  if (!login_ok) {
    RCLCPP_ERROR(this->get_logger(),
                 "[%s] Agora RTM login failed, deactivation required",
                 this->get_name());
    agora::rtm::IRtmClient *failed_client = nullptr;
    {
      std::lock_guard<std::mutex> lock(this->rtm_mutex_);
      failed_client = this->rtm_client_;
      this->rtm_client_ = nullptr;
      this->login_complete_ = false;
      this->login_ok_ = false;
      this->logged_in_ = false;
      this->rtm_connected_ = false;
    }
    if (failed_client != nullptr) {
      failed_client->release();
    }
    return rclcpp_lifecycle::node_interfaces::LifecycleNodeInterface::
        CallbackReturn::ERROR;
  }

  // Create telemetry publishers
  {
    std::lock_guard<std::mutex> lock(this->publisher_mutex_);
    this->battery_pub_ =
        this->create_publisher<sensor_msgs::msg::BatteryState>("battery", 10);
    this->imu_pub_ = this->create_publisher<sensor_msgs::msg::Imu>("imu", 10);
    this->mag_pub_ =
        this->create_publisher<sensor_msgs::msg::MagneticField>("mag", 10);
    this->gps_pub_ =
        this->create_publisher<sensor_msgs::msg::NavSatFix>("gps", 10);
    this->rpms_pub_ =
        this->create_publisher<earth_rover_msgs::msg::RPMs>("rpms", 10);
    this->data_pub_ =
        this->create_publisher<earth_rover_msgs::msg::Data>("data", 10);
  }

  // Create control subscription and service in on_activate so they exist
  // independently of the Agora login callback thread.
  this->cmd_vel_sub_ = this->create_subscription<geometry_msgs::msg::Twist>(
      "cmd_vel", 10,
      std::bind(&EarthRoverNode::cmd_vel_callback, this,
                std::placeholders::_1));

  this->lamp_service_ = this->create_service<std_srvs::srv::SetBool>(
      "set_lamp", std::bind(&EarthRoverNode::set_lamp_callback, this,
                            std::placeholders::_1, std::placeholders::_2));

  {
    std::lock_guard<std::mutex> lock(this->rtm_mutex_);
    if (this->rtm_client_ != nullptr) {
      uint64_t subscribeId = 0;
      this->rtm_client_->subscribe(this->agora_channel_name_.c_str(),
                                   agora::rtm::SubscribeOptions(), subscribeId);
    }
  }

  if (this->cmd_vel_timeout_ > 0.0) {
    this->watchdog_timer_ = this->create_wall_timer(
        std::chrono::milliseconds(50),
        std::bind(&EarthRoverNode::watchdog_timer_callback, this));
  }

  RCLCPP_INFO(this->get_logger(), "[%s] Activated", this->get_name());

  return rclcpp_lifecycle::node_interfaces::LifecycleNodeInterface::
      CallbackReturn::SUCCESS;
}

rclcpp_lifecycle::node_interfaces::LifecycleNodeInterface::CallbackReturn
EarthRoverNode::on_deactivate(const rclcpp_lifecycle::State &) {

  RCLCPP_INFO(this->get_logger(), "[%s] Deactivating...", this->get_name());

  this->cleanup_resources(true);

  RCLCPP_INFO(this->get_logger(), "[%s] Deactivated", this->get_name());

  return rclcpp_lifecycle::node_interfaces::LifecycleNodeInterface::
      CallbackReturn::SUCCESS;
}

rclcpp_lifecycle::node_interfaces::LifecycleNodeInterface::CallbackReturn
EarthRoverNode::on_cleanup(const rclcpp_lifecycle::State &) {

  RCLCPP_INFO(this->get_logger(), "[%s] Cleaning up...", this->get_name());
  this->cleanup_resources(false);
  RCLCPP_INFO(this->get_logger(), "[%s] Cleaned up", this->get_name());

  return rclcpp_lifecycle::node_interfaces::LifecycleNodeInterface::
      CallbackReturn::SUCCESS;
}

rclcpp_lifecycle::node_interfaces::LifecycleNodeInterface::CallbackReturn
EarthRoverNode::on_shutdown(const rclcpp_lifecycle::State &) {

  RCLCPP_INFO(this->get_logger(), "[%s] Shutting down...", this->get_name());
  this->cleanup_resources(true);
  RCLCPP_INFO(this->get_logger(), "[%s] Shutted down", this->get_name());

  return rclcpp_lifecycle::node_interfaces::LifecycleNodeInterface::
      CallbackReturn::SUCCESS;
}

void EarthRoverNode::cleanup_resources(bool send_stop) {
  if (this->watchdog_timer_) {
    this->watchdog_timer_->cancel();
    this->watchdog_timer_.reset();
  }

  if (send_stop) {
    bool has_client = false;
    {
      std::lock_guard<std::mutex> lock(this->rtm_mutex_);
      has_client = this->rtm_client_ != nullptr;
    }
    if (has_client) {
      this->send_stop_command();
    }
  }

  agora::rtm::IRtmClient *client = nullptr;
  {
    std::lock_guard<std::mutex> lock(this->rtm_mutex_);
    client = this->rtm_client_;
    this->rtm_client_ = nullptr;
    this->login_complete_ = false;
    this->login_ok_ = false;
    this->logout_complete_ = false;
    this->logged_in_ = false;
    this->rtm_connected_ = false;
  }

  if (client != nullptr) {
    uint64_t requestId = 0;
    if (!this->agora_channel_name_.empty()) {
      client->unsubscribe(this->agora_channel_name_.c_str(), requestId);
    }
    requestId = 0;
    client->logout(requestId);
    {
      std::unique_lock<std::mutex> lock(this->rtm_mutex_);
      if (!this->rtm_state_cv_.wait_for(lock, std::chrono::seconds(2), [this] {
            return this->logout_complete_;
          })) {
        RCLCPP_WARN(this->get_logger(),
                    "[%s] Timed out waiting for Agora RTM logout",
                    this->get_name());
      }
    }
    client->release();
  }

  this->cmd_vel_sub_.reset();
  this->lamp_service_.reset();

  {
    std::lock_guard<std::mutex> lock(this->publisher_mutex_);
    this->battery_pub_.reset();
    this->imu_pub_.reset();
    this->mag_pub_.reset();
    this->gps_pub_.reset();
    this->rpms_pub_.reset();
    this->data_pub_.reset();
  }

  {
    std::lock_guard<std::mutex> lock(this->command_mutex_);
    this->last_linear_cmd_ = 0.0f;
    this->last_angular_cmd_ = 0.0f;
    this->watchdog_armed_ = false;
    this->last_cmd_time_ = std::chrono::steady_clock::time_point{};
  }
}

void EarthRoverNode::cmd_vel_callback(
    const geometry_msgs::msg::Twist::SharedPtr msg) {
  float normalized_linear = 0.0f;
  float normalized_angular = 0.0f;
  if (!earth_rover_ros::normalize_twist(
          msg->linear.x, msg->angular.z, this->max_linear_speed_,
          this->max_angular_speed_, normalized_linear, normalized_angular)) {
    RCLCPP_WARN_THROTTLE(this->get_logger(), *this->get_clock(), 2000,
                         "Ignoring invalid cmd_vel command");
    return;
  }

  nlohmann::json json_obj;
  json_obj["linear"] = normalized_linear;
  json_obj["angular"] = normalized_angular;

  if (!this->send_message_to_peer(json_obj)) {
    return;
  }

  std::lock_guard<std::mutex> lock(this->command_mutex_);
  this->last_linear_cmd_ = normalized_linear;
  this->last_angular_cmd_ = normalized_angular;
  this->last_cmd_time_ = std::chrono::steady_clock::now();
  this->watchdog_armed_ =
      normalized_linear != 0.0f || normalized_angular != 0.0f;
}

void EarthRoverNode::set_lamp_callback(
    const std::shared_ptr<std_srvs::srv::SetBool::Request> request,
    std::shared_ptr<std_srvs::srv::SetBool::Response> response) {

  float linear = 0.0f;
  float angular = 0.0f;
  {
    std::lock_guard<std::mutex> lock(this->command_mutex_);
    linear = this->last_linear_cmd_;
    angular = this->last_angular_cmd_;
  }

  const auto json_obj =
      earth_rover_ros::make_lamp_command(request->data, linear, angular);

  if (!this->send_message_to_peer(json_obj)) {
    response->success = false;
    response->message = "Failed to send lamp command: RTM not connected";
    return;
  }

  response->success = true;
  response->message = request->data ? "Lamp turned ON" : "Lamp turned OFF";
  RCLCPP_INFO(this->get_logger(), "Lamp state set to: %s",
              request->data ? "ON" : "OFF");
}

bool EarthRoverNode::send_message_to_peer(const nlohmann::json &json_obj) {
  const std::string payload = json_obj.dump();

  agora::rtm::PublishOptions options;
  options.channelType = agora::rtm::RTM_CHANNEL_TYPE_USER;
  options.messageType = agora::rtm::RTM_MESSAGE_TYPE_STRING;
  options.customType = nullptr;
  options.storeInHistory = false;

  std::lock_guard<std::mutex> lock(this->rtm_mutex_);
  if (this->rtm_client_ == nullptr || !this->logged_in_ ||
      !this->rtm_connected_) {
    RCLCPP_WARN_THROTTLE(this->get_logger(), *this->get_clock(), 2000,
                         "Cannot publish to RTM: not connected");
    return false;
  }

  uint64_t requestId = 0;
  RCLCPP_DEBUG(this->get_logger(), "Publishing to RTM: %s", payload.c_str());
  this->rtm_client_->publish(this->agora_bot_uid_.c_str(), payload.c_str(),
                             payload.length(), options, requestId);
  return true;
}

bool EarthRoverNode::send_stop_command() {
  nlohmann::json json_obj;
  json_obj["linear"] = 0.0;
  json_obj["angular"] = 0.0;
  const bool sent = this->send_message_to_peer(json_obj);

  std::lock_guard<std::mutex> lock(this->command_mutex_);
  this->last_linear_cmd_ = 0.0f;
  this->last_angular_cmd_ = 0.0f;
  this->watchdog_armed_ = false;
  return sent;
}

void EarthRoverNode::watchdog_timer_callback() {
  using Clock = std::chrono::steady_clock;
  Clock::time_point last_time;
  {
    std::lock_guard<std::mutex> lock(this->command_mutex_);
    const auto now = Clock::now();
    if (!earth_rover_ros::cmd_vel_watchdog_expired(this->watchdog_armed_,
                                                   this->last_cmd_time_, now,
                                                   this->cmd_vel_timeout_)) {
      return;
    }
    last_time = this->last_cmd_time_;
  }

  nlohmann::json json_obj;
  json_obj["linear"] = 0.0;
  json_obj["angular"] = 0.0;
  if (!this->send_message_to_peer(json_obj)) {
    RCLCPP_WARN_THROTTLE(this->get_logger(), *this->get_clock(), 2000,
                         "cmd_vel timeout: failed to send stop command, "
                         "will retry");
    return;
  }

  {
    std::lock_guard<std::mutex> lock(this->command_mutex_);
    if (this->last_cmd_time_ == last_time) {
      this->last_linear_cmd_ = 0.0f;
      this->last_angular_cmd_ = 0.0f;
      this->watchdog_armed_ = false;
    }
  }
  RCLCPP_WARN(this->get_logger(),
              "cmd_vel timeout: stopping rover after %.2f s without commands",
              this->cmd_vel_timeout_);
}

/**
 ******** Agora RTM Event Handlers ******
 */
void EarthRoverNode::onLoginResult(const uint64_t requestId,
                                   agora::rtm::RTM_ERROR_CODE errorCode) {
  RCLCPP_INFO(this->get_logger(),
              "onLoginResult, request id: %ld, errorCode: %d", requestId,
              errorCode);

  {
    std::lock_guard<std::mutex> lock(this->rtm_mutex_);
    this->login_complete_ = true;
    this->login_ok_ = errorCode == agora::rtm::RTM_ERROR_OK;
    this->logged_in_ = this->login_ok_;
  }
  this->rtm_state_cv_.notify_all();

  if (errorCode != agora::rtm::RTM_ERROR_OK) {
    const char *reason = agora::rtm::getErrorReason(errorCode);
    RCLCPP_ERROR(this->get_logger(), "Agora RTM login failed with error %d: %s",
                 errorCode, reason != nullptr ? reason : "unknown");
  }
}

void EarthRoverNode::onLogoutResult(const uint64_t requestId,
                                    agora::rtm::RTM_ERROR_CODE errorCode) {
  RCLCPP_INFO(this->get_logger(),
              "onLogoutResult, request id: %ld, errorCode: %d", requestId,
              errorCode);

  {
    std::lock_guard<std::mutex> lock(this->rtm_mutex_);
    this->logout_complete_ = true;
    this->logged_in_ = false;
    this->rtm_connected_ = false;
  }
  this->rtm_state_cv_.notify_all();

  if (errorCode != agora::rtm::RTM_ERROR_OK) {
    const char *reason = agora::rtm::getErrorReason(errorCode);
    RCLCPP_WARN(this->get_logger(), "Agora RTM logout error %d: %s", errorCode,
                reason != nullptr ? reason : "unknown");
  }
}

void EarthRoverNode::onConnectionStateChanged(
    const char *channelName, agora::rtm::RTM_CONNECTION_STATE state,
    agora::rtm::RTM_CONNECTION_CHANGE_REASON reason) {
  RCLCPP_INFO(
      this->get_logger(),
      "onConnectionStateChanged, channelName: %s, state: %d, reason: %d",
      channelName != nullptr ? channelName : "", state, reason);

  bool was_logged_in = false;
  {
    std::lock_guard<std::mutex> lock(this->rtm_mutex_);
    was_logged_in = this->logged_in_;
    this->rtm_connected_ = state == agora::rtm::RTM_CONNECTION_STATE_CONNECTED;
  }
  if (was_logged_in &&
      (state == agora::rtm::RTM_CONNECTION_STATE_DISCONNECTED ||
       state == agora::rtm::RTM_CONNECTION_STATE_FAILED)) {
    RCLCPP_WARN(this->get_logger(),
                "Agora RTM connection is down (state %d); control commands "
                "are rejected until it reconnects",
                state);
  }
}

void EarthRoverNode::onLinkStateEvent(const LinkStateEvent &event) {
  RCLCPP_INFO(this->get_logger(),
              "onLinkStateEvent, state: %d -> %d, operation: %d, reason: %s",
              event.previousState, event.currentState, event.operation,
              event.reason != nullptr ? event.reason : "");

  std::lock_guard<std::mutex> lock(this->rtm_mutex_);
  this->rtm_connected_ =
      event.currentState == agora::rtm::RTM_LINK_STATE_CONNECTED;
}

void EarthRoverNode::onPublishResult(const uint64_t requestId,
                                     agora::rtm::RTM_ERROR_CODE errorCode) {
  if (errorCode == agora::rtm::RTM_ERROR_OK) {
    RCLCPP_DEBUG(this->get_logger(),
                 "onPublishResult request id: %ld result: %d", requestId,
                 errorCode);
  } else {
    const char *reason = agora::rtm::getErrorReason(errorCode);
    RCLCPP_ERROR(this->get_logger(),
                 "onPublishResult request id: %ld failed with error %d: %s",
                 requestId, errorCode, reason != nullptr ? reason : "unknown");
  }
}

void EarthRoverNode::onMessageEvent(const MessageEvent &event) {
  RCLCPP_DEBUG(this->get_logger(), "receive message from: %s, message: %s",
               event.publisher, event.message);

  try {
    nlohmann::json json_obj = nlohmann::json::parse(event.message);
    const auto received_stamp = this->now();
    const auto stamp = sample_stamp_to_ros_time(
        earth_rover_ros::packet_capture_timestamp(json_obj), received_stamp);

    // Publish battery
    if (json_obj.contains("battery") && json_obj.contains("voltage") &&
        json_obj.contains("current")) {

      sensor_msgs::msg::BatteryState msg;
      msg.header.stamp = stamp;
      msg.percentage = json_obj["battery"].get<float>() / 100.0f;
      msg.voltage = json_obj["voltage"].get<float>();
      msg.current = json_obj["current"].get<float>() / 1000.0f;
      msg.charge = std::numeric_limits<double>::quiet_NaN();
      auto battery_pub = this->get_publisher<sensor_msgs::msg::BatteryState>(
          this->battery_pub_);
      if (battery_pub) {
        battery_pub->publish(msg);
      }
    }

    // Publish all IMU samples in the packet, each with its own timestamp
    if (json_obj.contains("accels") && json_obj.contains("gyros")) {
      std::vector<earth_rover_ros::ImuSample> imu_samples;
      if (earth_rover_ros::parse_imu_samples(json_obj, imu_samples)) {
        auto imu_pub =
            this->get_publisher<sensor_msgs::msg::Imu>(this->imu_pub_);
        if (imu_pub) {
          for (const auto &sample : imu_samples) {
            sensor_msgs::msg::Imu imu_msg;
            imu_msg.header.stamp =
                sample_stamp_to_ros_time(sample.timestamp, stamp);
            imu_msg.header.frame_id = "imu_link";

            imu_msg.linear_acceleration.x = sample.accel[0] * GRAVITY;
            imu_msg.linear_acceleration.y = sample.accel[1] * GRAVITY;
            imu_msg.linear_acceleration.z = -sample.accel[2] * GRAVITY;

            imu_msg.linear_acceleration_covariance = {0.0, 0.0, 0.0, 0.0, 0.0,
                                                      0.0, 0.0, 0.0, 0.0};
            imu_msg.linear_acceleration_covariance[0] = 0.1;
            imu_msg.linear_acceleration_covariance[4] = 0.1;
            imu_msg.linear_acceleration_covariance[8] = 0.1;

            imu_msg.angular_velocity.x = sample.gyro[0] * (M_PI / 180.0);
            imu_msg.angular_velocity.y = sample.gyro[1] * (M_PI / 180.0);
            imu_msg.angular_velocity.z = sample.gyro[2] * (M_PI / 180.0);

            imu_msg.angular_velocity_covariance = {0.0, 0.0, 0.0, 0.0, 0.0,
                                                   0.0, 0.0, 0.0, 0.0};
            imu_msg.angular_velocity_covariance[0] = 0.1;
            imu_msg.angular_velocity_covariance[4] = 0.1;
            imu_msg.angular_velocity_covariance[8] = 0.1;

            imu_pub->publish(imu_msg);
          }
        }
      }
    }

    // Publish magnetic field data
    if (json_obj.contains("mags") && json_obj["mags"].is_array() &&
        !json_obj["mags"].empty()) {
      sensor_msgs::msg::MagneticField mag_msg;
      mag_msg.header.frame_id = "imu_link";

      const auto &last_mag = json_obj["mags"].back();
      mag_msg.header.stamp = sample_stamp_to_ros_time(
          earth_rover_ros::record_capture_timestamp(last_mag), stamp);

      mag_msg.magnetic_field.x =
          last_mag[0].get<float>() / this->lsb_per_gauss_ / GAUS_PER_TESLA;
      mag_msg.magnetic_field.y =
          last_mag[1].get<float>() / this->lsb_per_gauss_ / GAUS_PER_TESLA;
      mag_msg.magnetic_field.z =
          -last_mag[2].get<float>() / this->lsb_per_gauss_ / GAUS_PER_TESLA;
      mag_msg.magnetic_field_covariance = {0.0, 0.0, 0.0, 0.0, 0.0,
                                           0.0, 0.0, 0.0, 0.0};
      mag_msg.magnetic_field_covariance[0] = 0.1;
      mag_msg.magnetic_field_covariance[4] = 0.1;
      mag_msg.magnetic_field_covariance[8] = 0.1;
      auto mag_pub =
          this->get_publisher<sensor_msgs::msg::MagneticField>(this->mag_pub_);
      if (mag_pub) {
        mag_pub->publish(mag_msg);
      }
    }

    // Publish GPS data
    if (json_obj.contains("latitude") && json_obj.contains("longitude") &&
        json_obj.contains("altitude")) {
      sensor_msgs::msg::NavSatFix gps_msg;
      gps_msg.header.stamp = stamp;
      gps_msg.header.frame_id = "gps_link";

      gps_msg.latitude = float(json_obj["latitude"]);
      gps_msg.longitude = float(json_obj["longitude"]);
      gps_msg.altitude = float(json_obj["altitude"]) * 100;

      // Assuming no covariance data is available
      gps_msg.position_covariance_type =
          sensor_msgs::msg::NavSatFix::COVARIANCE_TYPE_UNKNOWN;
      auto gps_pub =
          this->get_publisher<sensor_msgs::msg::NavSatFix>(this->gps_pub_);
      if (gps_pub) {
        gps_pub->publish(gps_msg);
      }
    }

    // Publish all RPM samples in the packet, each with its own timestamp
    if (json_obj.contains("rpms")) {
      std::vector<earth_rover_ros::RpmSample> rpm_samples;
      if (earth_rover_ros::parse_rpm_samples(json_obj["rpms"], rpm_samples)) {
        auto rpms_pub =
            this->get_publisher<earth_rover_msgs::msg::RPMs>(this->rpms_pub_);
        if (rpms_pub) {
          for (const auto &sample : rpm_samples) {
            earth_rover_msgs::msg::RPMs rpms_msg;
            rpms_msg.header.stamp =
                sample_stamp_to_ros_time(sample.timestamp, stamp);
            rpms_msg.header.frame_id = "base_link";
            rpms_msg.rpms = sample.rpms;
            rpms_pub->publish(rpms_msg);
          }
        }
      }
    }

    // Publish data
    earth_rover_msgs::msg::Data data_msg;
    data_msg.header.stamp = stamp;
    data_msg.header.frame_id = "base_link";

    // Publish lamp state
    if (json_obj.contains("lamp")) {
      data_msg.lamp = int(json_obj["lamp"]) == 1;
    }

    // Publish orientation
    if (json_obj.contains("orientation")) {
      data_msg.orientation = float(json_obj["orientation"]);
    }

    // Publish speed
    if (json_obj.contains("speed")) {
      data_msg.speed = float(json_obj["speed"]);
    }

    // Publish vibration
    if (json_obj.contains("vibration")) {
      data_msg.vibration = float(json_obj["vibration"]);
    }

    // Publish signal strength
    if (json_obj.contains("signal_level")) {
      data_msg.signal = int(json_obj["signal_level"]);
    }

    // Publish GPS signal strength
    if (json_obj.contains("gps_signal")) {
      data_msg.gps_signal = float(json_obj["gps_signal"]);
    }

    // Publish HDOP
    if (json_obj.contains("hdop")) {
      data_msg.hdop = float(json_obj["hdop"]);
    }

    // Publish distance_to_rtk_station
    if (json_obj.contains("distance_to_rtk_station")) {
      data_msg.distance_to_rtk_station =
          float(json_obj["distance_to_rtk_station"]);
    }

    auto data_pub =
        this->get_publisher<earth_rover_msgs::msg::Data>(this->data_pub_);
    if (data_pub) {
      data_pub->publish(data_msg);
    }

  } catch (nlohmann::json::parse_error &e) {
    RCLCPP_WARN(this->get_logger(), "Failed to parse message as JSON: %s",
                e.what());
    return;
  }
}

void EarthRoverNode::onSubscribeResult(const uint64_t requestId,
                                       const char *channelName,
                                       agora::rtm::RTM_ERROR_CODE errorCode) {
  RCLCPP_INFO(this->get_logger(),
              "onSubscribeResult: channel:%s, request id: %ld result: %d",
              channelName, requestId, errorCode);
}

void EarthRoverNode::onUnsubscribeResult(const uint64_t requestId,
                                         const char *channelName,
                                         agora::rtm::RTM_ERROR_CODE errorCode) {
  RCLCPP_INFO(this->get_logger(),
              "onUnsubscribeResult: channel:%s, request id: %ld result: %d",
              channelName, requestId, errorCode);
}