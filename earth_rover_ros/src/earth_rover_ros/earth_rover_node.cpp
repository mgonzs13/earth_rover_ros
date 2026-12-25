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
#include <limits>

#include "earth_rover_ros/earth_rover_node.hpp"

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
  this->rtm_client_ = createAgoraRtmClient(config, errorCode);
  if (!this->rtm_client_ || errorCode != 0) {
    RCLCPP_ERROR(this->get_logger(),
                 "[%s] Failed to create RTM client, error: %d",
                 this->get_name(), errorCode);
    return rclcpp_lifecycle::node_interfaces::LifecycleNodeInterface::
        CallbackReturn::ERROR;
  }

  // Login to the RTM service
  uint64_t requestId = 0;
  this->rtm_client_->login(this->agora_token_.c_str(), requestId);

  // Create a publishers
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

  RCLCPP_INFO(this->get_logger(), "[%s] Activated", this->get_name());

  return rclcpp_lifecycle::node_interfaces::LifecycleNodeInterface::
      CallbackReturn::SUCCESS;
}

rclcpp_lifecycle::node_interfaces::LifecycleNodeInterface::CallbackReturn
EarthRoverNode::on_deactivate(const rclcpp_lifecycle::State &) {

  RCLCPP_INFO(this->get_logger(), "[%s] Deactivating...", this->get_name());

  uint64_t requestId = 0;
  this->rtm_client_->logout(requestId);
  this->rtm_client_->release();
  this->rtm_client_ = nullptr;

  this->battery_pub_.reset();
  this->battery_pub_ = nullptr;

  this->imu_pub_.reset();
  this->imu_pub_ = nullptr;

  this->mag_pub_.reset();
  this->mag_pub_ = nullptr;

  this->gps_pub_.reset();
  this->gps_pub_ = nullptr;

  this->rpms_pub_.reset();
  this->rpms_pub_ = nullptr;

  this->data_pub_.reset();
  this->data_pub_ = nullptr;

  this->cmd_vel_sub_.reset();
  this->cmd_vel_sub_ = nullptr;

  this->lamp_service_.reset();
  this->lamp_service_ = nullptr;

  RCLCPP_INFO(this->get_logger(), "[%s] Deactivated", this->get_name());

  return rclcpp_lifecycle::node_interfaces::LifecycleNodeInterface::
      CallbackReturn::SUCCESS;
}

rclcpp_lifecycle::node_interfaces::LifecycleNodeInterface::CallbackReturn
EarthRoverNode::on_cleanup(const rclcpp_lifecycle::State &) {

  RCLCPP_INFO(this->get_logger(), "[%s] Cleaning up...", this->get_name());
  RCLCPP_INFO(this->get_logger(), "[%s] Cleaned up", this->get_name());

  return rclcpp_lifecycle::node_interfaces::LifecycleNodeInterface::
      CallbackReturn::SUCCESS;
}

rclcpp_lifecycle::node_interfaces::LifecycleNodeInterface::CallbackReturn
EarthRoverNode::on_shutdown(const rclcpp_lifecycle::State &) {

  RCLCPP_INFO(this->get_logger(), "[%s] Shutting down...", this->get_name());
  RCLCPP_INFO(this->get_logger(), "[%s] Shutted down", this->get_name());

  return rclcpp_lifecycle::node_interfaces::LifecycleNodeInterface::
      CallbackReturn::SUCCESS;
}

void EarthRoverNode::cmd_vel_callback(
    const geometry_msgs::msg::Twist::SharedPtr msg) {
  // Clamp the linear and angular speeds
  float linear_x =
      std::clamp(static_cast<float>(msg->linear.x), -this->max_linear_speed_,
                 this->max_linear_speed_);
  float angular_z =
      std::clamp(static_cast<float>(msg->angular.z), -this->max_angular_speed_,
                 this->max_angular_speed_);

  // Normalize the speeds between -1 and 1
  float normalized_linear_x = linear_x / this->max_linear_speed_;
  float normalized_angular_z = angular_z / this->max_angular_speed_;

  // Normalize diagonal speed
  if (normalized_angular_z != 0 && normalized_angular_z != 0) {

    float factor = std::sqrt(normalized_linear_x * normalized_linear_x +
                             normalized_angular_z * normalized_angular_z);
    if (factor > 1.0) {
      factor = 1.0 / factor;
    }

    normalized_angular_z *= factor;
    normalized_angular_z *= factor;
  }

  // Create json object
  nlohmann::json json_obj;
  json_obj["linear"] = normalized_linear_x;
  json_obj["angular"] = normalized_angular_z;

  std::string message = json_obj.dump();
  this->send_message_to_peer(json_obj);
}

void EarthRoverNode::set_lamp_callback(
    const std::shared_ptr<std_srvs::srv::SetBool::Request> request,
    std::shared_ptr<std_srvs::srv::SetBool::Response> response) {

  nlohmann::json json_obj;
  json_obj["linear"] = 0.0;
  json_obj["angular"] = 0.0;
  json_obj["lamp"] = request->data ? 1 : 0;

  std::string message = json_obj.dump();
  this->send_message_to_peer(json_obj);

  response->success = true;
  response->message = request->data ? "Lamp turned ON" : "Lamp turned OFF";
  RCLCPP_INFO(this->get_logger(), "Lamp state set to: %s",
              request->data ? "ON" : "OFF");
}

void EarthRoverNode::send_message_to_peer(nlohmann::json json_obj) {
  // Publish the command to the RTM channel
  agora::rtm::PublishOptions options;
  options.channelType = agora::rtm::RTM_CHANNEL_TYPE_USER;
  options.messageType = agora::rtm::RTM_MESSAGE_TYPE_STRING;
  options.customType = nullptr;
  options.storeInHistory = false;

  uint64_t requestId = 0;
  RCLCPP_INFO(this->get_logger(), "Publishing to RTM: %s",
              json_obj.dump().c_str());
  this->rtm_client_->publish(this->agora_bot_uid_.c_str(),
                             json_obj.dump().c_str(), json_obj.dump().length(),
                             options, requestId);
}

/**
 ******** Agora RTM Event Handlers ******
 */
void EarthRoverNode::onLoginResult(const uint64_t requestId,
                                   agora::rtm::RTM_ERROR_CODE errorCode) {
  RCLCPP_INFO(this->get_logger(),
              "onLoginResult, request id: %ld, errorCode: %d", requestId,
              errorCode);

  if (errorCode == agora::rtm::RTM_ERROR_OK) {
    uint64_t requestId1 = 0;

    // Create a subscription for cmd_vel
    this->cmd_vel_sub_ = this->create_subscription<geometry_msgs::msg::Twist>(
        "cmd_vel", 10,
        std::bind(&EarthRoverNode::cmd_vel_callback, this,
                  std::placeholders::_1));

    // Create a service to set the lamp state
    this->lamp_service_ = this->create_service<std_srvs::srv::SetBool>(
        "set_lamp", std::bind(&EarthRoverNode::set_lamp_callback, this,
                              std::placeholders::_1, std::placeholders::_2));

    // Subscribe to the channel
    this->rtm_client_->subscribe(this->agora_channel_name_.c_str(),
                                 agora::rtm::SubscribeOptions(), requestId1);
  }
}

void EarthRoverNode::onLogoutResult(const uint64_t requestId,
                                    agora::rtm::RTM_ERROR_CODE errorCode) {
  RCLCPP_INFO(this->get_logger(),
              "onLogoutResult, request id: %ld, errorCode: %d", requestId,
              errorCode);
}

void EarthRoverNode::onConnectionStateChanged(
    const char *channelName, agora::rtm::RTM_CONNECTION_STATE state,
    agora::rtm::RTM_CONNECTION_CHANGE_REASON reason) {
  RCLCPP_INFO(
      this->get_logger(),
      "onConnectionStateChanged, channelName: %s, state: %d, reason: %d",
      channelName, state, reason);
}

void EarthRoverNode::onLinkStateEvent(const LinkStateEvent &event) {
  RCLCPP_INFO(this->get_logger(),
              "onLinkStateEvent, state: %d -> %d, operation: %d, reason: %s",
              event.previousState, event.currentState, event.operation,
              event.reason);
}

void EarthRoverNode::onPublishResult(const uint64_t requestId,
                                     agora::rtm::RTM_ERROR_CODE errorCode) {
  RCLCPP_INFO(this->get_logger(), "onPublishResult request id: %ld result: %d",
              requestId, errorCode);
}

void EarthRoverNode::onMessageEvent(const MessageEvent &event) {
  RCLCPP_DEBUG(this->get_logger(), "receive message from: %s, message: %s",
               event.publisher, event.message);

  try {
    nlohmann::json json_obj = nlohmann::json::parse(event.message);
    auto stamp = this->now();

    // Publish battery
    if (json_obj.contains("battery") && json_obj.contains("voltage") &&
        json_obj.contains("current")) {

      sensor_msgs::msg::BatteryState msg;
      msg.header.stamp = stamp;
      msg.percentage = json_obj["battery"].get<float>() / 100.0f;
      msg.voltage = json_obj["voltage"].get<float>();
      msg.current = json_obj["current"].get<float>() / 1000.0f;
      msg.charge = std::numeric_limits<double>::quiet_NaN();
      this->battery_pub_->publish(msg);
    }

    // Publish IMU data
    if (json_obj.contains("accels") && json_obj.contains("gyros")) {
      sensor_msgs::msg::Imu imu_msg;
      imu_msg.header.stamp = stamp;
      imu_msg.header.frame_id = "imu_link";

      // Assuming accels and gyros are arrays of floats
      if (json_obj["accels"].is_array() && json_obj["gyros"].is_array() &&
          !json_obj["accels"].empty() && !json_obj["gyros"].empty()) {
        const auto &last_acc = json_obj["accels"].back();

        imu_msg.linear_acceleration.x = last_acc[0].get<float>() * GRAVITY;
        imu_msg.linear_acceleration.y = last_acc[1].get<float>() * GRAVITY;
        imu_msg.linear_acceleration.z = -last_acc[2].get<float>() * GRAVITY;

        imu_msg.linear_acceleration_covariance = {0.0, 0.0, 0.0, 0.0, 0.0,
                                                  0.0, 0.0, 0.0, 0.0};
        imu_msg.linear_acceleration_covariance[0] = 0.1;
        imu_msg.linear_acceleration_covariance[4] = 0.1;
        imu_msg.linear_acceleration_covariance[8] = 0.1;

        const auto &last_gyro = json_obj["gyros"].back();
        imu_msg.angular_velocity.x = last_gyro[0].get<float>() * (M_PI / 180.0);
        imu_msg.angular_velocity.y = last_gyro[1].get<float>() * (M_PI / 180.0);
        imu_msg.angular_velocity.z = last_gyro[2].get<float>() * (M_PI / 180.0);

        imu_msg.angular_velocity_covariance = {0.0, 0.0, 0.0, 0.0, 0.0,
                                               0.0, 0.0, 0.0, 0.0};
        imu_msg.angular_velocity_covariance[0] = 0.1;
        imu_msg.angular_velocity_covariance[4] = 0.1;
        imu_msg.angular_velocity_covariance[8] = 0.1;

        this->imu_pub_->publish(imu_msg);
      }
    }

    // Publish magnetic field data
    if (json_obj.contains("mags") && json_obj["mags"].is_array() &&
        !json_obj["mags"].empty()) {
      sensor_msgs::msg::MagneticField mag_msg;
      mag_msg.header.stamp = stamp;
      mag_msg.header.frame_id = "imu_link";

      const auto &last_mag = json_obj["mags"].back();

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
      this->mag_pub_->publish(mag_msg);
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
      this->gps_pub_->publish(gps_msg);
    }

    // Publish RPMs
    if (json_obj.contains("rpms") && json_obj["rpms"].is_array() &&
        !json_obj["rpms"].empty()) {
      earth_rover_msgs::msg::RPMs rpms_msg;
      rpms_msg.header.stamp = stamp;
      rpms_msg.header.frame_id = "base_link";

      const auto &last_rpm = json_obj["rpms"].back();

      if (last_rpm.is_array()) {
        for (const auto &rpm : last_rpm) {
          if (!rpm.is_number()) {
            continue;
          }
          float value = rpm.get<float>();
          // The last entry of each RPM record is a unix timestamp.
          if (value > 1e8f) {
            continue;
          }
          rpms_msg.rpms.push_back(value);
        }
      }
      this->rpms_pub_->publish(rpms_msg);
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

    this->data_pub_->publish(data_msg);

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