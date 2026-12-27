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

#include <memory>

#include "earth_rover_ros/earth_rover_media_node.hpp"

int main(int argc, char *argv[]) {

  rclcpp::init(argc, argv);

  using CallbackReturn =
      rclcpp_lifecycle::node_interfaces::LifecycleNodeInterface::CallbackReturn;

  auto node = std::make_shared<EarthRoverMediaNode>();
  CallbackReturn transition_result = CallbackReturn::FAILURE;
  node->configure(transition_result);
  if (transition_result != CallbackReturn::SUCCESS) {
    RCLCPP_ERROR(node->get_logger(),
                 "Failed to configure earth_rover_media_node");
    rclcpp::shutdown();
    return 1;
  }

  node->activate(transition_result);
  if (transition_result != CallbackReturn::SUCCESS) {
    RCLCPP_ERROR(node->get_logger(),
                 "Failed to activate earth_rover_media_node");
    rclcpp::shutdown();
    return 1;
  }

  rclcpp::executors::SingleThreadedExecutor executor;
  executor.add_node(node->get_node_base_interface());

  executor.spin();

  // rclcpp's SIGINT handler shuts down the context before spin() returns, so
  // lifecycle transition calls can no longer publish transition events. Run
  // the cleanup callbacks directly to disconnect the RTC session.
  const auto &state = node->get_current_state();
  node->on_deactivate(state);
  node->on_shutdown(state);

  executor.remove_node(node->get_node_base_interface());
  node.reset();

  rclcpp::shutdown();

  return 0;
}