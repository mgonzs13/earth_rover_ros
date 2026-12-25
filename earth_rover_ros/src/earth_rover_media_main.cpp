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