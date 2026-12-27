# Copyright (C) 2025 Miguel Ángel González Santamarta
#
# Licensed under the Apache License, Version 2.0 (the "License");
# you may not use this file except in compliance with the License.
# You may obtain a copy of the License at
#
#     http://www.apache.org/licenses/LICENSE-2.0
#
# Unless required by applicable law or agreed to in writing, software
# distributed under the License is distributed on an "AS IS" BASIS,
# WITHOUT WARRANTIES OR CONDITIONS OF ANY KIND, either express or implied.
# See the License for the specific language governing permissions and
# limitations under the License.

import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch_ros.actions import Node


def generate_launch_description():
    package_share = get_package_share_directory("earth_rover_localization")
    ekf_config = os.path.join(package_share, "config", "ekf.yaml")
    imu_config = os.path.join(package_share, "config", "imu.yaml")

    return LaunchDescription(
        [
            Node(
                package="earth_rover_localization",
                executable="earth_rover_imu_calibrator",
                name="earth_rover_imu_calibrator",
                output="screen",
                parameters=[imu_config],
            ),
            Node(
                package="robot_localization",
                executable="ekf_node",
                name="ekf_filter_node",
                output="screen",
                parameters=[ekf_config],
                remappings=[("odometry/filtered", "odom")],
            ),
        ]
    )
