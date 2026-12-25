# Copyright (C) 2025 Miguel Ángel González Santamarta
#
# This program is free software: you can redistribute it and/or modify
# it under the terms of the GNU General Public License as published by
# the Free Software Foundation, either version 3 of the License, or
# (at your option) any later version.
#
# This program is distributed in the hope that it will be useful,
# but WITHOUT ANY WARRANTY; without even the implied warranty of
# MERCHANTABILITY or FITNESS FOR A PARTICULAR PURPOSE.  See the
# GNU General Public License for more details.
#
# You should have received a copy of the GNU General Public License
# along with this program.  If not, see <https://www.gnu.org/licenses/>.


import os

import xacro
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, OpaqueFunction
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def generate_launch_description():

    xacro_file = os.path.join(
        get_package_share_directory("earth_rover_description"),
        "robots/earth_rover.urdf.xacro",
    )

    use_sim_time = LaunchConfiguration("use_sim_time")
    use_sim_time_cmd = DeclareLaunchArgument(
        "use_sim_time",
        default_value="false",
        description="Use simulation clock for robot_state_publisher",
    )

    robot_version = LaunchConfiguration("robot_version")
    robot_version_cmd = DeclareLaunchArgument(
        "robot_version",
        default_value="old",
        description="EarthRover Mini+ hardware revision: 'old' or 'new'",
    )

    def launch_robot_state_publisher(context):
        version = context.perform_substitution(robot_version)
        if version not in ("old", "new"):
            raise RuntimeError(
                f"Invalid robot_version '{version}'. Expected 'old' or 'new'."
            )

        doc = xacro.process_file(
            xacro_file, mappings={"robot_version": version}
        )
        params = {
            "robot_description": doc.toxml(),
            "use_sim_time": use_sim_time,
        }

        robot_state_publisher_cmd = Node(
            name="robot_state_publisher",
            package="robot_state_publisher",
            executable="robot_state_publisher",
            output="screen",
            parameters=[params],
        )
        return [robot_state_publisher_cmd]

    ld = LaunchDescription()

    ld.add_action(use_sim_time_cmd)
    ld.add_action(robot_version_cmd)
    ld.add_action(OpaqueFunction(function=launch_robot_state_publisher))

    return ld
