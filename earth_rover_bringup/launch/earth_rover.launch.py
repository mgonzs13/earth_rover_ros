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

import requests
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription, LaunchContext
from launch.actions import (
    DeclareLaunchArgument,
    IncludeLaunchDescription,
    OpaqueFunction,
)
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def generate_launch_description():

    FRODOBOTS_API_URL = "https://frodobots-web-api.onrender.com/api/v1"
    robot_version = LaunchConfiguration("robot_version")

    def retrieve_tokens(headers, bot_slug):
        data = {"bot_slug": bot_slug}
        response = requests.post(
            FRODOBOTS_API_URL + "/sdk/token",
            headers=headers,
            json=data,
            timeout=15,
        )
        response.raise_for_status()

        payload = response.json()
        required_fields = (
            "APP_ID",
            "USERID",
            "RTM_TOKEN",
            "RTC_TOKEN",
            "CHANNEL_NAME",
            "BOT_UID",
        )
        missing_fields = [field for field in required_fields if not payload.get(field)]
        if missing_fields:
            raise RuntimeError(
                "FrodoBots token API response is missing required fields: "
                + ", ".join(missing_fields)
            )

        return payload

    def run_earth_rover(context: LaunchContext, sdk_api_token, bot_slug):
        sdk_api_token = context.perform_substitution(sdk_api_token)
        bot_slug = context.perform_substitution(bot_slug)

        headers = {
            "Content-Type": "application/json",
            "Authorization": f"Bearer {sdk_api_token}",
        }

        response_data = retrieve_tokens(headers, bot_slug)

        params = {
            "agora_app_id": str(response_data.get("APP_ID")),
            "agora_user_id": str(response_data.get("USERID")),
            "agora_rtm_token": str(response_data.get("RTM_TOKEN")),
            "agora_rtc_token": str(response_data.get("RTC_TOKEN")),
            "agora_channel_name": str(response_data.get("CHANNEL_NAME")),
            "agora_bot_uid": str(response_data.get("BOT_UID")),
        }

        description_launch = IncludeLaunchDescription(
            PythonLaunchDescriptionSource(
                os.path.join(
                    get_package_share_directory("earth_rover_description"),
                    "launch",
                    "robot_state_publisher.launch.py",
                )
            ),
            launch_arguments={
                "use_sim_time": "false",
                "robot_version": robot_version,
            }.items(),
        )

        joint_state_publisher_cmd = Node(
            name="joint_state_publisher",
            package="joint_state_publisher",
            executable="joint_state_publisher",
            output="screen",
        )

        localization_launch = IncludeLaunchDescription(
            PythonLaunchDescriptionSource(
                os.path.join(
                    get_package_share_directory("earth_rover_localization"),
                    "launch",
                    "ekf.launch.py",
                )
            )
        )

        return [
            description_launch,
            joint_state_publisher_cmd,
            Node(
                package="earth_rover_ros",
                executable="earth_rover_node",
                name="earth_rover_node",
                parameters=[params],
            ),
            Node(
                package="earth_rover_ros",
                executable="earth_rover_media_node",
                name="earth_rover_media_node",
                parameters=[params],
            ),
            Node(
                package="earth_rover_ros",
                executable="earth_rover_odometry_node",
                name="earth_rover_odometry_node",
                parameters=[{"publish_tf": False}],
                remappings=[("odom", "wheel/odom")],
            ),
            localization_launch,
        ]

    sdk_api_token = LaunchConfiguration("sdk_api_token")
    sdk_api_token_cmd = DeclareLaunchArgument(
        "sdk_api_token",
        default_value=os.environ.get("FRODOBOT_API", ""),
        description="API token for the FrodoBots SDK",
    )

    bot_slug = LaunchConfiguration("bot_slug")
    bot_slug_cmd = DeclareLaunchArgument(
        "bot_slug",
        default_value=os.environ.get("FRODOBOT_SLUG", ""),
        description="Slug of the bot to control",
    )

    robot_version_cmd = DeclareLaunchArgument(
        "robot_version",
        default_value=os.environ.get("FRODOBOT_VERSION", "old"),
        description="EarthRover Mini+ hardware revision: 'old' or 'new'",
    )

    return LaunchDescription(
        [
            sdk_api_token_cmd,
            bot_slug_cmd,
            robot_version_cmd,
            OpaqueFunction(function=run_earth_rover, args=[sdk_api_token, bot_slug]),
        ]
    )
