cmake_minimum_required(VERSION 3.8)
project(earth_rover_ros)

if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-Wall -Wextra -Wpedantic)
endif()

include_directories(include)

# find dependencies
find_package(ament_cmake REQUIRED)
find_package(agora_sdk_vendor REQUIRED)
find_package(nlohmann_json REQUIRED)
find_package(rclcpp REQUIRED)
find_package(rclcpp_lifecycle REQUIRED)
find_package(std_msgs REQUIRED)
find_package(std_srvs REQUIRED)
find_package(sensor_msgs REQUIRED)
find_package(geometry_msgs REQUIRED)
find_package(nav_msgs REQUIRED)
find_package(tf2_ros REQUIRED)
find_package(ament_index_cpp REQUIRED)
find_package(camera_calibration_parsers REQUIRED)
find_package(earth_rover_msgs REQUIRED)

# nodes
add_executable(earth_rover_node
  src/earth_rover_ros/earth_rover_node.cpp
  src/earth_rover_ros/control_utils.cpp
  src/earth_rover_ros/telemetry_utils.cpp
  src/earth_rover_main.cpp
)
target_link_libraries(earth_rover_node
  agora_sdk_vendor::rtm_sdk
  nlohmann_json::nlohmann_json
  rclcpp::rclcpp
  rclcpp_lifecycle::rclcpp_lifecycle
  ${std_msgs_TARGETS}
  ${std_srvs_TARGETS}
  ${sensor_msgs_TARGETS}
  ${geometry_msgs_TARGETS}
  ${earth_rover_msgs_TARGETS}
)
install(TARGETS
  earth_rover_node
  DESTINATION lib/${PROJECT_NAME}
)

add_executable(earth_rover_media_node
  src/earth_rover_ros/earth_rover_media_node.cpp
  src/earth_rover_ros/video_frame_converter.cpp
  src/earth_rover_ros/audio_utils.cpp
  src/earth_rover_ros/camera_info_utils.cpp
  src/earth_rover_media_main.cpp
)
target_link_libraries(earth_rover_media_node
  agora_sdk_vendor::rtc_sdk
  nlohmann_json::nlohmann_json
  rclcpp::rclcpp
  rclcpp_lifecycle::rclcpp_lifecycle
  ament_index_cpp::ament_index_cpp
  camera_calibration_parsers::camera_calibration_parsers
  ${std_msgs_TARGETS}
  ${std_srvs_TARGETS}
  ${sensor_msgs_TARGETS}
  ${geometry_msgs_TARGETS}
  ${earth_rover_msgs_TARGETS}
)
install(TARGETS
  earth_rover_media_node
  DESTINATION lib/${PROJECT_NAME}
)

add_executable(earth_rover_odometry_node
  src/earth_rover_ros/earth_rover_odometry_node.cpp
  src/earth_rover_ros/odometry_utils.cpp
  src/earth_rover_odometry_main.cpp
)
target_link_libraries(earth_rover_odometry_node
  rclcpp::rclcpp
  ${nav_msgs_TARGETS}
  ${geometry_msgs_TARGETS}
  ${earth_rover_msgs_TARGETS}
  tf2_ros::tf2_ros
)
install(TARGETS
  earth_rover_odometry_node
  DESTINATION lib/${PROJECT_NAME}
)

install(PROGRAMS
  scripts/publish_computer_mic.py
  scripts/play_robot_mic.py
  DESTINATION lib/${PROJECT_NAME}
)

install(DIRECTORY config
  DESTINATION share/${PROJECT_NAME}
)

if(BUILD_TESTING)
  find_package(ament_cmake_gtest REQUIRED)
  ament_add_gtest(test_video_frame_converter
    test/test_video_frame_converter.cpp
    src/earth_rover_ros/video_frame_converter.cpp
  )
  if(TARGET test_video_frame_converter)
    target_link_libraries(test_video_frame_converter agora_sdk_vendor::rtc_sdk)
  endif()

  ament_add_gtest(test_camera_utils
    test/test_camera_utils.cpp
  )

  ament_add_gtest(test_camera_info_utils
    test/test_camera_info_utils.cpp
    src/earth_rover_ros/camera_info_utils.cpp
  )
  if(TARGET test_camera_info_utils)
    target_link_libraries(test_camera_info_utils
      camera_calibration_parsers::camera_calibration_parsers
      ${sensor_msgs_TARGETS}
    )
  endif()

  ament_add_gtest(test_earth_rover_media_node
    test/test_earth_rover_media_node.cpp
    src/earth_rover_ros/earth_rover_media_node.cpp
    src/earth_rover_ros/video_frame_converter.cpp
    src/earth_rover_ros/audio_utils.cpp
    src/earth_rover_ros/camera_info_utils.cpp
  )
  if(TARGET test_earth_rover_media_node)
    target_link_libraries(test_earth_rover_media_node
      agora_sdk_vendor::rtc_sdk
      nlohmann_json::nlohmann_json
      rclcpp::rclcpp
      rclcpp_lifecycle::rclcpp_lifecycle
      ament_index_cpp::ament_index_cpp
      camera_calibration_parsers::camera_calibration_parsers
      ${std_msgs_TARGETS}
      ${std_srvs_TARGETS}
      ${sensor_msgs_TARGETS}
      ${geometry_msgs_TARGETS}
      ${earth_rover_msgs_TARGETS}
    )
  endif()

  ament_add_gtest(test_audio_utils
    test/test_audio_utils.cpp
    src/earth_rover_ros/audio_utils.cpp
  )
  if(TARGET test_audio_utils)
    target_link_libraries(test_audio_utils
      agora_sdk_vendor::rtc_sdk
      ${earth_rover_msgs_TARGETS}
    )
  endif()

  ament_add_gtest(test_control_utils
    test/test_control_utils.cpp
    src/earth_rover_ros/control_utils.cpp
  )
  if(TARGET test_control_utils)
    target_link_libraries(test_control_utils
      nlohmann_json::nlohmann_json
    )
  endif()

  ament_add_gtest(test_telemetry_utils
    test/test_telemetry_utils.cpp
    src/earth_rover_ros/telemetry_utils.cpp
  )
  if(TARGET test_telemetry_utils)
    target_link_libraries(test_telemetry_utils
      nlohmann_json::nlohmann_json
    )
  endif()

  ament_add_gtest(test_odometry_utils
    test/test_odometry_utils.cpp
    src/earth_rover_ros/odometry_utils.cpp
  )

  ament_add_gtest(test_earth_rover_odometry_node
    test/test_earth_rover_odometry_node.cpp
    src/earth_rover_ros/earth_rover_odometry_node.cpp
    src/earth_rover_ros/odometry_utils.cpp
  )
  if(TARGET test_earth_rover_odometry_node)
    target_link_libraries(test_earth_rover_odometry_node
      rclcpp::rclcpp
      ${nav_msgs_TARGETS}
      ${geometry_msgs_TARGETS}
      ${earth_rover_msgs_TARGETS}
      tf2_ros::tf2_ros
    )
  endif()

  find_package(ament_lint_auto REQUIRED)
  # the following line skips the linter which checks for copyrights
  # comment the line when a copyright and license is added to all source files
  set(ament_cmake_copyright_FOUND TRUE)
  # the following line skips cpplint (only works in a git repo)
  # comment the line when this package is in a git repo and when
  # a copyright and license is added to all source files
  set(ament_cmake_cpplint_FOUND TRUE)
  ament_lint_auto_find_test_dependencies()
endif()

ament_package()
