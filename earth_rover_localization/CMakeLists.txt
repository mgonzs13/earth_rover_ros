cmake_minimum_required(VERSION 3.8)
project(earth_rover_localization)

if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-Wall -Wextra -Wpedantic)
endif()

# find dependencies
find_package(ament_cmake REQUIRED)
find_package(rclcpp REQUIRED)
find_package(sensor_msgs REQUIRED)

add_executable(earth_rover_imu_calibrator
  src/earth_rover_localization/imu_calibrator_node.cpp
  src/earth_rover_imu_calibrator_main.cpp
)
target_include_directories(earth_rover_imu_calibrator PUBLIC
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
  $<INSTALL_INTERFACE:include>
)
target_link_libraries(earth_rover_imu_calibrator
  rclcpp::rclcpp
  ${sensor_msgs_TARGETS}
)

install(TARGETS
  earth_rover_imu_calibrator
  DESTINATION lib/${PROJECT_NAME}
)

install(DIRECTORY
  config
  launch
  DESTINATION share/${PROJECT_NAME}/
)

ament_package()
