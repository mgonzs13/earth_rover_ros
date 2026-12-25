cmake_minimum_required(VERSION 3.8)
project(earth_rover_msgs)

# find dependencies
find_package(ament_cmake REQUIRED)
find_package(rosidl_default_generators REQUIRED)
find_package(std_msgs REQUIRED)

rosidl_generate_interfaces(${PROJECT_NAME}
  "msg/Data.msg"
  "msg/RPMs.msg"
  "msg/AudioChunk.msg"

  DEPENDENCIES std_msgs
)

ament_package()
