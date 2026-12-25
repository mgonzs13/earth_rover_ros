cmake_minimum_required(VERSION 3.8)
project(earth_rover_localization)

# find dependencies
find_package(ament_cmake REQUIRED)

install(DIRECTORY
  config
  launch
  DESTINATION share/${PROJECT_NAME}/
)

ament_package()
