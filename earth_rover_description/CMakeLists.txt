cmake_minimum_required(VERSION 3.5)
project(earth_rover_description)

find_package(ament_cmake REQUIRED)

install(
  DIRECTORY config launch meshes urdf robots
  DESTINATION share/${PROJECT_NAME}
)

ament_package()
