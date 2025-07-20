
cmake_minimum_required(VERSION 3.5)
project(earth_rover_gazebo)


find_package(ament_cmake REQUIRED)
find_package(earth_rover_description REQUIRED)
find_package(rviz2 REQUIRED)
find_package(gazebo_ros REQUIRED)
find_package(controller_manager REQUIRED)

install(
  DIRECTORY launch maps worlds
  DESTINATION share/${PROJECT_NAME}
)

ament_package()
