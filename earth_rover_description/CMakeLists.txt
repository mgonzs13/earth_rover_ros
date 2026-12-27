cmake_minimum_required(VERSION 3.5)
project(earth_rover_description)

find_package(ament_cmake REQUIRED)

install(
  DIRECTORY launch meshes urdf robots
  DESTINATION share/${PROJECT_NAME}
)

if(BUILD_TESTING)
  find_package(ament_cmake_pytest REQUIRED)
  ament_add_pytest_test(
    test_camera_optical_frames
    test/test_camera_optical_frames.py
  )
endif()

ament_package()
