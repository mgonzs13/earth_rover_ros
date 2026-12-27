# Camera calibration

Place standard ROS `CameraInfo` YAML files here:

- `front_camera.yaml` for `/camera/front/camera_info`
- `rear_camera.yaml` for `/camera/rear/camera_info`

If a file is absent, `earth_rover_media_node` leaves that camera's `CameraInfo` publication disabled. If a file exists but is malformed or uncalibrated, node configuration fails.

Rebuild the package (`colcon build --packages-select earth_rover_ros --symlink-install`) after adding or replacing calibration files so they are installed into the package share directory.
