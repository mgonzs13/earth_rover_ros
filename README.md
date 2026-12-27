# earth_rover_ros

ROS 2 workspace for controlling a FrodoBots Earth Rover Mini+ over Agora RTM/RTC, with robot description, wheel odometry, IMU calibration, and EKF localization.

## Installation

```bash
cd ~/ros2_ws/src
git clone https://github.com/mgonzs13/earth_rover_ros.git

cd ~/ros2_ws
rosdep install --from-paths src --ignore-src -r -y
colcon build --symlink-install
source install/setup.bash
```

### Agora SDK

This repository does not redistribute Agora's proprietary SDK. The `agora_sdk_vendor` package downloads the pinned Agora RTC `4.4.32` and RTM `2.2.4` Linux x86_64 archives from Agora during the build and installs them into your local workspace install tree. Using the SDK requires accepting the [Agora SDK License Agreement](https://www.agora.io/en/sdk-licence-agreement/); do not redistribute the downloaded archives or installed SDK files.

For an offline build, download the archives yourself and pass their paths via `-DAGORA_RTC_ARCHIVE=...` and `-DAGORA_RTM_ARCHIVE=...` to CMake. See `agora_sdk_vendor/README.md` for details.

## Usage

Launch the real robot with your FrodoBots SDK API token and bot slug:

```bash
ros2 launch earth_rover_bringup earth_rover.launch.py sdk_api_token:=<token> bot_slug:=<slug> robot_version:=old
```

The launch file requests Agora RTC/RTM credentials from the FrodoBots API at startup, so network access is required. You can also provide the arguments through the `FRODOBOT_API`, `FRODOBOT_SLUG`, and `FRODOBOT_VERSION` environment variables.

Available launch arguments are `sdk_api_token` (FrodoBots API token), `bot_slug` (bot slug), and `robot_version` (`old` or `new` hardware revision, default `old`).

Camera calibration is loaded automatically from `earth_rover_ros/config/front_camera.yaml` and `earth_rover_ros/config/rear_camera.yaml` (installed into the package share directory). If a file is absent, `CameraInfo` publication for that camera is disabled; if a file exists but is malformed or uncalibrated, `earth_rover_media_node` fails configuration.

The launch starts `robot_state_publisher`, `joint_state_publisher`, `earth_rover_node`, `earth_rover_media_node`, `earth_rover_odometry_node`, and the localization stack.

### Control and telemetry

- `/cmd_vel` (`geometry_msgs/msg/Twist`): subscribed by `earth_rover_node`; commands time out and stop the rover after 0.5 s without input (`cmd_vel_timeout`).
- `/set_lamp` (`std_srvs/srv/SetBool`): service provided by `earth_rover_node` to turn the lamp on or off.
- `/battery`, `/imu`, `/mag`, `/gps`, `/rpms`, `/data`: telemetry published by `earth_rover_node`. Header timestamps use the rover capture timestamp when present: per-sample timestamps for IMU, magnetometer and RPM records, and the packet timestamp for battery, GPS and `Data`. Local receive time is used only when the rover value is missing or invalid.
- `/camera/front/image_raw`, `/camera/rear/image_raw`: camera images published by `earth_rover_media_node` in `front_camera_optical_frame` and `rear_camera_optical_frame` (z forward, x right, y down). These carry local receipt time because the Agora RTC receive path does not expose rover capture timestamps.
- `/camera/front/camera_info`, `/camera/rear/camera_info`: `sensor_msgs/msg/CameraInfo` published when the corresponding YAML file exists in the package `config` directory. Each message copies the loaded calibration and uses the same timestamp and optical frame as the matching image; calibration is only published when its configured width and height match the received image. No default or placeholder intrinsics are used.
- `/cmd_vel` and `/set_lamp` are created only after Agora RTM login succeeds.

Example commands:

```bash
ros2 run teleop_twist_keyboard teleop_twist_keyboard
ros2 service call /set_lamp std_srvs/srv/SetBool "{data: true}"
```

### Odometry and localization

- `earth_rover_odometry_node` converts `/rpms` (two or four wheel RPM samples) into wheel odometry on `/odom` by default; the bringup launch remaps the output to `/wheel/odom` and disables its TF. It uses the CAD wheel radius (`0.046965 m`) and track width (`0.148622 m`), trapezoidal velocity integration between samples, and a calibrated `yaw_scale` (default `0.23615316099519165`) to correct skid-steer heading drift.
- The translational scale still uses the CAD wheel radius; calibrating linear distance requires a measured straight-line run to refine `wheel_radius`.
- `earth_rover_imu_calibrator` subscribes to `/imu` and publishes `/imu/calibrated` with the configured yaw bias removed and yaw-rate covariance applied.
- The `robot_localization` EKF fuses body-frame velocity from `/wheel/odom` with yaw rate from `/imu/calibrated` and publishes the fused `/odom` topic plus the `odom` to `base_footprint` TF.
- You can start just the localization stack with `ros2 launch earth_rover_localization ekf.launch.py` when `/wheel/odom` and `/imu/calibrated` are already available.

## Audio

`earth_rover_media_node` exposes two Agora RTC audio topics using `earth_rover_msgs/msg/AudioChunk`:

```msg
std_msgs/Header header
uint32 sample_rate
uint8 channels
int16[] samples
```

`sample_rate` is in Hz, `channels` is `1` (mono) or `2` (stereo), and `samples` is interleaved signed 16-bit PCM.

- `audio/mic` (published by `earth_rover_media_node`): continuous rover microphone audio. Rover UID `1000` is preferred; UID `1001` is used as a fallback when `1000` is idle.
- `audio/speaker` (subscribed by `earth_rover_media_node`): PCM chunks played through the rover speaker. Publish at real-time pace for live audio. The node adds about 1 second of lead and tail silence and streams the audio to Agora.

Supported sample rates are `8000`, `16000`, `32000`, `44100`, and `48000` Hz. The node does not resample or downmix, and it accepts one stream format at a time: a chunk with a different rate or channel count is rejected while audio is queued.

Microphone audio format can be configured with node parameters:

- `audio_sample_rate` (default `48000`)
- `audio_channels` (default `1`)

### Audio bridge scripts

With `earth_rover_media_node` running, two helper scripts bridge the computer's
audio devices to the ROS audio topics. They require the `alsa-utils` commands
`arecord` and `aplay`; list devices with `arecord -l` and `aplay -l`.

Send the computer microphone to the rover speaker:

```bash
ros2 run earth_rover_ros publish_computer_mic.py
ros2 run earth_rover_ros publish_computer_mic.py --device plughw:1,0
```

Play the rover microphone on the computer speakers:

```bash
ros2 run earth_rover_ros play_robot_mic.py
ros2 run earth_rover_ros play_robot_mic.py --device plughw:1,0
```

Both scripts accept `--topic` to override the default `/audio/speaker` or
`/audio/mic` topic. `publish_computer_mic.py` also accepts `--sample-rate`
(default `48000`) and `--channels` (default `1`).
