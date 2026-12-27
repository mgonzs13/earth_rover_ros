// Copyright (C) 2025 Miguel Ángel González Santamarta
//
// Licensed under the Apache License, Version 2.0 (the "License");
// you may not use this file except in compliance with the License.
// You may obtain a copy of the License at
//
//     http://www.apache.org/licenses/LICENSE-2.0
//
// Unless required by applicable law or agreed to in writing, software
// distributed under the License is distributed on an "AS IS" BASIS,
// WITHOUT WARRANTIES OR CONDITIONS OF ANY KIND, either express or implied.
// See the License for the specific language governing permissions and
// limitations under the License.

#pragma once

#include <vector>

namespace earth_rover_ros {

struct WheelVelocities {
  double linear{0.0};
  double angular{0.0};
};

struct OdometryPose {
  double x{0.0};
  double y{0.0};
  double yaw{0.0};
};

bool wheel_velocities_from_rpms(const std::vector<float> &rpms,
                                double wheel_radius, double track_width,
                                WheelVelocities &velocities,
                                double yaw_scale = 1.0);

OdometryPose integrate_odometry(const OdometryPose &pose,
                                const WheelVelocities &velocities, double dt);

OdometryPose integrate_odometry(const OdometryPose &pose,
                                const WheelVelocities &previous_velocities,
                                const WheelVelocities &current_velocities,
                                double dt);

bool valid_covariance_diagonal(const std::vector<double> &diagonal);

} // namespace earth_rover_ros
