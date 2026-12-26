// Copyright (C) 2025 Miguel Ángel González Santamarta
//
// This program is free software: you can redistribute it and/or modify
// it under the terms of the GNU General Public License as published by
// the Free Software Foundation, either version 3 of the License, or
// (at your option) any later version.
//
// This program is distributed in the hope that it will be useful,
// but WITHOUT ANY WARRANTY; without even the implied warranty of
// MERCHANTABILITY or FITNESS FOR A PARTICULAR PURPOSE.  See the
// GNU General Public License for more details.
//
// You should have received a copy of the GNU General Public License
// along with this program.  If not, see <https://www.gnu.org/licenses/>.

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
