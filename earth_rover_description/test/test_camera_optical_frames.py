# Copyright (C) 2025 Miguel Ángel González Santamarta
#
# This program is free software: you can redistribute it and/or modify
# it under the terms of the GNU General Public License as published by
# the Free Software Foundation, either version 3 of the License, or
# (at your option) any later version.
#
# This program is distributed in the hope that it will be useful,
# but WITHOUT ANY WARRANTY; without even the implied warranty of
# MERCHANTABILITY or FITNESS FOR A PARTICULAR PURPOSE.  See the
# GNU General Public License for more details.
#
# You should have received a copy of the GNU General Public License
# along with this program.  If not, see <https://www.gnu.org/licenses/>.

import math
import os
import xml.etree.ElementTree as ET

from ament_index_python.packages import get_package_share_directory
import pytest
import xacro


def _rotation_matrix(roll, pitch, yaw):
    cr, sr = math.cos(roll), math.sin(roll)
    cp, sp = math.cos(pitch), math.sin(pitch)
    cy, sy = math.cos(yaw), math.sin(yaw)
    return [
        [cy * cp, cy * sp * sr - sy * cr, cy * sp * cr + sy * sr],
        [sy * cp, sy * sp * sr + cy * cr, sy * sp * cr - cy * sr],
        [-sp, cp * sr, cp * cr],
    ]


def _matmul(a, b):
    return [
        [sum(a[row][k] * b[k][col] for k in range(3)) for col in range(3)]
        for row in range(3)
    ]


def _origin_rpy(joint):
    origin = joint.find("origin")
    assert origin is not None
    return [float(value) for value in origin.get("rpy", "0 0 0").split()]


def _load_robot(robot_version):
    xacro_file = os.path.join(
        get_package_share_directory("earth_rover_description"),
        "robots",
        "earth_rover.urdf.xacro",
    )
    doc = xacro.process_file(xacro_file, mappings={"robot_version": robot_version})
    return ET.fromstring(doc.toxml())


@pytest.mark.parametrize("robot_version", ["old", "new"])
def test_camera_optical_frames(robot_version):
    root = _load_robot(robot_version)
    links = {link.get("name") for link in root.findall("link")}
    joints = {joint.get("name"): joint for joint in root.findall("joint")}

    expected_axes = {
        "front": {
            "camera_joint": "base_to_front_camera",
            "optical_joint": "front_camera_optical_joint",
            "camera_link": "front_camera_link",
            "optical_link": "front_camera_optical_frame",
            "columns": (
                (0.0, -1.0, 0.0),
                (0.0, 0.0, -1.0),
                (1.0, 0.0, 0.0),
            ),
        },
        "rear": {
            "camera_joint": "base_to_rear_camera",
            "optical_joint": "rear_camera_optical_joint",
            "camera_link": "rear_camera_link",
            "optical_link": "rear_camera_optical_frame",
            "columns": (
                (0.0, 1.0, 0.0),
                (0.0, 0.0, -1.0),
                (-1.0, 0.0, 0.0),
            ),
        },
    }

    for camera in expected_axes.values():
        assert camera["optical_link"] in links

        joint = joints.get(camera["optical_joint"])
        assert joint is not None
        parent = joint.find("parent")
        child = joint.find("child")
        assert parent is not None
        assert child is not None
        assert parent.get("link") == camera["camera_link"]
        assert child.get("link") == camera["optical_link"]

        origin = joint.find("origin")
        assert origin is not None
        assert [float(value) for value in origin.get("xyz", "0 0 0").split()] == [
            0.0,
            0.0,
            0.0,
        ]
        roll, pitch, yaw = _origin_rpy(joint)
        assert roll == pytest.approx(-math.pi / 2.0)
        assert pitch == pytest.approx(0.0)
        assert yaw == pytest.approx(-math.pi / 2.0)

        base_rotation = _rotation_matrix(*_origin_rpy(joints[camera["camera_joint"]]))
        optical_rotation = _rotation_matrix(roll, pitch, yaw)
        combined = _matmul(base_rotation, optical_rotation)
        for row in range(3):
            for col in range(3):
                assert combined[row][col] == pytest.approx(
                    camera["columns"][col][row]
                )
