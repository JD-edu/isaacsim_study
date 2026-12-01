"""Compute the JDCobot200 TCP position from its URDF joint chain."""

import math
import xml.etree.ElementTree as ET

import numpy as np


def axis_rotation(axis, angle):
    """Return the rotation matrix for a unit axis and a radian angle."""
    x, y, z = axis
    cross = np.array([[0, -z, y], [z, 0, -x], [-y, x, 0]])
    return np.eye(3) + math.sin(angle) * cross + (1 - math.cos(angle)) * (cross @ cross)


class TCPKinematics:
    """Cache the base-to-TCP chain and apply URDF origin and joint rotations."""

    def __init__(self, urdf_path):
        robot = ET.parse(urdf_path).getroot()
        by_child = {joint.find("child").attrib["link"]: joint for joint in robot.findall("joint")}
        chain = []
        link = "tcp"
        while link != "base_assembly":
            joint = by_child[link]
            chain.append(joint)
            link = joint.find("parent").attrib["link"]

        self.joint_names = []
        self.joint_limits = []
        self._chain = []
        x_axis, y_axis, z_axis = np.eye(3)
        for joint in reversed(chain):
            origin = joint.find("origin")
            xyz = np.fromstring(origin.get("xyz", "0 0 0"), sep=" ")
            roll, pitch, yaw = map(float, origin.get("rpy", "0 0 0").split())
            rotation = (axis_rotation(z_axis, yaw) @ axis_rotation(y_axis, pitch)
                        @ axis_rotation(x_axis, roll))
            axis = None
            if joint.attrib["type"] == "revolute":
                axis = np.fromstring(joint.find("axis").attrib["xyz"], sep=" ")
                axis = axis / np.linalg.norm(axis)
                limit = joint.find("limit")
                self.joint_names.append(joint.attrib["name"])
                self.joint_limits.append((float(limit.attrib["lower"]), float(limit.attrib["upper"])))
            self._chain.append((xyz, rotation, axis))

    def position(self, joint_angles):
        """Return TCP XYZ in meters in base_assembly, using radians in joint_names order."""
        position, _ = self.pose(joint_angles)
        return position

    def pose(self, joint_angles):
        """Return TCP position and rotation relative to base_assembly."""
        if len(joint_angles) != len(self.joint_names):
            raise ValueError(f"Expected {len(self.joint_names)} joint angles.")
        angles = iter(joint_angles)
        position = np.zeros(3)
        rotation = np.eye(3)
        for xyz, origin_rotation, axis in self._chain:
            position += rotation @ xyz
            rotation = rotation @ origin_rotation
            if axis is not None:
                rotation = rotation @ axis_rotation(axis, next(angles))
        return position, rotation
