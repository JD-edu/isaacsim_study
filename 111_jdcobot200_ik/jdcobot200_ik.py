"""Inverse kinematics using the same URDF FK as lesson 110."""

import numpy as np
from scipy.optimize import least_squares


class PositionIK:
    """Solve for arm angles that place the TCP at a base-relative XYZ target."""

    def __init__(self, kinematics):
        self._kinematics = kinematics
        self._lower, self._upper = np.asarray(kinematics.joint_limits).T

    def solve(self, target, seed, tool_direction=None):
        """Match TCP XYZ and optionally point its local +Z along a unit vector."""
        # 관절 범위를 지키면서 목표 XYZ와 FK 결과의 차이를 줄인다.
        seed = np.clip(seed, self._lower, self._upper)

        def residual(angles):
            xyz, rotation = self._kinematics.pose(angles)
            errors = [xyz - target, 0.001 * (angles - seed)]
            if tool_direction is not None:
                errors.append(0.1 * (rotation[:, 2] - tool_direction))
            return np.concatenate(errors)

        result = least_squares(
            residual, seed, bounds=(self._lower, self._upper), max_nfev=60
        )
        xyz, rotation = self._kinematics.pose(result.x)
        if np.linalg.norm(xyz - target) > 0.001:
            return None
        if tool_direction is not None and np.linalg.norm(rotation[:, 2] - tool_direction) > 0.035:
            return None
        return result.x
