"""Isaac Sim joint drives and TCP target sliders for lesson 111."""

import math

import numpy as np

from jdcobot200_ik import PositionIK


class IKControls:
    def __init__(self, robot):
        from pxr import UsdPhysics

        self.robot = robot
        self._solver = PositionIK(robot.kinematics)
        *arm_controls, self.gripper_control = robot.joint_controls()
        self._arm_targets = [target for _, _, _, _, target in arm_controls]
        self._last_angles = robot.read_arm_angles().copy()

        # 111의 팔 위치 제어에만 강성과 감쇠를 적용해 목표 추종 오차를 줄인다.
        for target in self._arm_targets:
            drive = UsdPhysics.DriveAPI.Get(target.GetPrim(), "angular")
            drive.GetStiffnessAttr().Set(5000.0)
            drive.GetDampingAttr().Set(100.0)

    def move_to(self, target, *, tool_direction=None, seed=None):
        """Apply a reachable target through the arm's position drives."""
        if seed is None:
            seed = self._last_angles
        angles = self._solver.solve(target, seed, tool_direction)
        if angles is None:
            return False

        for drive, angle in zip(self._arm_targets, angles):
            drive.Set(math.degrees(angle))
        self._last_angles = angles
        return True


def create_control_window(controls):
    import omni.ui as ui

    window = ui.Window("JDCobot200 Inverse Kinematics", width=460, height=280)
    current = controls.robot.read_tcp_position()
    _, lower, upper, initial, gripper_target = controls.gripper_control
    models = []
    with window.frame:
        with ui.VStack(spacing=6):
            ui.Label("TCP target relative to base_assembly (m)")
            for axis, value, minimum in zip("XYZ", current, (-0.54, -0.54, 0.0)):
                with ui.HStack(height=24):
                    ui.Label(axis, width=120)
                    model = ui.SimpleFloatModel(float(value), min=minimum, max=0.54)
                    ui.FloatSlider(model, min=minimum, max=0.54, step=0.001)
                    models.append(model)
            with ui.HStack(height=24):
                ui.Label("Gripper (deg)", width=120)
                gripper = ui.SimpleFloatModel(initial, min=lower, max=upper)
                ui.FloatSlider(gripper, min=lower, max=upper, step=0.1)
                gripper.add_value_changed_fn(lambda value: gripper_target.Set(value.as_float))

            ui.Separator(height=4)
            actual_label = ui.Label(f"Actual TCP (m)  {controls.robot.read_tcp_xyz()}", height=24)
            error_label = ui.Label("Target error  0.0 mm", height=24)
            status_label = ui.Label("Ready", height=24)
    return window, IKPanel(controls, models, actual_label, error_label, status_label)


class IKPanel:
    def __init__(self, controls, models, actual_label, error_label, status_label):
        self._controls = controls
        self._models = models
        self._actual_label = actual_label
        self._error_label = error_label
        self._status_label = status_label
        self._target = self._read_target()

    def _read_target(self):
        return tuple(model.as_float for model in self._models)

    def apply_target(self):
        target = self._read_target()
        if target != self._target:
            self._target = target
            if self._controls.move_to(target):
                self._status_label.text = "IK solution applied"
            else:
                self._status_label.text = "No IK solution. Holding the last valid command."

    def show_actual_position(self):
        robot = self._controls.robot
        actual = robot.read_tcp_position()
        x, y, z = actual
        error_mm = 1000 * np.linalg.norm(actual - self._target)
        self._actual_label.text = f"Actual TCP (m)  X {x:+.4f}    Y {y:+.4f}    Z {z:+.4f}"
        self._error_label.text = f"Target error  {error_mm:.1f} mm"


def check_ik(world, controls):
    """Move the simulated arm to two reachable points and check failure handling."""
    for target in ((0.15, 0.05, 0.40), (0.20, -0.08, 0.35)):
        if not controls.move_to(target):
            raise RuntimeError(f"No IK solution for test target {target}.")
        for _ in range(180):
            world.step(render=False)
        error_mm = 1000 * np.linalg.norm(controls.robot.read_tcp_position() - target)
        print(f"Target {target}: TCP error {error_mm:.2f} mm", flush=True)
        if error_mm > 10:
            raise RuntimeError("Simulated TCP missed the target by more than 10 mm.")

    if controls.move_to((1.0, 0.0, 0.2)):
        raise RuntimeError("IK accepted a point outside the robot's workspace.")
    print("Out-of-reach target rejected", flush=True)
