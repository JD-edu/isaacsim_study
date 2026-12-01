"""Block scene and pick motions for lesson 112."""

import numpy as np


BLOCK_SIZE = 0.028
TABLE_TOP = 0.060
LIFT_HEIGHT = 0.045
TOOL_DOWN = np.array([0.0, 0.0, -1.0])
APPROACH_SEED = np.array([-1.57, -0.75, -0.5, 1.9, 0.0])


def create_pick_scene():
    """Set up the robot, tabletop and dynamic block before resetting physics."""
    import omni.usd
    from pxr import PhysxSchema, UsdPhysics

    from jdcobot200_scene import JDCobot200, create_jdcobot200_world

    world, robot_path = create_jdcobot200_world()
    stage = omni.usd.get_context().get_stage()

    # 물체 접촉 중 양쪽 손가락에 닫는 힘을 주도록 112에서는 양쪽 드라이브를 사용한다.
    right_joint = stage.GetPrimAtPath(f"{robot_path}/joints/gripper_right")
    right_joint.RemoveAPI(PhysxSchema.PhysxMimicJointAPI, "rotZ")
    right_drive = UsdPhysics.DriveAPI.Apply(right_joint, "angular")
    right_drive.CreateStiffnessAttr(625.0)
    right_drive.CreateDampingAttr(20.0)
    right_drive.CreateMaxForceAttr(10.0)
    right_target = right_drive.CreateTargetPositionAttr(-90.0)

    block = _add_block(world)
    robot = JDCobot200(world, robot_path)
    return world, robot, block, right_target


def _add_block(world):
    from pxr import PhysxSchema
    from isaacsim.core.api.materials import PhysicsMaterial
    from isaacsim.core.api.objects import DynamicCuboid, FixedCuboid

    world.scene.add(FixedCuboid(
        "/World/Table",
        position=np.array([0.25, 0.0, TABLE_TOP - 0.01]),
        scale=np.array([0.17, 0.22, 0.02]),
        color=np.array([0.48, 0.51, 0.55]),
    ))
    material = PhysicsMaterial(
        "/World/BlockMaterial", static_friction=2.0, dynamic_friction=2.0, restitution=0.0
    )
    PhysxSchema.PhysxMaterialAPI.Apply(material.prim).CreateFrictionCombineModeAttr("max")
    return world.scene.add(DynamicCuboid(
        "/World/Block",
        position=np.array([0.22, 0.0, TABLE_TOP + BLOCK_SIZE / 2]),
        size=BLOCK_SIZE,
        mass=0.025,
        color=np.array([0.85, 0.25, 0.04]),
        physics_material=material,
    ))


class BlockPick:
    def __init__(self, app, world, controls, right_gripper_target, *, render):
        from pxr import UsdPhysics

        self._app = app
        self._world = world
        self._controls = controls
        self._render = render
        self._left_gripper_target = controls.gripper_control[-1]
        self._right_gripper_target = right_gripper_target
        gripper_drive = UsdPhysics.DriveAPI.Get(self._left_gripper_target.GetPrim(), "angular")
        gripper_drive.GetDampingAttr().Set(20.0)

    def _step(self, frames):
        for _ in range(frames):
            if not self._app.is_running():
                raise KeyboardInterrupt
            self._world.step(render=self._render)

    def _move_to(self, target, *, seed=None):
        if not self._controls.move_to(target, tool_direction=TOOL_DOWN, seed=seed):
            raise RuntimeError(f"Downward IK failed for target {target}.")

    def _move_vertically(self, start, end):
        for fraction in np.linspace(0.1, 1.0, 10):
            self._move_to(start + fraction * (end - start))
            self._step(8)
        self._step(60)

    def _command_gripper(self, degrees):
        self._left_gripper_target.Set(degrees)
        self._right_gripper_target.Set(-degrees)
        self._step(90)

    def open_gripper(self):
        print("Open gripper", flush=True)
        self._command_gripper(30.0)

    def approach(self, block):
        print("Approach", flush=True)
        self._block_start, _ = block.get_world_pose()
        # 이 실습에서는 로봇 베이스가 월드 원점에 고정되어 있다.
        self._grasp = self._block_start
        self._above = self._grasp + np.array([0, 0, LIFT_HEIGHT])
        self._move_to(self._above, seed=APPROACH_SEED)
        self._step(150)

    def descend(self):
        print("Descend", flush=True)
        self._move_vertically(self._above, self._grasp)

    def close_gripper(self):
        print("Close gripper", flush=True)
        self._command_gripper(0.0)

    def lift(self):
        print("Lift", flush=True)
        self._move_vertically(self._grasp, self._above)

    def verify(self, block):
        lift_mm = float("inf")
        for _ in range(3):
            self._step(60)
            block_end, _ = block.get_world_pose()
            lift_mm = min(lift_mm, 1000 * (block_end[2] - self._block_start[2]))
        print(f"Block lift after hold: {lift_mm:.1f} mm", flush=True)
        if lift_mm < 30:
            raise RuntimeError("Pick failed: the block did not stay at least 30 mm above its start.")
