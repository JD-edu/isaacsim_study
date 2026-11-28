"""Shared scene and Lula setup for lessons 104–106."""

from pathlib import Path

import numpy as np
import omni.kit.commands
import omni.usd
from isaacsim.asset.importer.urdf import _urdf
from isaacsim.core.api import World
from isaacsim.core.prims import SingleArticulation
from isaacsim.core.utils.viewports import set_camera_view
from isaacsim.robot_motion.motion_generation import ArticulationKinematicsSolver, LulaKinematicsSolver
from pxr import Usd, UsdGeom, UsdLux

TCP = "gripper_frame_link"
URDF = Path(__file__).resolve().parents[1] / "assets/so101/so101_new_calib.urdf"


def create_scene():
    world = World(stage_units_in_meters=1.0, physics_dt=1 / 60, rendering_dt=1 / 60)
    world.scene.add_default_ground_plane()
    config = _urdf.ImportConfig()
    config.fix_base = True
    config.self_collision = False
    config.merge_fixed_joints = False
    config.default_drive_type = _urdf.UrdfJointTargetType.JOINT_DRIVE_POSITION
    success, path = omni.kit.commands.execute(
        "URDFParseAndImportFile",
        urdf_path=str(URDF),
        import_config=config,
        get_articulation_root=True,
    )
    if not success or not path:
        raise RuntimeError(f"URDF import failed: {URDF}")
    stage = omni.usd.get_context().get_stage()
    UsdLux.DomeLight.Define(stage, "/DomeLight").CreateIntensityAttr(700)
    set_camera_view(eye=[0.65, -0.6, 0.45], target=[0.19, 0, 0.14])
    robot = world.scene.add(SingleArticulation(prim_path=path, name="so101"))
    tcp = next((prim for prim in stage.Traverse() if prim.GetName() == TCP), None)
    if tcp is None:
        raise RuntimeError(f"Imported SO-101 is missing the {TCP} prim")
    return world, robot, tcp


def create_solver(robot):
    lula = LulaKinematicsSolver(str(Path(__file__).with_name("so101_descriptor.yaml")), str(URDF))
    return ArticulationKinematicsSolver(robot, lula, TCP)


def tcp_position(tcp):
    transform = UsdGeom.Xformable(tcp).ComputeLocalToWorldTransform(Usd.TimeCode.Default())
    return np.asarray(transform.ExtractTranslation())


def move_to_action(app, world, robot, action, *, duration, settle=0.25):
    """Interpolate from measured angles and hold the final target briefly."""
    indices = action.joint_indices
    start = robot.get_joint_positions(joint_indices=indices)
    dt = world.get_physics_dt()
    steps = max(1, round(duration / dt))
    for frame in range(1, steps + round(settle / dt) + 1):
        while app.is_running() and not world.is_playing():
            world.step(render=True)
        if not app.is_running():
            raise KeyboardInterrupt
        fraction = min(frame / steps, 1.0)
        robot.apply_action(type(action)(
            joint_positions=start + fraction * (action.joint_positions - start),
            joint_indices=indices,
        ))
        world.step(render=True)
