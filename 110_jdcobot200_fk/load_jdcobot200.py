"""Control JDCobot200 and display TCP forward kinematics in Isaac Sim 5.1."""

import argparse
import math
from pathlib import Path
import xml.etree.ElementTree as ET

from jdcobot200_kinematics import TCPKinematics


GRIPPER_OPEN_DEG = 90.0
TCP_MARKER_RADIUS_M = 0.004


def add_tcp_marker(stage, robot_prim, urdf_path):
    """Draw a blue dot at the TCP in the gripper's local frame."""
    from pxr import Gf, UsdGeom

    tcp_joint = ET.parse(urdf_path).find("./joint[@name='tcp_joint']")
    parent_name = tcp_joint.find("parent").attrib["link"]
    xyz = tuple(map(float, tcp_joint.find("origin").attrib["xyz"].split()))
    gripper = robot_prim.GetChild(parent_name)
    if not gripper:
        raise RuntimeError(f"Could not find the TCP parent link {parent_name}.")

    # 고정 조인트가 임포트 중 병합되어도 URDF의 TCP 위치를 그대로 표시한다.
    marker = UsdGeom.Sphere.Define(stage, gripper.GetPath().AppendChild("tcp_marker"))
    marker.CreateRadiusAttr(TCP_MARKER_RADIUS_M)
    marker.CreateDisplayColorAttr([Gf.Vec3f(0.0, 0.15, 1.0)])
    marker.AddTranslateOp().Set(Gf.Vec3d(*xyz))


def create_jdcobot200_world(*, get_articulation_root=False):
    """Create the world and import the robot after SimulationApp starts."""
    import omni.kit.app
    import omni.kit.commands
    import omni.usd
    from isaacsim.core.api import World
    from pxr import Gf, PhysxSchema, Usd, UsdLux, UsdPhysics

    urdf_path = Path(__file__).resolve().with_name("jdcobot200.urdf")
    if not urdf_path.is_file():
        raise FileNotFoundError(urdf_path)

    #extension_manager = omni.kit.app.get_app().get_extension_manager()
    #extension_manager.set_extension_enabled_immediate("isaacsim.asset.importer.urdf", True)
    from isaacsim.asset.importer.urdf import _urdf

    world = World(stage_units_in_meters=1.0)
    ground = world.scene.add_default_ground_plane()
    stage = omni.usd.get_context().get_stage()
    UsdLux.DomeLight.Define(stage, "/EnvironmentLight").CreateIntensityAttr(100.0)
    key_light = UsdLux.DistantLight.Define(stage, "/KeyLight")
    key_light.CreateIntensityAttr(200.0)
    key_light.CreateAngleAttr(12.0)
    key_light.AddRotateXYZOp().Set(Gf.Vec3f(30.0, -25.0, 0.0))

    config = _urdf.ImportConfig()
    config.fix_base = True
    config.self_collision = False
    config.collision_from_visuals = False
    config.distance_scale = 1.0
    config.default_drive_type = _urdf.UrdfJointTargetType.JOINT_DRIVE_POSITION
    # URDF의 mimic 관계를 PhysX 제약으로 가져온다. 그리퍼 제어 입력은 왼쪽에만 준다.
    config.parse_mimic = True

    success, prim_path = omni.kit.commands.execute(
        "URDFParseAndImportFile",
        urdf_path=str(urdf_path),
        import_config=config,
        dest_path="",
        get_articulation_root=get_articulation_root,
    )
    if not success or not prim_path or not stage.GetPrimAtPath(prim_path):
        raise RuntimeError(f"Could not import {urdf_path}. Check the Isaac Sim log.")

    ''' 
    바닥 z와 shoulder_assembly의 서보모터 stl인 ac1의 충돌로 로봇이 시뮬레이터에 들어가면 마구 춤을 추는 현상이 있음 
    이것을 막기 위해서 ac1과 z 바닥의 충돌을 false 한다. 
    '''
    robot_prim = stage.GetPrimAtPath(prim_path)
    if robot_prim.IsA(UsdPhysics.FixedJoint):
        robot_prim = robot_prim.GetParent()

    add_tcp_marker(stage, robot_prim, urdf_path)

    # 원본 URDF의 mimic 설정을 가져온 뒤 Isaac Sim에서 회전 방향을 보정한다.
    # PhysX의 식은 오른쪽 각도 + gearing * 왼쪽 각도 = 0이다(오프셋이 0일 때).
    right_joint = robot_prim.GetChild("joints").GetChild("gripper_right")
    if not right_joint or not right_joint.HasAPI(PhysxSchema.PhysxMimicJointAPI, "rotZ"):
        raise RuntimeError("Could not find the gripper_right PhysX mimic constraint.")
    mimic = PhysxSchema.PhysxMimicJointAPI(right_joint, "rotZ")
    mimic.GetGearingAttr().Set(1.0)
    # importer가 변환한 추종 관절 한계를 반대 회전에 맞게 도 단위로 다시 지정한다.
    right_revolute = UsdPhysics.RevoluteJoint(right_joint)
    right_revolute.GetLowerLimitAttr().Set(-GRIPPER_OPEN_DEG)
    right_revolute.GetUpperLimitAttr().Set(0.0)

    shoulder = robot_prim.GetChild("shoulder_assmebly")
    shoulder_ac1 = stage.GetPrimAtPath(shoulder.GetPath().AppendPath("collisions/ac1"))
    shoulder_colliders = [
        prim.GetPath() for prim in Usd.PrimRange(shoulder_ac1, Usd.TraverseInstanceProxies())
        if prim.HasAPI(UsdPhysics.CollisionAPI)
    ]
    ground_prim = stage.GetPrimAtPath(ground.prim_path)
    ground_colliders = [
        prim for prim in Usd.PrimRange(ground_prim)
        if prim.HasAPI(UsdPhysics.CollisionAPI)
    ]
    if not shoulder_colliders or not ground_colliders:
        raise RuntimeError("Could not find the shoulder AC1 or ground colliders.")

    # AC1 extends below the mounting surface. Keep the base at the floor.
    # Author the filter on the ground because the imported AC1 is instanced.
    for ground_collider in ground_colliders:
        pairs = UsdPhysics.FilteredPairsAPI.Apply(ground_collider).CreateFilteredPairsRel()
        for collider_path in shoulder_colliders:
            pairs.AddTarget(collider_path)

    return world, prim_path


def create_control_window(joints, read_joints):
    import omni.ui as ui

    window = ui.Window("JDCobot200 Forward Kinematics", width=420, height=255)
    with window.frame:
        with ui.VStack(spacing=6):
            ui.Label("Joint targets (deg)")
            for name, lower, upper, initial, target in joints:
                with ui.HStack(height=24):
                    ui.Label(name, width=120)
                    model = ui.SimpleFloatModel(initial, min=lower, max=upper)
                    ui.FloatSlider(model, min=lower, max=upper, step=0.1)
                    model.add_value_changed_fn(
                        lambda value, attr=target: attr.Set(value.as_float)
                    )
            ui.Separator(height=4)
            ui.Label("TCP XYZ relative to base_assembly (m)")
            xyz_label = ui.Label(read_joints(), height=24)
    return window, xyz_label


def main():
    from isaacsim import SimulationApp

    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--headless", action="store_true", help="Import, step once, and exit without a viewport.")
    args = parser.parse_args()

    app = SimulationApp({"headless": args.headless})
    try:
        import numpy as np
        import omni.usd
        from isaacsim.core.prims import Articulation
        from pxr import UsdPhysics

        world, prim_path = create_jdcobot200_world()
        robot = world.scene.add(Articulation(prim_path))
        world.reset()

        kinematics = TCPKinematics(Path(__file__).resolve().with_name("jdcobot200.urdf"))
        arm_indices = [robot.dof_names.index(name) for name in kinematics.joint_names]

        def read_tcp_xyz():
            angles = robot.get_joint_positions(joint_indices=arm_indices)[0]
            x, y, z = kinematics.position(angles)
            return f"X {x:+.4f}    Y {y:+.4f}    Z {z:+.4f}"

        stage = omni.usd.get_context().get_stage()
        left_joint = stage.GetPrimAtPath(f"{prim_path}/joints/gripper_left")
        left_drive = UsdPhysics.DriveAPI.Get(left_joint, "angular")
        if not left_drive:
            raise RuntimeError("Could not find the gripper_left angular drive.")
        target_position = left_drive.GetTargetPositionAttr()

        # 첫 물리 스텝 전에 양쪽 실제 관절각을 열린 자세로 맞춘다.
        # Articulation의 관절각은 라디안이고, USD drive 목표각은 도 단위다.
        gripper_indices = [robot.dof_names.index(name) for name in ("gripper_left", "gripper_right")]
        open_rad = math.radians(GRIPPER_OPEN_DEG)
        robot.set_joint_positions(np.array([[open_rad, -open_rad]]), joint_indices=gripper_indices)
        target_position.Set(GRIPPER_OPEN_DEG)
        print(f"Loaded jdcobot200.urdf at {prim_path}", flush=True)

        if args.headless:
            world.step(render=False)
            print(f"TCP (base_assembly, m)  {read_tcp_xyz()}", flush=True)
            return

        from isaacsim.core.utils.viewports import set_camera_view

        joints = []
        for name, (lower, upper) in zip(kinematics.joint_names, kinematics.joint_limits):
            joint = stage.GetPrimAtPath(f"{prim_path}/joints/{name}")
            drive = UsdPhysics.DriveAPI.Get(joint, "angular")
            if not drive:
                raise RuntimeError(f"Could not find the {name} angular drive.")
            target = drive.GetTargetPositionAttr()
            joints.append((name, math.degrees(lower), math.degrees(upper), target.Get(), target))
        joints.append(("gripper_left", 0.0, GRIPPER_OPEN_DEG, GRIPPER_OPEN_DEG, target_position))

        set_camera_view(eye=[0.65, -0.65, 0.45], target=[0.12, 0.0, 0.16])
        window, xyz_label = create_control_window(joints, read_tcp_xyz)
        try:
            while app.is_running():
                world.step(render=True)
                if world.is_playing():
                    xyz_label.text = read_tcp_xyz()
        finally:
            window.destroy()
    finally:
        app.close()


if __name__ == "__main__":
    main()
