"""Load the JDCobot200 URDF in Isaac Sim 5.1."""

import argparse
from pathlib import Path

from isaacsim import SimulationApp


def create_jdcobot200_world(*, get_articulation_root=False):
    """Create the world and import the robot after SimulationApp starts."""
    import omni.kit.app
    import omni.kit.commands
    import omni.usd
    from isaacsim.core.api import World
    from pxr import Gf, Usd, UsdLux, UsdPhysics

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


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--headless", action="store_true", help="Import, step once, and exit without a viewport.")
    args = parser.parse_args()

    app = SimulationApp({"headless": args.headless})
    try:

        world, prim_path = create_jdcobot200_world()
        world.reset()
        print(f"Loaded jdcobot200.urdf at {prim_path}", flush=True)

        if args.headless:
            world.step(render=False)
            return

        from isaacsim.core.utils.viewports import set_camera_view

        set_camera_view(eye=[0.65, -0.65, 0.45], target=[0.12, 0.0, 0.16])
        while app.is_running():
            world.step(render=True)
    finally:
        app.close()


if __name__ == "__main__":
    main()
