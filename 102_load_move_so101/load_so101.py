from pathlib import Path
from isaacsim import SimulationApp

app = SimulationApp({"headless": False})

import omni.kit.commands
import omni.usd
from isaacsim.asset.importer.urdf import _urdf
from isaacsim.core.api import World
from isaacsim.core.utils.viewports import set_camera_view
from pxr import UsdGeom, UsdLux


def create_so101_world(*, get_articulation_root: bool = False) -> tuple[World, str]:
    urdf_path = Path(__file__).resolve().parent / "assets/so101/so101_new_calib.urdf"
    if not urdf_path.is_file():
        raise FileNotFoundError(urdf_path)

    # World 생성 시 Stage(Z-up, 1.0m)와 PhysicsScene이 자동으로 준비됨
    world = World(stage_units_in_meters=1.0)
    world.scene.add_default_ground_plane()
    stage = omni.usd.get_context().get_stage()

    # URDF 임포트
    config = _urdf.ImportConfig()
    config.fix_base = True
    config.distance_scale = 1.0
    config.self_collision = False
    config.default_drive_type = _urdf.UrdfJointTargetType.JOINT_DRIVE_POSITION

    success, robot_path = omni.kit.commands.execute(
        "URDFParseAndImportFile",
        urdf_path=str(urdf_path),
        import_config=config,
        get_articulation_root=get_articulation_root,
    )
    if not success or not robot_path:
        raise RuntimeError(f"URDF import failed: {urdf_path}")

    # 조명 및 카메라 설정
    UsdLux.DomeLight.Define(stage, "/DomeLight").CreateIntensityAttr(700)
    set_camera_view(eye=[0.65, -0.65, 0.45], target=[0, 0, 0.2])

    return world, robot_path


def main() -> None:
    world, robot_path = create_so101_world()
    world.reset()
    print(f"SO-101 loaded at {robot_path}")

    while app.is_running():
        world.step(render=True)

    app.close()


if __name__ == "__main__":
    main()
