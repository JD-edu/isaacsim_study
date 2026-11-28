from isaacsim import SimulationApp
from pathlib import Path

app = SimulationApp({"headless": False, "disable_viewport_updates": False})
URDF = Path(__file__).resolve().parents[1] / "assets/so101/so101_new_calib.urdf"

TCP = "gripper_frame_link"

try: 
    import numpy as np
    import omni.ui as ui
    from isaacsim.core.api.objects import VisualSphere
    from isaacsim.core.prims import SingleArticulation
    from isaacsim.core.utils.types import ArticulationAction
    from isaacsim.core.api import World
    from isaacsim.asset.importer.urdf import _urdf

    import omni.kit.commands
    import omni.usd
    from isaacsim.core.utils.viewports import set_camera_view
    from pxr import Usd, UsdGeom, UsdLux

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
    world.reset()

    tcp = next((prim for prim in stage.Traverse() if prim.GetName() == TCP), None)
    if tcp is None:
        raise RuntimeError(f"Imported SO-101 is missing the {TCP} prim")
    else:
        print("TCP is OK")

    tcp_marker = VisualSphere(
        prim_path=f"{tcp.GetPath()}/tcp_marker",
        name="tcp_marker",
        translation=np.array([0.0, 0.0, 0.0]),  # 부모(TCP) 원점 기준 로컬 오프셋
        radius=0.01,                            # 반지름 1cm (로봇 크기에 맞게 조절)
        color=np.array([1.0, 0.0, 0.0]),        # RGB 빨간색
    )


    # 4. SO-101 관절별 이름 및 URDF 가동 범위 (rad -> deg 변환)
    joint_specs = [
        ("shoulder_pan",  np.rad2deg(-1.91986),  np.rad2deg(1.91986)),
        ("shoulder_lift", np.rad2deg(-1.74533),  np.rad2deg(1.74533)),
        ("elbow_flex",    np.rad2deg(-1.69),     np.rad2deg(1.69)),
        ("wrist_flex",    np.rad2deg(-1.65806),  np.rad2deg(1.65806)),
        ("wrist_roll",    np.rad2deg(-2.74385),  np.rad2deg(2.84121)),
        ("gripper",       np.rad2deg(-0.174533), np.rad2deg(1.74533)),
    ]

    # 각 관절의 현재 목표 각도(degree)를 저장하는 UI 모델
    angle_models = [ui.SimpleFloatModel(0.0) for _ in joint_specs]

    def reset_pose():
        for model in angle_models:
            model.set_value(0.0)

    # 5. 각도 입력용 UI 창 생성
    fk_window = ui.Window("SO-101 FK Control", width=360, height=310)
    with fk_window.frame:
        with ui.VStack(spacing=8, padding=12):
            ui.Label("Joint Angles (Degrees)", style={"font_size": 16})
            for (name, min_deg, max_deg), model in zip(joint_specs, angle_models):
                with ui.HStack(height=24, spacing=8):
                    ui.Label(name, width=110)
                    ui.FloatSlider(model=model, min=float(min_deg), max=float(max_deg))

            ui.Spacer(height=4)
            tcp_label = ui.Label("TCP World XYZ: [0.000, 0.000, 0.000] m")
            ui.Button("Reset to Zero Pose", height=28, clicked_fn=reset_pose)

    def get_tcp_world_pos():
        xform = UsdGeom.Xformable(tcp).ComputeLocalToWorldTransform(Usd.TimeCode.Default())
        return np.asarray(xform.ExtractTranslation())

    # 6. 시뮬레이션 루프: 입력된 각도(deg -> rad)를 로봇에 적용
    while app.is_running():
        target_rad = np.deg2rad([m.get_value_as_float() for m in angle_models])
        robot.apply_action(ArticulationAction(joint_positions=target_rad))
        world.step(render=True)

        pos = get_tcp_world_pos()
        tcp_label.text = f"TCP World XYZ: [{pos[0]:.3f}, {pos[1]:.3f}, {pos[2]:.3f}] m"



except Exception:
    traceback.print_exc()
    raise
finally:
    app.close()
