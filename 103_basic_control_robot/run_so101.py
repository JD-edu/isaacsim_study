"""Run Isaac Sim with a joint slider panel for the SO-101."""

from collections.abc import Sequence
from pathlib import Path

from isaacsim import SimulationApp


class JointSliderUI:
    def __init__(
        self,
        joint_names: Sequence[str],
        lower_deg: Sequence[float],
        upper_deg: Sequence[float],
        initial_deg: Sequence[float],
    ) -> None:
        # SimulationApp이 시작된 뒤 Kit UI를 불러온다.
        import omni.ui as ui

        self._models: list[ui.SimpleFloatModel] = []
        self.window = ui.Window("SO-101 Joint Control", width=460, height=285)
        with self.window.frame:
            with ui.VStack(spacing=8, style={"margin": 12}):
                for name, lower, upper, initial in zip(
                    joint_names, lower_deg, upper_deg, initial_deg, strict=True
                ):
                    with ui.HStack(height=24, spacing=8):
                        ui.Label(f"{name} (°)", width=145)
                        model = ui.SimpleFloatModel(float(initial))
                        ui.FloatSlider(model=model, min=float(lower), max=float(upper))
                        self._models.append(model)
                ui.Button("Home (0°)", height=28, clicked_fn=self.go_home)

    def go_home(self) -> None:
        for model in self._models:
            model.set_value(0.0)

    @property
    def targets_deg(self) -> list[float]:
        return [model.get_value_as_float() for model in self._models]


def main() -> None:
    app = SimulationApp({"headless": False})
    try:
        import numpy as np
        import omni.kit.commands
        import omni.usd
        from isaacsim.asset.importer.urdf import _urdf
        from isaacsim.core.api import World
        from isaacsim.core.prims import SingleArticulation
        from isaacsim.core.utils.types import ArticulationAction
        from isaacsim.core.utils.viewports import set_camera_view
        from pxr import UsdLux

        urdf_path = Path(__file__).resolve().parents[1] / "assets/so101/so101_new_calib.urdf"
        world = World(stage_units_in_meters=1.0)
        world.scene.add_default_ground_plane()

        config = _urdf.ImportConfig()
        config.fix_base = True
        config.self_collision = False
        config.default_drive_type = _urdf.UrdfJointTargetType.JOINT_DRIVE_POSITION
        success, robot_path = omni.kit.commands.execute(
            "URDFParseAndImportFile",
            urdf_path=str(urdf_path),
            import_config=config,
            get_articulation_root=True,
        )
        if not success or not robot_path:
            raise RuntimeError(f"URDF import failed: {urdf_path}")

        stage = omni.usd.get_context().get_stage()
        UsdLux.DomeLight.Define(stage, "/DomeLight").CreateIntensityAttr(700)
        set_camera_view(eye=[0.65, -0.65, 0.45], target=[0, 0, 0.2])
        robot = world.scene.add(SingleArticulation(prim_path=robot_path, name="so101"))
        world.reset()

        joint_names = (
            "shoulder_pan",
            "shoulder_lift",
            "elbow_flex",
            "wrist_flex",
            "wrist_roll",
            "gripper",
        )
        joint_indices = np.array([robot.get_dof_index(name) for name in joint_names], dtype=np.int32)
        limits = robot.dof_properties[joint_indices]
        lower = limits["lower"]
        upper = limits["upper"]
        sliders = JointSliderUI(
            joint_names,
            np.rad2deg(lower),
            np.rad2deg(upper),
            np.rad2deg(robot.get_joint_positions(joint_indices=joint_indices)),
        )

        while app.is_running():
            if world.is_playing():
                # Stop 후 다시 Play를 누르면 물리 핸들을 재초기화한다.
                if world.current_time_step_index == 0:
                    world.reset(soft=True)
                targets = np.clip(np.deg2rad(sliders.targets_deg), lower, upper)
                robot.apply_action(
                    ArticulationAction(joint_positions=targets, joint_indices=joint_indices)
                )
            world.step(render=True)
    finally:
        app.close()


if __name__ == "__main__":
    main()
