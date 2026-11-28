"""Compare Lula FK with the USD TCP while moving the SO-101 sliders."""

import argparse
from pathlib import Path
import sys
import traceback

from isaacsim import SimulationApp


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--headless", action="store_true", help="Check a fixed posture and exit.")
    args = parser.parse_args()
    app = SimulationApp({"headless": args.headless, "disable_viewport_updates": args.headless})
    try:
        import numpy as np
        import omni.ui as ui
        from isaacsim.core.api.objects import VisualSphere
        from isaacsim.core.utils.types import ArticulationAction
        from so101_kinematics import create_scene, create_solver, tcp_position

        sys.path.insert(0, str(Path(__file__).resolve().parents[1] / "103_basic_control_robot"))
        from run_so101 import JointSliderUI

        world, robot, tcp = create_scene()
        marker = world.scene.add(VisualSphere("/World/FK", radius=0.006, color=np.array([0, 1, 0])))
        world.reset()
        solver = create_solver(robot)
        names = robot.dof_names
        limits = robot.dof_properties
        lower, upper = limits["lower"], limits["upper"]
        labels = None
        if not args.headless:
            panel = JointSliderUI(names, np.rad2deg(lower), np.rad2deg(upper),
                                  np.rad2deg(robot.get_joint_positions()))
            readout = ui.Window("SO-101 FK", width=410, height=115)
            with readout.frame:
                labels = []
                with ui.VStack(spacing=6):
                    for _ in range(3):
                        labels.append(ui.Label(""))

        frames = 0
        while app.is_running():
            if world.is_playing():
                if world.current_time_step_index == 0:
                    world.reset(soft=True)
                degrees = [12.0] * len(names) if args.headless else panel.targets_deg
                robot.apply_action(ArticulationAction(
                    joint_positions=np.clip(np.deg2rad(degrees), lower, upper)
                ))
            world.step(render=True)
            if not world.is_playing():
                continue
            fk, _ = solver.compute_end_effector_pose(position_only=True)
            measured = tcp_position(tcp)
            error_mm = 1000 * np.linalg.norm(fk - measured)
            marker.set_world_pose(position=fk)
            if labels is not None:
                labels[0].text = f"Lula FK (m)   {np.round(fk, 4)}"
                labels[1].text = f"USD TCP (m)  {np.round(measured, 4)}"
                labels[2].text = f"Position error  {error_mm:.3f} mm"
            frames += 1
            if args.headless and frames == 60:
                print(f"FK position error: {error_mm:.3f} mm", flush=True)
                if error_mm > 2.0:
                    raise RuntimeError("Lula FK and USD TCP differ by more than 2 mm")
                break
    except Exception:
        traceback.print_exc()
        raise
    finally:
        app.close()


if __name__ == "__main__":
    main()
