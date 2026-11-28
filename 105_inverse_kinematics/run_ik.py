"""Drive the SO-101 TCP to three world-space points with Lula IK."""

import argparse
from pathlib import Path
import sys
import traceback

from isaacsim import SimulationApp


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--headless", action="store_true", help="Run the measurements and exit.")
    args = parser.parse_args()
    app = SimulationApp({"headless": args.headless, "disable_viewport_updates": args.headless})
    try:
        import numpy as np
        from isaacsim.core.api.objects import VisualSphere

        sys.path.insert(0, str(Path(__file__).resolve().parents[1] / "104_forward_kinematics"))
        from so101_kinematics import create_scene, create_solver, move_to_action, tcp_position

        world, robot, tcp = create_scene()
        target_marker = world.scene.add(
            VisualSphere("/World/IKTarget", radius=0.009, color=np.array([1.0, 0.5, 0.0]))
        )
        world.reset()
        solver = create_solver(robot)

        for point in ([0.30, 0.00, 0.19], [0.27, 0.09, 0.17], [0.27, -0.09, 0.21]):
            target = np.array(point)
            target_marker.set_world_pose(position=target)
            action, success = solver.compute_inverse_kinematics(target, position_tolerance=0.001)
            if not success:
                raise RuntimeError(f"Lula could not reach {point}")
            planned, _ = solver.get_kinematics_solver().compute_forward_kinematics(
                solver.get_end_effector_frame(), action.joint_positions, position_only=True
            )
            move_to_action(app, world, robot, action, duration=1.25, settle=0.5)
            planned_mm = 1000 * np.linalg.norm(planned - target)
            error_mm = 1000 * np.linalg.norm(tcp_position(tcp) - target)
            print(
                f"Target {point}: Lula residual {planned_mm:.2f} mm, "
                f"measured TCP error {error_mm:.2f} mm",
                flush=True,
            )
            if error_mm > 10.0:
                raise RuntimeError("Measured TCP missed the target by more than 10 mm")

        _, success = solver.compute_inverse_kinematics(np.array([1.0, 0.0, 0.2]))
        if success:
            raise RuntimeError("An out-of-reach point unexpectedly returned an IK solution")
        print("Out-of-reach point rejected", flush=True)

        while not args.headless and app.is_running():
            world.step(render=True)
    except KeyboardInterrupt:
        pass
    except Exception:
        traceback.print_exc()
        raise
    finally:
        app.close()


if __name__ == "__main__":
    main()
