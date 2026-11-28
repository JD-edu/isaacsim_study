"""Grip a cube with the SO-101 and verify a physical lift."""

import argparse
from pathlib import Path
import sys
import traceback

from isaacsim import SimulationApp


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--headless", action="store_true", help="Run one attempt and exit.")
    args = parser.parse_args()
    app = SimulationApp({"headless": args.headless, "disable_viewport_updates": args.headless})
    try:
        import numpy as np
        from isaacsim.core.api.materials import PhysicsMaterial
        from isaacsim.core.api.objects import DynamicCuboid, FixedCuboid
        from isaacsim.core.utils.rotations import quat_to_rot_matrix
        from isaacsim.core.utils.types import ArticulationAction

        sys.path.insert(0, str(Path(__file__).resolve().parents[1] / "104_forward_kinematics"))
        from so101_kinematics import create_scene, create_solver, move_to_action, tcp_position

        world, robot, tcp = create_scene()
        world.scene.add(FixedCuboid(
            "/World/Table", position=np.array([0.25, 0, 0.035]),
            scale=np.array([0.20, 0.26, 0.02]), color=np.array([0.48, 0.51, 0.55]),
        ))
        cube = world.scene.add(DynamicCuboid(
            "/World/Block", position=np.array([0.22, 0, 0.060]),
            size=0.028, mass=0.025, color=np.array([0.85, 0.25, 0.04]),
            physics_material=PhysicsMaterial(
                "/World/BlockMaterial", static_friction=1.4, dynamic_friction=1.1, restitution=0.0
            ),
        ))
        world.reset()
        solver = create_solver(robot)
        # Downward-facing seed near the tabletop, in the Lula descriptor's joint order.
        solver.get_kinematics_solver().set_default_cspace_seeds(
            np.array([[0.0, -0.13, 0.12, 1.57, 0.05]])
        )
        gripper_index = np.array([robot.get_dof_index("gripper")])

        def command_gripper(degrees, duration):
            action = ArticulationAction(
                joint_positions=np.deg2rad([degrees]), joint_indices=gripper_index
            )
            move_to_action(app, world, robot, action, duration=duration)

        # The TCP is at a fingertip. Offset it to center the block between the jaws.
        orientation = np.array([0.0, 0.0, 1.0, 0.0])
        jaw_center_offset = quat_to_rot_matrix(orientation) @ np.array([-0.0119, 0, -0.009])

        def move_tcp(stage, target, duration, settle=0.25):
            print(stage, flush=True)
            action, success = solver.compute_inverse_kinematics(
                target, orientation, position_tolerance=0.001, orientation_tolerance=0.045
            )
            if not success:
                raise RuntimeError(f"{stage}: Lula IK did not converge for {target}")
            move_to_action(app, world, robot, action, duration=duration, settle=settle)
            print(f"  TCP error: {np.round(1000 * (tcp_position(tcp) - target), 1)} mm", flush=True)

        command_gripper(35, 0.6)
        block_start, _ = cube.get_world_pose()
        grip = block_start - jaw_center_offset
        above = grip + np.array([0, 0, 0.036])
        move_tcp("Approach", above, 1.8)
        move_tcp("Descend", grip, 1.0)
        print("Close gripper", flush=True)
        command_gripper(-8, 0.8)
        displacement_mm = 1000 * (cube.get_world_pose()[0] - block_start)
        print(f"  Block displacement after close: {np.round(displacement_mm, 1)} mm", flush=True)
        move_tcp("Lift", above, 1.0, settle=0.65)
        block_end, _ = cube.get_world_pose()
        lift_mm = 1000 * (block_end[2] - block_start[2])
        print(f"Block lift after hold: {lift_mm:.1f} mm", flush=True)
        if lift_mm < 30:
            raise RuntimeError("Pick failed: the block did not stay at least 30 mm above its start")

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
