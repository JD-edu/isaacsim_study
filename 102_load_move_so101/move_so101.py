"""Play a precomputed SO-101 joint trajectory in Isaac Sim."""

from load_so101 import app, create_so101_world

import numpy as np
from isaacsim.core.prims import SingleArticulation
from isaacsim.core.utils.types import ArticulationAction


def main() -> None:
    world, robot_path = create_so101_world(get_articulation_root=True)
    robot = world.scene.add(SingleArticulation(prim_path=robot_path, name="so101"))
    world.reset()

    # URDF의 관절 순서 대신 Isaac Sim에서 이름으로 인덱스를 찾는다.
    joint_indices = np.array(
        [robot.get_dof_index(name) for name in ("shoulder_pan", "wrist_roll")],
        dtype=np.int32,
    )
    start = robot.get_joint_positions(joint_indices=joint_indices)
    target = start + np.deg2rad([20.0, 25.0])

    # 물리 스텝마다 목표 각도를 하나씩 적용한다. 왕복 주기는 약 6초다.
    steps_per_leg = max(1, round(3.0 / world.get_physics_dt()))
    trajectory = np.concatenate(
        (
            np.linspace(start, target, num=steps_per_leg, endpoint=False),
            np.linspace(target, start, num=steps_per_leg, endpoint=False),
        )
    )

    frame = 0
    while app.is_running():
        if world.is_playing():
            robot.apply_action(
                ArticulationAction(
                    joint_positions=trajectory[frame],
                    joint_indices=joint_indices,
                )
            )
            frame = (frame + 1) % len(trajectory)
        world.step(render=True)


if __name__ == "__main__":
    try:
        main()
    finally:
        app.close()
