"""Pick up a physical block with the JDCobot200 in Isaac Sim 5.1."""

import argparse
from pathlib import Path
import sys
import traceback


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--headless", action="store_true", help="Verify one pick and exit.")
    args = parser.parse_args()

    from isaacsim import SimulationApp

    app = SimulationApp({
        "headless": args.headless,
        "disable_viewport_updates": args.headless,
    })
    try:
        root = Path(__file__).resolve().parents[1]
        sys.path[:0] = [str(root / "110_jdcobot200_fk"), str(root / "111_jdcobot200_ik")]
        from jdcobot200_ik_controls import IKControls
        from jdcobot200_pick import BlockPick, create_pick_scene
        from isaacsim.core.utils.viewports import set_camera_view

        world, robot, block, right_gripper_target = create_pick_scene()
        pick = BlockPick(app, world, IKControls(robot), right_gripper_target, render=not args.headless)
        if not args.headless:
            set_camera_view(eye=[0.60, -0.52, 0.39], target=[0.17, 0.0, 0.16])

        # 블록 위로 이동 → 내려가기 → 그리퍼 닫기 → 들어 올리기.
        pick.open_gripper()
        pick.approach(block)
        pick.descend()
        pick.close_gripper()
        pick.lift()
        pick.verify(block)

        while not args.headless and app.is_running():
            world.step(render=True)
    except KeyboardInterrupt:
        pass
    except Exception:
        import omni.kit.app

        traceback.print_exc()
        omni.kit.app.get_app().post_quit(1)
    finally:
        app.close()


if __name__ == "__main__":
    main()
