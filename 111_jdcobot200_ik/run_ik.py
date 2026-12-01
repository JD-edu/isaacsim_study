"""Control the JDCobot200 TCP with XYZ sliders in Isaac Sim 5.1."""

import argparse
from pathlib import Path
import sys


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--headless", action="store_true", help="Check a few targets and exit.")
    args = parser.parse_args()

    from isaacsim import SimulationApp

    app = SimulationApp({"headless": args.headless})
    try:
        # 110에서 사용한 로봇 모델과 임포트 설정을 그대로 불러온다.
        sys.path.insert(0, str(Path(__file__).resolve().parents[1] / "110_jdcobot200_fk"))
        from jdcobot200_scene import load_robot
        from jdcobot200_ik_controls import IKControls, check_ik, create_control_window

        world, robot = load_robot()
        controls = IKControls(robot)
        if args.headless:
            check_ik(world, controls)
            return

        from isaacsim.core.utils.viewports import set_camera_view

        set_camera_view(eye=[0.65, -0.65, 0.45], target=[0.12, 0.0, 0.24])
        window, panel = create_control_window(controls)
        try:
            while app.is_running():
                if world.is_playing():
                    # 슬라이더의 목표 XYZ를 관절 목표각으로 바꾼다.
                    panel.apply_target()
                world.step(render=True)
                if world.is_playing():
                    panel.show_actual_position()
        finally:
            window.destroy()
    finally:
        app.close()


if __name__ == "__main__":
    main()
