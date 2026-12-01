"""Control JDCobot200 and display TCP forward kinematics in Isaac Sim 5.1."""

import argparse

from jdcobot200_scene import create_control_window, load_robot


def main():
    from isaacsim import SimulationApp

    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--headless", action="store_true", help="Import, step once, and exit without a viewport.")
    args = parser.parse_args()

    app = SimulationApp({"headless": args.headless})
    try:
        # 로봇을 불러오고 관절을 제어할 준비를 한다.
        world, robot = load_robot()
        if args.headless:
            world.step(render=False)
            print(f"TCP (base_assembly, m)  {robot.read_tcp_xyz()}", flush=True)
            return

        from isaacsim.core.utils.viewports import set_camera_view

        set_camera_view(eye=[0.65, -0.65, 0.45], target=[0.12, 0.0, 0.16])
        # 슬라이더를 움직이면 관절의 목표 각도가 바뀐다.
        window, xyz_label = create_control_window(robot)
        try:
            while app.is_running():
                world.step(render=True)
                if world.is_playing():
                    # 물리 스텝을 거친 실제 관절각으로 TCP 좌표를 표시한다.
                    xyz_label.text = robot.read_tcp_xyz()
        finally:
            window.destroy()
    finally:
        app.close()


if __name__ == "__main__":
    main()
