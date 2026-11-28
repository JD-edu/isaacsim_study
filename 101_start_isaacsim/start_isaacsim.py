"""Start Isaac Sim from Python with the bundled ROS 2 bridge."""

import argparse
import os
from pathlib import Path
import sys


def main() -> None:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--headless", action="store_true", help="Run without a GUI.")
    parser.add_argument("--frames", type=int, help="In headless mode, exit after this many updates.")
    args = parser.parse_args()
    if args.frames is not None and args.frames < 1:
        parser.error("--frames must be at least 1")

    if not args.headless:
        if args.frames is not None:
            parser.error("--frames requires --headless")
        launcher = Path(sys.executable).with_name("isaacsim")
        try:
            os.execv(launcher, [str(launcher)])
        except OSError as error:
            parser.exit(1, f"Could not start Isaac Sim: {error}\n")

    from isaacsim import SimulationApp

    app = SimulationApp({"headless": True, "disable_viewport_updates": True})
    try:
        from isaacsim.core.utils.extensions import enable_extension

        enable_extension("isaacsim.ros2.bridge")
        frames = 0
        while app.is_running() and (args.frames is None or frames < args.frames):
            app.update()
            frames += 1
    except KeyboardInterrupt:
        pass
    finally:
        app.close()


if __name__ == "__main__":
    main()
