"""Local YAM utilities. Default is a disabled-drive check."""

import argparse
import subprocess
import sys
import time
from pathlib import Path

from .camera import TOOLS, panel, replay, still


def sim():
    from i2rt.robots.get_robot import get_yam_robot

    robot = get_yam_robot(sim=True)
    try:
        q = robot.get_joint_pos().copy()
        print("MuJoCo joint state:", q)
        for width in (1.0, 0.0):
            q[-1] = width
            robot.command_joint_pos(q)
            time.sleep(0.2)
            observed = robot.get_joint_pos()[-1]
            print(f"Simulated gripper target {width:.1f}, observed {observed:.3f}")
            if abs(observed - width) > 0.05:
                raise RuntimeError("Simulated gripper did not follow its target")
    finally:
        robot.close()


def main():
    cli = argparse.ArgumentParser(description=__doc__)
    cli.add_argument("--serial", help="Require a specific CANable serial number")
    sub = cli.add_subparsers(dest="action")
    sub.add_parser("panel", help="STOP panel, shared wrist camera and auto exposure")
    sub.add_parser("check", help="read live status and run I2RT checks, no repairs")
    sub.add_parser("sim", help="exercise the simulated YAM in MuJoCo, no USB")
    cam = sub.add_parser("photo", help="take a wrist camera photo")
    cam.add_argument("path", nargs="?", type=Path, default=Path("captures/wrist.jpg"))
    exp = sub.add_parser("exposure", help="ELP query, 100 us units, firmware auto or wrist track")
    exp.add_argument("value", nargs="?")
    bench_cli = sub.add_parser("bench", help="sequential read-only status benchmark")
    bench_cli.add_argument("--camera", action="store_true")
    bench_cli.add_argument("--seconds", type=int, choices=range(1, 61), metavar="1..60", default=10)
    sub.add_parser("gripper-test", help="MOTION: supervised empty open and close, gripper only")
    movie = sub.add_parser("replay", help="make a local video from a saved test")
    movie.add_argument("folder", type=Path)
    args = cli.parse_args()
    if args.action == "panel":
        panel()
    elif args.action == "sim":
        sim()
    elif args.action == "exposure":
        from .exposure import track, writer

        if args.value is None:
            subprocess.run([TOOLS / "elp"], check=True)
        else:
            with writer():
                if args.value == "track":
                    try:
                        track()
                    except KeyboardInterrupt:
                        pass
                else:
                    subprocess.run([TOOLS / "elp", args.value], check=True)
    elif args.action == "replay":
        replay(args.folder)
    elif args.action == "photo":
        still(args.path)
    else:
        from .transport import prefer_interactive

        prefer_interactive()
        if args.action == "gripper-test":
            from .gripper import test_travel

            print("MOTION: one empty open-close cycle on motor 7. The arm will remain limp.")
            if (
                not sys.stdin.isatty()
                or input(
                    "Secure base and support arm. Jaws and cables clear, at the power switch? Type READY: "
                )
                != "READY"
            ):
                raise SystemExit("No motion requested.")
            test_travel(args.serial)
        elif args.action == "bench":
            from .bench import bench

            bench(args.seconds, args.camera, args.serial)
        else:
            from .diagnostics import verify

            verify(args.serial)


if __name__ == "__main__":
    main()
