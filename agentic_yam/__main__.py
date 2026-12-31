"""Local YAM utilities. Default is a disabled-drive check."""

import argparse
import subprocess
import sys
import time
from pathlib import Path

from .camera import TOOLS, still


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
    sub.add_parser("check", help="read live status and run I2RT checks, no repairs")
    sub.add_parser("sim", help="exercise the simulated YAM in MuJoCo, no USB")
    cam = sub.add_parser("photo", help="take a wrist camera photo")
    cam.add_argument("path", nargs="?", type=Path, default=Path("captures/wrist.jpg"))
    exp = sub.add_parser("exposure", help="ELP query, 100 us units, firmware auto or wrist track")
    exp.add_argument("value", nargs="?")
    sub.add_parser("gripper-test", help="MOTION: supervised empty open and close, gripper only")
    agent = sub.add_parser("agent", help="MOTION: rest, start pose, then a model until home")
    agent.add_argument("--task", help="Start the model with this goal after the first view")
    agent.add_argument("--model", help="claude-* runs in Claude Code, others in Codex")
    agent.add_argument("--phone", help="iPhone model ID, such as iPhone16,1, as a second view")
    agent.add_argument(
        "--minutes", type=float, default=15, help="go home after this, 15 by default"
    )
    teleop = sub.add_parser("teleop", help="MOTION: I2RT leader and follower teleoperation")
    teleop.add_argument("leader", help="CANable serial number of the leader")
    teleop.add_argument("--leader-only", action="store_true", help="only float the leader")
    for cmd in (agent, teleop):
        cmd.add_argument(
            "--confirmed",
            action="store_true",
            help="The person at the power switch has just confirmed a clear cell. Moves at once",
        )
    args = cli.parse_args()
    if args.action == "sim":
        sim()
    elif args.action == "agent":
        from .supervised import MODEL, run

        run(args.task, args.serial, args.model or MODEL, args.confirmed, args.phone, args.minutes)
    elif args.action == "teleop":
        from .teleop import run

        run(args.leader, None if args.leader_only else args.serial, args.confirmed)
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
        else:
            from .diagnostics import verify

            verify(args.serial)


if __name__ == "__main__":
    main()
