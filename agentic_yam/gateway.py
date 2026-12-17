"""Validated Cartesian actions in the supervised YAM bench frame. No USB in this module."""

import math
from pathlib import Path

import numpy as np

from .cell import Cell
from .path import REST, VIEW1, Step, pose_goal, verify_path

ROOT = Path(__file__).resolve().parents[1] / ".local" / "live"
START = np.array([-0.345, 0.074, 0.247])
DROP = np.array([-0.285, 0.026, 0.242])


def prepare():
    steps = [Step("A", VIEW1, 3.7), pose_goal("pre", START, 5.6)]
    verify_path(
        steps + [Step("back", VIEW1, 5.6), Step("park", REST, 3.7)],
        scan=False,
        pick=True,
        quiet=True,
    )
    return steps


def validate_goal(start, target, loaded, anchor, trial_done, clear):
    x, y, z = target
    if not np.isfinite(target).all() or not (
        -0.470 <= x <= -0.275 and 0.012 <= y <= 0.115 and 0.202 <= z <= 0.476
    ):
        raise ValueError("Outside approved bench bounds")
    if x < -0.412 and z < 0.207:
        raise ValueError("Too low near rim")
    if np.linalg.norm(target - start) > 0.102:
        raise ValueError("Limit each move to 100 mm")
    if loaded:
        if not trial_done and (z > start[2] + 0.0125 or z < start[2]):
            raise ValueError("First lift at most 12 mm, vertically")
        if not clear and np.linalg.norm(target[:2] - anchor[:2]) > 0.005:
            raise ValueError("Keep lifting vertically until clear of glass")
        if clear and z < 0.445 and x < -0.32:
            raise ValueError("Move over clear table before descending")
    if x < -0.41 and start[0] > -0.38:
        raise ValueError("Stop for a fresh approach view before reaching over rim")


def route(nominal, waypoints, rest=False, slow=False):
    """Run IK and dense checks in a separate process while the arm continues to hold."""
    c = Cell()
    current = nominal.copy()
    legs = []
    for dest in waypoints:
        p, _ = c.pose(current)
        dest = np.asarray(dest, dtype=float)
        length = np.linalg.norm(dest - p)
        n = max(1, math.ceil(length / 0.067))
        for goal in np.linspace(p, dest, n + 1)[1:]:
            s = pose_goal("go", goal, 1.5, wait=0.10, seed=current)
            s.seconds = max(
                0.98,
                1.875 * np.max(abs(s.q - current)) / 0.235,
                1.875 * (length / n) / (0.032 if slow else 0.064),
            )
            current = s.q
            legs.append(s)
    if legs:
        legs[-1].wait = 1.35
    if rest:
        legs.extend(
            [
                Step("back", VIEW1, max(5.7, 8 * max(abs(current - VIEW1))), 0.3),
                Step("park", REST, 3.7),
            ]
        )
    if not legs:
        raise ValueError("No route")
    verify_path(legs, scan=False, pick=True, start_q=nominal, require_rest=rest, quiet=True)
    return legs


def retreat(p):
    # Back away from the glass before going down. Empty hand only.
    pts = []
    x, y, z = p
    if x < -0.382:
        if z < 0.244:
            pts.append([x, y, 0.25])
        pts.append([-0.35, y, max(0.25, z)])
    if z > 0.34:
        pts.append([-0.34, 0.074, 0.335])
    pts.append(START.tolist())
    return pts


def decode(cmd, p, loaded, anchor, trial_done, clear):
    op, *args = cmd
    if op in ("move", "delta") and len(args) == 3:
        xyz = np.array([float(v) for v in args]) * 0.001
        if op == "delta":
            xyz += p
        validate_goal(p, xyz, loaded, anchor, trial_done, clear)
        return xyz
    if op not in ("open", "close", "view", "park") or args:
        raise ValueError("Unknown operation")
    return None
