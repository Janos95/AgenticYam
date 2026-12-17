"""Validated Cartesian actions in the supervised YAM bench frame. No USB in this module."""

import math

import numpy as np

from .cell import Cell
from .path import MIN_X, REST, VIEW1, Step, pose_goal, verify_path

START = np.array([-0.345, 0.074, 0.247])


def prepare():
    steps = [Step("A", VIEW1, 3.7), pose_goal("pre", START, 5.6)]
    verify_path(
        steps + [Step("back", VIEW1, 5.6), Step("park", REST, 3.7)],
        quiet=True,
    )
    return steps


def route(nominal, waypoints, rest=False):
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
                1.875 * (length / n) / 0.032,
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
    verify_path(legs, start_q=nominal, require_rest=rest, quiet=True)
    return legs


def decode(cmd, p):
    """Map one tool request to a target. No task state influences the action."""
    op, *args = cmd
    if op in ("open", "close", "park", "view") and not args:
        return None
    if op not in ("move", "delta") or len(args) != 3:
        raise ValueError("Unknown operation")
    target = np.array([float(a) for a in args]) / 1000
    if op == "delta":
        target += p
    x, y, z = target
    if not (MIN_X < x <= -0.275 and 0.012 <= y <= 0.115 and 0.202 <= z <= 0.476):
        raise ValueError("Workspace limit")
    if np.linalg.norm(target - p) > 0.100000001:
        raise ValueError("Step limit")
    return target
