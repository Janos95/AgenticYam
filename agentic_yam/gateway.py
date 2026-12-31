"""Cartesian actions in the YAM base frame. No USB in this module."""

import math

import numpy as np
from scipy.interpolate import CubicSpline
from scipy.spatial.transform import Rotation

from .cell import Cell
from .path import JOINT_PACE, LEVEL, REST, TIP_PACE, VIEW, Step, pose_goal

START = np.array([0.345, 0.0, 0.247])
MAX_ROLL = 90.0
ANGLE_LIMITS = np.array([MAX_ROLL, 90.0, 180.0])
ANGLE_TOL = 0.1  # Degrees. The IK residual alone permits up to 0.086°.


def rpy_degrees(R):
    """Base heading, elevation and axial twist, returned in roll/pitch/yaw order."""
    rotation = Rotation.from_matrix(R @ LEVEL.T)
    roll, pitch, yaw = rotation.as_euler("xyz", degrees=True, suppress_warnings=True) * [1, -1, 1]
    if 90 - abs(pitch) <= ANGLE_TOL:
        # At a pole only roll + sign(pitch) * yaw is observable. Keep all of it,
        # using yaw for any twist beyond the roll limit.
        sign = np.sign(pitch)
        twist = math.remainder(roll + sign * yaw, 360)
        if abs(twist) >= 180 - ANGLE_TOL:
            twist = 180
        roll = np.clip(twist, -MAX_ROLL, MAX_ROLL)
        pitch, yaw = sign * 90, sign * (twist - roll)
    elif abs(yaw) >= 180 - ANGLE_TOL:
        yaw = 180
    return np.array([roll, pitch, yaw])


def checked_roll(degrees):
    if not -MAX_ROLL <= degrees <= MAX_ROLL:
        raise ValueError("Roll limit")
    return degrees


def orientation(roll, pitch=0.0, yaw=0.0):
    """From neutral, yaw toward +Y, pitch up, then roll about the new forward axis."""
    checked_roll(roll)
    if not (-90 <= pitch <= 90 and -180 <= yaw <= 180):
        raise ValueError("Pitch or yaw limit")
    return _rotation(roll, pitch, yaw)


def _rotation(roll, pitch, yaw):
    return Rotation.from_euler("xyz", [roll, -pitch, yaw], degrees=True).as_matrix() @ LEVEL


def _above(rest):
    """Lifted off the stops at the rest pose's own base and wrist angles, and the time to straighten."""
    lift = VIEW.copy()
    lift[[0, 4, 5]] = np.asarray(rest)[[0, 4, 5]]
    return lift, max(1.0, 8 * np.max(abs(lift - VIEW)))


def _fold(current, rest):
    lift, seconds = _above(rest)
    return [
        Step("back", VIEW, max(5.7, 8 * np.max(abs(current - VIEW))), 0.3),
        Step("turn", lift, seconds, 0.3),
        Step("rest", np.array(rest), 3.7),
    ]


def prepare(rest=REST):
    """Rest to START: lift off the stops, straighten the base and wrist, then extend."""
    lift, seconds = _above(rest)
    return [
        Step("lift", lift, 3.7),
        Step("align", VIEW, seconds),
        pose_goal("start", START, 5.6),
    ]


def _segment(cell, q, start, end, depth=0):
    """Return (fraction of this interval, IK knot) pairs, refining curved turns."""
    goal = cell.ik(q, end[:3], _rotation(*end[3:]))
    if np.max(abs(end[4:] - start[4:])) > 1e-6:
        mid = (start + end) / 2
        pm, rm = cell.pose((goal + q) / 2)
        error = Rotation.from_matrix(rm @ _rotation(*mid[3:]).T).magnitude()
        if np.linalg.norm(pm - mid[:3]) > 0.00018 or error > math.radians(0.25):
            if depth >= 5:
                raise ValueError("Unstable pose interpolation")
            first = _segment(cell, q, start, mid, depth + 1)
            return first + _segment(cell, first[-1][1], mid, end, depth + 1)
    return [(0.5**depth, goal)]


def _line(cell, current, start, end, name):
    # Roll must pass through neutral. Yaw can cross the ±180 degree seam.
    diff = end - start
    diff[5] = math.remainder(diff[5], 360)
    n = max(
        1,
        math.ceil(np.linalg.norm(diff[:3]) / 0.067),
        math.ceil(abs(diff[3]) / MAX_ROLL - 1e-7),
        math.ceil(np.max(abs(diff[4:])) / 8.0 - 1e-7),
    )
    knots = [(0.0, current)]
    for goal in np.linspace(start, start + diff, n + 1)[1:]:
        knots.extend(_segment(cell, knots[-1][1], start, goal))
        start = goal

    # One time law through all IK knots, paced by the fastest joint and tip on the way.
    widths, positions = zip(*knots)
    curve = CubicSpline(np.cumsum(widths) / n, positions)
    step = Step(name, positions[-1], 0.5, wait=0.5, curve=curve)
    samples = max(200, 16 * len(knots))
    qs = np.array([step.at(current, t) for t in np.linspace(0, 1, samples + 1)])
    tips = np.array([cell.pose(q)[0] for q in qs])
    joint = np.abs(np.diff(qs, axis=0)).max() / JOINT_PACE
    tip = np.linalg.norm(np.diff(tips, axis=0), axis=1).max() / TIP_PACE
    step.seconds = max(step.seconds, 1.01 * samples * max(joint, tip))
    return step


def route(nominal, waypoints, home=False, roll=None, rest=REST):
    """Solve the whole action in the planner process before motion."""
    if roll is not None and (len(waypoints) or home):
        raise ValueError("Roll is a separate action")
    c = Cell()
    current = nominal.copy()
    p, R = c.pose(current)
    angles = rpy_degrees(R)
    if abs(angles[0]) > MAX_ROLL + ANGLE_TOL:
        raise ValueError("Unexpected wrist orientation")
    # Tiny IK residuals can otherwise turn a nominal 90 into 90.0000000001.
    start = np.r_[p, np.clip(angles, -ANGLE_LIMITS, ANGLE_LIMITS)]
    legs = []
    for dest in waypoints:
        dest = np.asarray(dest, dtype=float)
        if dest.shape not in ((3,), (6,)) or not np.isfinite(dest).all():
            raise ValueError("Invalid pose")
        end = np.r_[dest, start[3:]] if dest.size == 3 else dest.copy()
        if home:
            # Blend back to horizontal during retraction. Preserve roll until START.
            end[4:] = 0
        orientation(*end[3:])
        stationary = np.linalg.norm(end[:3] - start[:3]) < 1e-6
        legs.append(_line(c, current, start, end, "orient" if stationary else "go"))
        current = legs[-1].q
        start = end
    if home:
        if np.linalg.norm(c.pose(current)[0] - START) > 0.0002:
            raise ValueError("Return via observation pose before folding")
        if abs(start[3]) > 0.01:
            roll = 0.0
    if roll is not None:
        end = start.copy()
        end[3] = checked_roll(roll)
        legs.append(_line(c, current, start, end, "roll"))
        current = legs[-1].q
    if home:
        legs.extend(_fold(current, rest))
    if not legs:
        raise ValueError("No route")
    return legs


def way_home(nominal, rest=REST):
    """Level the hand and back out through START. Failing that, a straight joint-space line."""
    try:
        return route(nominal, [START], home=True, rest=rest)
    except ValueError as error:
        print("No Cartesian way home, going straight:", error, flush=True)
        return _fold(nominal, rest)


def decode(cmd, p, R=None):
    """XYZ is in metres internally. Optional trailing angles are in degrees."""
    op, *args = cmd
    if op in ("open", "close", "home", "view") and not args:
        return None
    if op == "roll" and len(args) == 1:
        return checked_roll(float(args[0]))
    if op not in ("move", "delta") or len(args) not in (3, 6):
        raise ValueError("Unknown operation")
    target = np.array([float(a) for a in args])
    if not np.isfinite(target).all():
        raise ValueError("Nonfinite command")
    xyz = target[:3]
    xyz /= 1000
    if op == "delta":
        xyz += p
        if target.size == 6:
            if R is None:
                raise ValueError("Missing measured orientation")
            target[3:] += rpy_degrees(R)
            if np.all(np.abs(target[3:]) <= ANGLE_LIMITS + 1e-7):
                target[3:] = np.clip(target[3:], -ANGLE_LIMITS, ANGLE_LIMITS)
    if target.size == 6:
        orientation(*target[3:])
    return target
