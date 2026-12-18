"""Finite paths in the one supervised bench setup. Metres, radians, seconds."""

from dataclasses import dataclass

import mujoco as mj
import numpy as np
from scipy.interpolate import CubicSpline

from .cell import GMAX, TMAX, Cell

# Forward is negative X. Keep the outer bench boundary independent of arm reach.
MIN_X = -0.600
MIN_Y = -0.150
MIN_Z = 0.007
# Shoulder feedback exceeded modeled compensation by about 3.95 Nm in prior runs.
# Reserve 4 Nm for control effort while planning. Live trip thresholds stay unchanged.
PLAN_GMAX = GMAX.copy()
PLAN_GMAX[1] = min(GMAX[1], TMAX[1] - 4.0)

REST = np.array([3.0695, 0.0, 0.0, -0.0891, -0.0006, -0.0269])
VIEW1 = np.array([3.04, 0.32, 0.39, -0.15, 0.0, 0.0])
VIEW2 = np.array([2.79, 0.45, 0.52, -0.21, 0.01, 0.0])
DOWN = np.array([[0.0, 0.0, -1.0], [1.0, 0.0, 0.0], [0.0, -1.0, 0.0]])


@dataclass
class Step:
    name: str
    q: np.ndarray
    seconds: float
    wait: float = 0.6
    curve: CubicSpline | None = None

    def at(self, start, u):
        """The planner and the servo sample the same normalized motion."""
        if self.curve is None:
            return start + (self.q - start) * blend(u)
        # Integrate a smooth velocity ramp over the first and last quarter.
        # Position, velocity and acceleration are continuous at both joins.
        t = max(0.0, min(u, 1 - u))
        s = (16 * t**3 * (1 - 2 * t) if t < 0.25 else t - 0.125) / 0.75
        return self.curve(s if u < 0.5 else 1 - s)


def speed_limits(z):
    """Joint rad/s and tip m/s for a Cartesian command."""
    return (0.12, 0.009) if z < 0.060 else (0.235, 0.032)


def survey():
    return [
        Step("hold", REST, 0.25, 0.85),
        Step("A", VIEW1, 4.0),
        Step("B", VIEW2, 3.0),
        Step("back", VIEW1, 3.0, 0.08),
        Step("park", REST, 4.0),
    ]


def blend(u):
    u = min(1.0, max(0.0, u))
    return u**3 * (10 + u * (-15 + 6 * u))


# Tool coordinates relative to grasp_site in metres. Each row is a box centre
# and half lengths. The first four enclose both fingers throughout their travel.
# The last two cover the palm and the mounted ELP including its bracket.
_BOUNDS = (
    np.array(
        [
            [0, 0, -7.4, 54, 8, 7.6],
            [0, 0, -29.5, 58, 21, 14.5],
            [0, 0, -53.5, 68, 21, 9.5],
            [0, 0, -78.5, 72, 35, 15.5],
            [0, 0, -120, 52, 34, 38],
            [0, -60, -98, 36, 36, 24],
        ]
    )
    / 1000
)


def clearance(p, R, *, planned=False):
    """Base and tabletop share Z=0. Allow for tracking error before commanding a pose."""
    if not (MIN_X < p[0] < -0.2 and MIN_Y - 0.02 < p[1] < 0.167 and 0 < p[2] < 0.505):
        raise ValueError("Workspace limit")
    up = R[2]
    heights = p[2] + _BOUNDS[:, :3] @ up - _BOUNDS[:, 3:] @ abs(up)
    low = heights.min()
    for part, height, minimum in (
        ("fingers", heights[:4].min(), 6 if planned else 3),
        ("palm/camera", heights[4:].min(), 25 if planned else 20),
    ):
        if not np.isfinite(height) or height < minimum / 1000:
            raise ValueError(f"Table clearance {part} {1000 * height:.2f} mm, minimum {minimum} mm")
    return low


def _arm_separation(c, *, fingers_only=False):
    # Skip adjacent links and fixed overlaps in the SDK model. Geoms 7 and 8 are the tips.
    minimum = 0.03
    for a in range(6):
        for b in range(7 if fingers_only else a + 2, 9):
            dist = mj.mj_geomDistance(c.m, c.d, a, b, 0.03, None)
            if not np.isfinite(dist) or dist < 0.004:
                raise ValueError(f"Self clearance geoms {a}/{b} {1000 * dist:.5f} mm < 4 mm")
            minimum = min(minimum, dist)
    return minimum


def verify_path(steps, *, mode="agent", start_q=None, require_rest=True, quiet=False):
    if mode not in ("agent", "survey", "stereo"):
        raise ValueError("Unknown mode")
    c = Cell()
    # Check the arm links as well as the hand. Exclude the fixed base.
    boxes = c.m.geom_aabb[1:6]
    start = REST if start_q is None else np.array(start_q)
    low = np.inf
    vmax = 0.0
    separation = np.inf
    count = 0
    for step in steps:
        if not np.all(np.isfinite(step.q)) or not 0 < step.seconds < np.inf:
            raise ValueError("Invalid step")
        if step.curve is None and np.max(abs(step.q - start)) * 1.875 / step.seconds > 0.28:
            raise ValueError(f"Fast joint step {step.name}")
        if step.curve is not None and not np.allclose(step.at(start, 0), start, atol=1e-8, rtol=0):
            raise ValueError("Discontinuous path")
        n = int(np.ceil(step.seconds * 100))
        last = c.pose(start)[0]
        pivot = last if step.name in ("roll", "orient") else None
        previous = start
        for i in range(n + 1):
            q = step.at(start, i / n)
            p, R = c.pose(q)
            if (
                np.min(q - c.limits[:, 0]) < -0.0001
                or np.max(q - c.limits[:, 1]) > 0.0001
                or not np.all(np.isfinite(p))
            ):
                raise ValueError("Joint limit")
            if mode == "survey" and (p[0] < -0.29 or abs(p[1]) > 0.13 or not 0.135 < p[2] < 0.32):
                raise ValueError(f"Outside survey bounds at {p}")
            if mode == "stereo" and (p[0] < -0.365 or abs(p[1]) > 0.16):
                raise ValueError(f"Outside stereo bounds: {p}")
            if not (0 < p[2] < 0.49):
                raise ValueError(f"Workspace {p}")
            low = min(low, clearance(p, R, planned=True))
            z = c.d.geom_xmat[1:6, 6:9]
            bottom = c.d.geom_xpos[1:6, 2] + (z * boxes[:, :3] - abs(z) * boxes[:, 3:]).sum(1)
            if not np.all(bottom >= 0.020):
                raise ValueError("Arm table clearance")
            if pivot is not None and np.linalg.norm(p - pivot) > 0.00025:
                raise ValueError("Roll moved fingertip midpoint")
            if mode == "agent":
                load = np.abs(c.gravity())
                if not np.all(load <= PLAN_GMAX):
                    j = np.argmax(load - PLAN_GMAX)
                    raise ValueError(
                        f"Gravity compensation J{j + 1} {load[j]:.2f} Nm, limit {PLAN_GMAX[j]:g} Nm"
                    )
            v = np.linalg.norm(last - p) * n / step.seconds
            vmax = max(vmax, v)
            joint_max, tip_max = (0.28, 0.105)
            if step.curve is not None:
                joint_max, tip_max = speed_limits(min(p[2], last[2]))
            if np.max(abs(q - previous)) * n / step.seconds > joint_max:
                raise ValueError(f"Fast joint step {step.name}")
            if v > tip_max:
                raise ValueError(f"Fast tip at {step.name}: {v:.4f} m/s")
            previous, last = q, p
            separation = min(separation, _arm_separation(c))
            # The default model pose has closed fingers. Check both fully spread tips too.
            if mode == "agent":
                c.pose(q, width=2 * c.m.jnt_range[6, 1])
                separation = min(separation, _arm_separation(c, fingers_only=True))
            count += 1
        if not np.allclose(q, step.q, atol=1e-8, rtol=0):
            raise ValueError("Incorrect path endpoint")
        if not quiet:
            print(step.name, "tip mm", np.round(p * 1000, 1))
        start = step.q
    if require_rest and not np.allclose(start, REST, atol=0.001):
        raise ValueError("Missing rest return")
    if not quiet:
        print(
            f"{count} samples, peak tip speed {vmax * 1000:.1f} mm/s, min hand-table bound {low * 1000:.1f} mm, nonadjacent arm clearance {separation * 1000:.1f} mm"
        )
    return vmax, low, separation


if __name__ == "__main__":
    verify_path(survey(), mode="survey")


def pose_goal(name, p, seconds, wait=0.75, R=DOWN, seed=None, cell=None):
    """Absolute tip pose in base coordinates. IK failure never returns a partial goal."""
    c = cell if cell is not None else Cell()
    if seed is None:
        seed = [2.86, 1.18, 0.54, 0.64, -0.28, 0.0]
    return Step(name, c.ik(seed, p, R), seconds, wait)


def stereo():
    return [
        Step("hold", REST, 0.25),
        Step("A", VIEW1, 3.7),
        pose_goal("C", [-0.345, 0.020, 0.235], 5.7, 1.1),
        pose_goal("D", [-0.345, 0.145, 0.235], 5.4, 1.1),
        pose_goal("E", [-0.345, 0.08, 0.285], 3.8, 0.85),
        Step("back", VIEW1, 5.7, 0.14),
        Step("park", REST, 3.7),
    ]
