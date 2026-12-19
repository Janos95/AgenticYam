"""Finite paths in the one supervised bench setup. Metres, radians, seconds."""

from dataclasses import dataclass

import numpy as np
from scipy.interpolate import CubicSpline

from .cell import GMAX, TMAX, Cell

# Speed limits throughout a Cartesian trajectory, in rad/s and m/s.
MAX_JOINT_SPEED = 0.235
MAX_TIP_SPEED = 0.032

# Shoulder feedback exceeded modeled compensation by about 3.95 Nm in prior runs.
# Reserve 4 Nm for control effort while planning. Live trip thresholds stay unchanged.
PLAN_GMAX = GMAX.copy()
PLAN_GMAX[1] = min(GMAX[1], TMAX[1] - 4.0)

REST = np.array([-0.0721, 0.0, 0.0, -0.0891, -0.0006, -0.0269])
VIEW1 = np.array([-0.1016, 0.32, 0.39, -0.15, 0.0, 0.0])
VIEW2 = np.array([-0.3516, 0.45, 0.52, -0.21, 0.01, 0.0])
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


def _check_contacts(c):
    # Ignore adjacent joints and the two opposing jaws. No minimum air gap.
    for pair, depth in zip(c.d.contact.geom, c.d.contact.dist):
        a, b = sorted(pair)
        if a < 6 and b > a + 1 and depth < 0:
            names = [c.m.body(c.m.geom_bodyid[k]).name for k in (a, b)]
            raise ValueError(f"Predicted self-intersection: {names[0]} / {names[1]}")


def verify_path(
    steps,
    *,
    mode="agent",
    start_q=None,
    require_rest=True,
    quiet=False,
    joint_speed=MAX_JOINT_SPEED,
    tip_speed=MAX_TIP_SPEED,
):
    if mode not in ("agent", "survey", "stereo"):
        raise ValueError("Unknown mode")
    c = Cell()
    start = REST if start_q is None else np.array(start_q)
    vmax = 0.0
    # The pinned SDK disables the gripper housing in its default contact mask.
    housing = c.m.body("gripper")
    c.m.geom_contype[housing.geomadr[0]] = c.m.body_contype[housing.id] = 1
    count = 0
    for step in steps:
        if not np.all(np.isfinite(step.q)) or not 0 < step.seconds < np.inf:
            raise ValueError("Invalid step")
        if step.curve is None and np.max(abs(step.q - start)) * 1.875 / step.seconds > 0.28:
            raise ValueError(f"Fast joint step {step.name}")
        if step.curve is not None and not np.allclose(step.at(start, 0), start, atol=1e-8, rtol=0):
            raise ValueError("Discontinuous path")
        joint_max, tip_max = (joint_speed, tip_speed) if step.curve is not None else (0.28, 0.105)
        n = int(np.ceil(step.seconds * 100))
        last = c.pose(start)[0]
        pivot = last if step.name in ("roll", "orient") else None
        previous = start
        for i in range(n + 1):
            q = step.at(start, i / n)
            p, _ = c.pose(q)
            if not np.all(np.isfinite(p)) or not np.isfinite(q).all():
                raise ValueError("Nonfinite pose")
            bounded = np.clip(q, *c.limits.T)
            j = np.argmax(abs(q - bounded))
            if abs(q[j] - bounded[j]) > 0.0001:
                raise ValueError(
                    f"Joint limit J{j + 1}: {np.degrees(q[j]):.3f}° vs {np.degrees(bounded[j]):.3f}°"
                )
            if mode == "survey" and (p[0] < -0.29 or abs(p[1]) > 0.13 or not 0.135 < p[2] < 0.32):
                raise ValueError(f"Outside survey bounds at {p}")
            if mode == "stereo" and (p[0] < -0.365 or abs(p[1]) > 0.16):
                raise ValueError(f"Outside stereo bounds: {p}")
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
            if np.max(abs(q - previous)) * n / step.seconds > joint_max:
                raise ValueError(f"Fast joint step {step.name}")
            if v > tip_max:
                raise ValueError(f"Fast tip at {step.name}: {v:.4f} m/s")
            previous, last = q, p
            _check_contacts(c)
            # The default model pose has closed fingers. Check both fully spread tips too.
            if mode == "agent":
                c.pose(q, width=2 * c.m.jnt_range[6, 1])
                _check_contacts(c)
            count += 1
        if not np.allclose(q, step.q, atol=1e-8, rtol=0):
            raise ValueError("Incorrect path endpoint")
        if not quiet:
            print(step.name, "tip mm", np.round(p * 1000, 1))
        start = step.q
    if require_rest and not np.allclose(start, REST, atol=0.001):
        raise ValueError("Missing rest return")
    if not quiet:
        print(f"{count} samples, peak tip speed {vmax * 1000:.1f} mm/s")
    return vmax


if __name__ == "__main__":
    verify_path(survey(), mode="survey")


def pose_goal(name, p, seconds, wait=0.75, R=DOWN, seed=None, cell=None):
    """Absolute tip pose in base coordinates. IK failure never returns a partial goal."""
    c = cell if cell is not None else Cell()
    if seed is None:
        seed = np.array([-0.2816, 1.18, 0.54, 0.64, -0.28, 0.0])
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
