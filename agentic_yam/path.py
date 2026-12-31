"""Finite paths in the one supervised bench setup. Metres, radians, seconds."""

from dataclasses import dataclass

import numpy as np
from scipy.interpolate import CubicSpline

from .cell import Cell

# Folded on its own stops. A session returns to the exact folded pose it began in.
# VIEW is lifted clear of the stops, facing forward.
REST = np.array([0.0, 0.0, 0.0, -0.0891, 0.0, 0.0])
VIEW = np.array([0.0, 0.32, 0.39, -0.15, 0.0, 0.0])
# Forward is positive X, left is positive Y and the tabletop is Z = 0.
# Hand level and pointing forward, jaws closing sideways.
LEVEL = np.array([[0.0, 0.0, 1.0], [-1.0, 0.0, 0.0], [0.0, -1.0, 0.0]])

# Pace of a Cartesian move, not a limit: joint rad/s and tip m/s.
JOINT_PACE, TIP_PACE = 0.235, 0.032


@dataclass
class Step:
    name: str
    q: np.ndarray
    seconds: float
    wait: float = 0.6
    curve: CubicSpline | None = None

    def at(self, start, u):
        """Position along the step, u from 0 to 1."""
        if self.curve is None:
            return start + (self.q - start) * blend(u)
        # Integrate a smooth velocity ramp over the first and last quarter.
        # Position, velocity and acceleration are continuous at both joins.
        t = max(0.0, min(u, 1 - u))
        s = (16 * t**3 * (1 - 2 * t) if t < 0.25 else t - 0.125) / 0.75
        return self.curve(s if u < 0.5 else 1 - s)


def supported(q, tolerance=0.055):
    """The folded shoulder, elbow and wrist carry the arm, whatever the base and wrist angles."""
    return bool(np.max(abs(np.asarray(q)[1:4] - REST[1:4])) <= tolerance)


def blend(u):
    u = min(1.0, max(0.0, u))
    return u**3 * (10 + u * (-15 + 6 * u))


def pose_goal(name, p, seconds, wait=0.75, R=LEVEL, seed=None, cell=None):
    """Absolute tip pose in base coordinates. IK failure never returns a partial goal."""
    c = cell if cell is not None else Cell()
    if seed is None:
        seed = [0.0, 1.18, 0.54, 0.64, 0.0, 0.0]
    return Step(name, c.ik(seed, p, R), seconds, wait)
