"""Blended Cartesian motion and a separate simulation-only YAM dynamics model."""

from dataclasses import dataclass

import mujoco as mj
import numpy as np
from scipy.interpolate import BSpline, make_interp_spline

from .cell import HW, Cell
from .gateway import decode
from .path import DOWN, MAX_JOINT_SPEED, MAX_TIP_SPEED, verify_path

# Free-space simulation references. Peak speed in a half-second window in the
# recorded encoder traces was 87.6 mm/s at the tips and 0.273 rad/s at a joint.
# Keep headroom for the position servo to catch up after static friction.
SIM_TIP_SPEED = 0.064
SIM_JOINT_SPEED = 0.25


@dataclass
class Chunk:
    start: float
    seconds: float
    curve: BSpline

    @property
    def q(self):
        return self.curve(self.seconds)

    def at(self, start, u):
        # Same path interface as the hardware planner, with explicit endpoint derivatives.
        return self.curve(u * self.seconds)

    @property
    def name(self):
        return "motion"

    def state(self, t):
        if t >= self.start + self.seconds:
            q = self.q
            return q, np.zeros_like(q), np.zeros_like(q)
        x = max(t - self.start, 0)
        return self.curve(x), self.curve(x, 1), self.curve(x, 2)


def hold(q):
    return Chunk(0, 0, make_interp_spline([0, 1], [q, q], k=1))


def destinations(command, observed):
    """Deltas refer to the image's pose. All destinations are absolute after decoding."""
    words = command.split()
    if not words or words[0] not in ("move", "delta", "path"):
        raise ValueError("Expected move, delta, path or view")
    if words[0] != "path":
        if len(words) != 4:
            raise ValueError("Expected XYZ in mm")
        return [decode(words, observed)]
    if len(words) not in (7, 10, 13):
        raise ValueError("Expected two to four XYZ triples")
    previous, points = observed, []
    for j in range(1, len(words), 3):
        previous = decode(["move", *words[j : j + 3]], previous)
        points.append(previous)
    return points


def plan(cell, previous, splice, points, *, pace=1, minimum=3.6, speeds=None, leg_floor=0.45):
    """Retain the committed prefix and replace only the future, with a C2 join.

    speeds=(joint rad/s, tip m/s) replaces the default hardware and simulation caps.
    """
    if pace not in (1, 2):
        raise ValueError("Simulation pace must be 1 or 2")
    if speeds is None:
        joint_limit = min(MAX_JOINT_SPEED, SIM_JOINT_SPEED / pace)
        tip_limit = min(MAX_TIP_SPEED, SIM_TIP_SPEED / pace)
    else:
        joint_limit, tip_limit = speeds
    q, v, a = previous.state(splice)
    p, _ = cell.pose(q)
    knots = [q]
    durations = []
    for dest in points:
        dist = np.linalg.norm(dest - p)
        if dist > 0.100001:
            raise ValueError("Waypoint exceeds 100 mm from handoff")
        goal = cell.ik(knots[-1], dest, DOWN)
        durations.append(max(dist / tip_limit, max(abs(goal - knots[-1])) / joint_limit, leg_floor))
        knots.append(goal)
        p = dest
    times = np.cumsum([0, *durations])
    zeros = np.zeros_like(q)
    # Fit in nominal trajectory seconds. Under t -> pace*t, the derivatives
    # gain factors pace and pace². Undo these first to preserve the join.
    bounds = ([(1, v / pace), (2, a / pace**2)], [(1, zeros), (2, zeros)])
    seconds = max(minimum, times[-1] * (1.9 if len(points) == 1 else 1.4))
    for _ in range(7):
        if seconds > 20:
            break
        curve = make_interp_spline(times / times[-1] * seconds, knots, k=5, bc_type=bounds)
        # Refit after stretching time so we never scale the incoming velocity or acceleration.
        grid = np.linspace(0, seconds, 81)
        xyz = np.array([cell.pose(x)[0] for x in curve(grid)])
        ratio = max(
            np.max(abs(curve(grid, 1))) / joint_limit,
            np.linalg.norm(np.diff(xyz, axis=0), axis=1).max() * 80 / seconds / tip_limit,
        )
        if ratio <= 0.999:
            chunk = Chunk(splice, seconds, curve)
            verify_path(
                [chunk],
                start_q=q,
                require_rest=False,
                quiet=True,
                joint_speed=joint_limit,
                tip_speed=tip_limit,
            )
            # Compress only the validated reference in this simulated servo.
            # The MuJoCo clock, image timestamps and Sol run in wall seconds.
            if pace == 1:
                return chunk
            fast = BSpline(curve.t / pace, curve.c, curve.k)
            return Chunk(splice, seconds / pace, fast)
        seconds *= max(1.08, 1.025 * ratio)
    raise ValueError("Cannot blend within speed limits")


class Follower:
    """Simulation only. SDK position gains, integral trim and fitted load and friction."""

    def __init__(self, position):
        self.cell = Cell()
        m, d = self.cell.m, self.cell.d
        # The SDK base overlaps its adjacent housing. Validate geometry separately.
        m.opt.disableflags |= mj.mjtDisableBit.mjDSBL_CONTACT
        m.dof_armature[:6] = [0.10, 0.14, 0.18, 0.01, 0.018, 0.023]
        m.dof_frictionloss[:6] = [0.74, 1.2, 1.7, 0.18, 0.105, 0.112]
        m.dof_solref[:6, 0] = 0.008
        m.dof_solimp[:6, :2] = 0.99
        mj.mj_setConst(m, d)
        q = self.cell.ik(np.array([-0.3416, 1.2, 0.55, 0.6, -0.35, 0]), position, DOWN)
        self.cell.pose(q, 0.037)
        self.chunk = hold(q)
        self.command = q.copy()
        self.bias = np.zeros(6)
        self.vref = np.zeros(6)
        self.next_tick = 0.0
        self.history = []
        self.max_effort = np.zeros(6)
        self.max_lag = np.zeros(6)
        # Effective loads, including gearbox drag, from six recorded wrist runs.
        self.gmult = np.array([0, 0.135, 0.31, 0.404, 0.38, 0])
        self.offset = np.array([0.093, -0.21, -0.74, -0.28, 0.007, 0.0])
        self.damp = np.array([-0.5, -2.45, 0, 0, 0, 0])

    def step(self, command):
        m, d = self.cell.m, self.cell.d
        mj.mj_step1(m, d)
        g = d.qfrc_bias[:6]
        v = d.qvel[:6]
        lag = command - d.qpos[:6]
        # Planned velocity feedforward, as on the hardware servo.
        effort = HW.kp * lag + HW.kd * (self.vref - v) + HW.gravity_comp_factor * g
        self.max_effort = np.maximum(self.max_effort, abs(effort))
        self.max_lag = np.maximum(self.max_lag, abs(lag))
        d.qfrc_applied[:6] = effort - (self.offset + self.gmult * g + self.damp * v)
        # The aperture is fixed throughout this task.
        d.qfrc_applied[6:] = d.qfrc_bias[6:]
        mj.mj_step2(m, d)

    def advance(self, until):
        m, d = self.cell.m, self.cell.d
        while d.time + m.opt.timestep / 2 <= until:
            if d.time + 1.0e-9 >= self.next_tick:
                q, self.vref, _ = self.chunk.state(d.time)
                self.bias = np.clip(
                    self.bias + np.clip((q - d.qpos[:6]) * 2.4, -0.034, 0.034) * 0.005,
                    -0.047,
                    0.047,
                )
                self.command = np.clip(q + self.bias, *self.cell.limits.T)
                self.next_tick += 0.005
            t = d.time
            state = d.qpos.copy()
            self.step(self.command)
            # mj_step1 updates site transforms from the start-of-step state.
            self.history.append([t, *state, *d.site("grasp_site").xpos])
        mj.mj_forward(m, d)

    def frame_state(self):
        """Most recent 30 Hz frame with 64 ms camera delay, paired to its own pose."""
        if not self.history:
            d = self.cell.d
            return d.time, d.qpos.copy(), d.site("grasp_site").xpos.copy()
        pts = max(0, np.floor((self.cell.d.time - 0.064) * 30) / 30)
        row = self.history[round(pts / self.cell.m.opt.timestep)]
        return row[0], np.array(row[1:9]), np.array(row[-3:])
