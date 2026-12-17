"""One supervised cable transfer. Task requests are poses, never arbitrary motor packets."""

import json
import select
import sys
import time
from pathlib import Path

import numpy as np
from i2rt.motor_drivers.utils import DM_ENABLE

from . import gripper
from .interlock import label, stopped
from .path import REST, VIEW1, Step, blend, pose_goal, verify_path

OPEN = -1.1
PINCH = 0.943


def plan():
    recipe = json.loads((Path(__file__).resolve().parents[1] / "plans/cable.json").read_text())
    goals = {g["label"]: g for g in recipe["goals"]}

    def point(key):
        return np.array(goals[key]["tip_m"])

    grip = point("near_leg_pinch")
    if np.linalg.norm(grip - [-0.443, 0.074, 0.205]) > 0.002:
        raise ValueError("Outside calibrated pinch zone")
    # Bias 4 mm upward to preserve lip clearance under residual tracking error.
    grip[2] += 0.004
    trial = grip + goals["test_lift"]["delta_m"]

    def up(name, z, seconds):
        return pose_goal(name, [*grip[:2], z], seconds, 0.2)

    view = pose_goal("pre", [-0.345, 0.074, 0.247], 5.6)
    steps = [
        Step("A", VIEW1, 3.7),
        view,
        pose_goal("stage", point("stage") + [0, 0, 0.016], 3.2, 1.5),
        pose_goal("check", point("check_approach") + [0, 0, 0.008], 2.3, 2.1),
        pose_goal("pinch", grip, 3.4, 2.0),
        pose_goal("trial", trial, 1.4, 1.0),
        up("rise", 0.250, 2.5),
        up("rise2", 0.295, 2.6),
        pose_goal("lift", point("lift"), 2.4),
        up("rise3", 0.39, 2.5),
        up("rise4", 0.43, 2.4),
        pose_goal("clear", point("clear"), 2.4),
        pose_goal("transfer", [-0.370, 0.051, 0.47], 3.1, 0.1),
        pose_goal("carry", point("carry"), 3.7),
        pose_goal("lower", [-0.285, 0.026, 0.390], 3.6, 0.1),
        pose_goal("lower2", [-0.285, 0.026, 0.31], 3.2, 0.1),
        pose_goal("release", point("release"), 3.2, 1.0),
        pose_goal("retreat", point("retreat"), 2.1),
        Step("back", VIEW1, 3.2),
        Step("park", REST, 3.7),
    ]
    verify_path(steps, scan=False, pick=True)
    return steps


def clearance(p, R):
    # Cylinder enclosing the rim at [-461,72,162] mm plus a margin.
    # Bound the actual tapered pads in slices using the YAM fingertip meshes.
    if not (-0.477 < p[0] < -0.2 and -0.04 < p[1] < 0.167 and 0.12 < p[2] < 0.505):
        raise ValueError(f"Bench envelope {p}")
    if p[0] > -0.382 or p[2] > 0.28:
        return
    if p[2] < 0.191 or abs(R[2, 2]) > 0.125:
        raise ValueError(f"Low or tilted approach: {p}")
    for near, far, height, half in [
        (0, 0.015, 0.014, 0.035),
        (0.015, 0.036, 0.021, 0.04),
        (0.036, 0.071, 0.031, 0.06),
        (0.071, 0.16, 0.036, 0.076),
    ]:
        # x alone separates points on the robot side of the cylinder.
        x = p[0] - near * R[0, 2] - half * abs(R[0, 0]) - height * abs(R[0, 1])
        low = p[2] - height - half * abs(R[2, 0]) - max(near * R[2, 2], far * R[2, 2])
        if x < -0.405 and low < 0.170:
            raise ValueError(f"Rim clearance {low:.4f} m at {p}")


if __name__ == "__main__":
    plan()


class Transfer:
    def __init__(self, arm, cam, folder):
        self.arm = arm
        self.cam = cam
        self.folder = folder
        self.bias = np.zeros(6)
        self.nominal = REST
        self.hand = None
        self.demand = OPEN
        self.frames = []
        self.index = 0
        self.reversible = False
        self.cursor = REST
        self.last_frame = 0.0
        self.n = 0
        self.log = []
        self.effort = 0.0

    def save(self):
        (self.folder / "timing.json").write_text(json.dumps(self.log))
        for n, frame in self.frames:
            (self.folder / f"{n:05}.jpg").write_bytes(frame)

    def clock(self):
        return time.monotonic() - getattr(self.arm, "paused", 0.0)

    def tick(self, target, adapt=True):
        self.cursor = target.copy()
        a = self.arm
        self.cam.check()
        now = time.monotonic()
        dt = np.clip(now - a.t, 0, 0.009)
        if adapt:
            # Small bounded integral trim for direction-dependent friction.
            err = target - a.q
            self.bias = np.clip(self.bias + np.clip(err * 2.4, -0.034, 0.034) * dt, -0.047, 0.047)
        else:
            self.bias *= np.exp(-dt * 2)
        a.tick(target + self.bias)
        if self.hand is not None:
            if stopped():
                a.freeze("STOP requested")
            # Damped servo. Clamp closing effort to well below the empty calibration.
            effort = float(np.clip((self.demand - self.hand.position) * 1.5, -0.26, 0.22))
            if self.demand == PINCH:
                effort = 0.20
            self.effort = effort
            self.hand = gripper.command(a.bus, gripper.drive_frame(effort), True)
            h = self.hand
            if (
                abs(h.velocity) > 2.6
                or abs(h.torque) > 0.65
                or not -1.45 < h.position < 1.12
                or max(h.temperature_mos, h.temperature_rotor) > 50
            ):
                a.freeze("Gripper guard")
        p, R = a.cell.pose(a.q)
        try:
            clearance(p, R)
        except ValueError as exc:
            a.freeze(str(exc))
        if now - self.last_frame > 0.14:
            self.last_frame = now
            self.log.append(
                [self.n, now, *p, *a.q, self.hand.position if self.hand else None, self.effort]
            )
            if len(self.frames) < 1450:
                self.frames.append((self.n, self.cam.latest))
            self.n += 1

    def record(self, name):
        a = self.arm
        p, R = a.cell.pose(a.q)
        h = self.hand.position if self.hand else None
        print(
            name,
            "measured mm",
            np.round(p * 1000, 1),
            "tilt deg",
            round(np.degrees(np.arcsin(R[2, 2])), 1),
            "gripper",
            round(h, 4) if h is not None else "-",
            flush=True,
        )
        record = dict(q=a.q.tolist(), tip_m=p.tolist(), tip_R=R.tolist(), t=a.t, gripper=h)
        (self.folder / (name + ".jpg")).write_bytes(self.cam.latest)
        (self.folder / (name + ".json")).write_text(json.dumps(record))
        return p, R

    def wait(self, seconds, adapt=True):
        until = self.clock() + seconds
        while self.clock() < until:
            self.tick(self.nominal, adapt)

    def follow(self, step):
        label("Moving • " + step.name)
        t0 = time.monotonic()
        t = 0
        while t < step.seconds:
            now = time.monotonic()
            t += min(0.009, now - t0)
            t0 = now
            q = self.nominal + (step.q - self.nominal) * blend(t / step.seconds)
            self.tick(q, step.name not in ("A", "back", "park"))
        self.nominal = step.q
        self.wait(step.wait, step.name not in ("A", "back", "park"))
        return self.record(step.name)

    def gate(self, name):
        # Only the next prevalidated leg or a reverse along the visited path.
        label("Holding • " + name)
        end = self.clock() + 65
        print("Review", name, "| next or return", flush=True)
        while self.clock() < end:
            self.tick(self.nominal, True)
            if select.select([sys.stdin], [], [], 0)[0]:
                return sys.stdin.readline().strip() == name
        print("Review timed out, returning", flush=True)
        return False

    def start_hand(self):
        self.arm.hand_on = True
        self.hand = gripper.command(self.arm.bus, DM_ENABLE, True)
        self.wait(2.9)
        if abs(self.hand.position - OPEN) > 0.23:
            raise RuntimeError("Jaws did not open")

    def end_hand(self):
        self.demand = PINCH
        self.wait(3.5)
        gripper.command(self.arm.bus, gripper.DM_DISABLE, False)
        self.arm.hand_on = False
        self.hand = None

    def retract(self, steps, index):
        self.reversible = False
        if self.hand:
            self.demand = OPEN
            self.wait(2.8)
        # Return over the same verified joint curves with the jaws clear.
        for k in range(index - 1, -1, -1):
            previous = steps[k]
            if k == 1 and self.hand:
                self.end_hand()
            self.follow(Step("reverse-" + previous.name, previous.q, steps[k + 1].seconds, 0.4))
        if self.hand:
            self.end_hand()
        self.follow(Step("park", REST, steps[0].seconds, 0.55))

    def run(self, steps):
        for index, step in enumerate(steps):
            self.index = index
            self.reversible = index <= 5
            p, R = self.follow(step)
            name = step.name
            if name == "pre":
                self.start_hand()
            if name in ("check", "pinch", "trial", "lift", "clear"):
                if name in ("check", "pinch", "trial"):
                    want = self.arm.cell.pose(step.q)[0]
                    if (
                        max(abs(p - want)) > 0.006
                        or p[2] < 0.198
                        or abs(R[2, 2]) > 0.035
                        or abs(R[0, 0]) > 0.045
                    ):
                        print("Outside approach tolerance, withdrawing", flush=True)
                        self.retract(steps, index)
                        return
                if not self.gate(name):
                    self.retract(steps, index)
                    return
            if name == "pinch":
                self.demand = PINCH
                self.wait(3.65)
                self.record("grasp")
                if not 0.30 < self.hand.position < 0.916 or not self.gate("grasp"):
                    print("No confirmed grasp, returning", flush=True)
                    self.retract(steps, index)
                    return
            if name == "release":
                self.demand = OPEN
                self.wait(2.95)
                self.record("dropped")
                if abs(self.hand.position - OPEN) > 0.23:
                    self.arm.freeze("Check open jaws")
            if name == "retreat":
                self.end_hand()
        print("Transfer path complete. Verify images before scoring.", flush=True)
