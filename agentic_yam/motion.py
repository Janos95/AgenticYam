"""Supervised arm and gripper motion, measurement and recording."""

import json
import time

import numpy as np
from i2rt.motor_drivers.utils import DM_ENABLE

from . import gripper
from .interlock import label, stopped
from .path import REST, blend, clearance

OPEN = -1.1
PINCH = 0.943


class Motion:
    def __init__(self, arm, cam, folder):
        self.arm = arm
        self.cam = cam
        self.folder = folder
        self.bias = np.zeros(6)
        self.nominal = REST
        self.hand = None
        self.demand = OPEN
        self.frames = []
        self.reversible = False
        self.cursor = REST
        self.last_frame = 0.0
        self.log = []
        self.effort = 0.0

    def save(self):
        (self.folder / "timing.json").write_text(json.dumps(self.log))
        for n, frame in enumerate(self.frames):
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
            self.hand = a.drive(gripper.ID, gripper.drive_frame(effort))
            h = self.hand
            if (
                abs(h.velocity) > 2.6
                or abs(h.torque) > 0.65
                or not -1.45 < h.position < 1.12
                or max(h.temperature_mos, h.temperature_rotor) > 50
            ):
                a.freeze("Gripper guard")
            if a.late:
                a.freeze("Timing gripper feedback")
        p, R = a.cell.pose(a.q)
        try:
            clearance(p, R)
        except ValueError as exc:
            a.freeze(str(exc))
        if now - self.last_frame > 0.14:
            self.last_frame = now
            jaw = self.hand.position if self.hand else None
            self.log.append([len(self.log), now, *p, *a.q, jaw, self.effort])
            if len(self.frames) < 1450:
                self.frames.append(self.cam.latest)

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

    def start_hand(self):
        self.arm.hand_on = True
        self.hand = gripper.command(self.arm.bus, DM_ENABLE, True)
        self.wait(2.9)
        if abs(self.hand.position - OPEN) > 0.23:
            raise RuntimeError("Jaws did not open")

    def end_hand(self):
        gripper.command(self.arm.bus, gripper.DM_DISABLE, False)
        self.arm.hand_on = False
        self.hand = None
