"""Supervised YAM operator session. No motor register writes."""

import gc
import json
import multiprocessing as mp
import os
import signal
import sys
import time
from concurrent.futures import ProcessPoolExecutor
from contextlib import suppress
from pathlib import Path

import can
import numpy as np
from i2rt.motor_drivers.utils import DM_DISABLE, DM_ENABLE, pack_mit

from . import gripper
from .camera import Camera, scene
from .cell import HW, LEASH, Cell
from .diagnostics import SCALES, FeedbackTimeout, check_idle, drive_state, read_uint, verify
from .gateway import prepare
from .interlock import PANEL, label, latch, session, stop_reason, stopped
from .live import Live, new_workspace, prepare_operator
from .path import blend, supported
from .recovery import HomeRequested, clear_actions, hold
from .transport import MOTORS, MacBus, prefer_interactive

JOINTS = tuple(range(1, 7))
COLUMNS = ",".join(
    ["t"]
    + [f"{name}_{i}" for name in ("q", "target", "velocity", "torque") for i in JOINTS]
    + [f"{part}_C_{i}" for i in JOINTS for part in ("mos", "rotor")]
)
MODEL = os.environ.get("YAM_MODEL", "gpt-6.3-astra")


def exchange(bus, i, data, enabled):
    if (
        i not in JOINTS
        or len(data) != 8
        or (data[:7] == b"\xff" * 7 and data not in (DM_ENABLE, DM_DISABLE))
    ):
        raise ValueError("Not a supported arm command")
    bus._send(can.Message(arbitration_id=i, is_extended_id=False, data=data), 0.015)
    return drive_state(bus, i, enabled, 0.022)


def resend(i, send):
    """I2RT's driver also tries 15 times. That stays below the motors' own 0.4 s watchdog."""
    for n in range(15):
        try:
            state = send()
        except FeedbackTimeout:
            continue
        if n:
            print(f"Motor {i} missed {n} replies, sent again", flush=True)
        return state
    raise FeedbackTimeout(f"No reply from motor {i} after 15 attempts")


class Arm:
    def __init__(self, bus, cell, q):
        self.bus = bus
        self.cell = cell
        self.q = q.copy()
        self.vel = np.zeros(6)
        self.enabled = []
        self.hand_on = False
        self.rows = []
        self.transfer = None
        self.camera = None
        self.last_target = q.copy()
        self.hottest = 0.0
        self.paused = 0.0
        self.resumed_at = 0.0
        self.latched = False
        self.t = time.monotonic()

    def enable(self):
        for i in JOINTS:
            if stopped():
                raise RuntimeError("Stopped before enable")
            self.enabled.append(i)
            exchange(self.bus, i, DM_ENABLE, True)
        self.t = time.monotonic()

    def disable(self):
        errors = []
        motors = self.enabled + ([gripper.ID] if self.hand_on else [])
        for i in reversed(motors):
            try:
                if i == gripper.ID:
                    resend(i, lambda: gripper.command(self.bus, DM_DISABLE, False))
                else:
                    resend(i, lambda i=i: exchange(self.bus, i, DM_DISABLE, False))
            except Exception:
                errors.append(i)
        if errors:
            raise RuntimeError(f"CUT POWER. Disable unverified for {errors}")
        self.enabled.clear()
        self.hand_on = False

    def drive(self, i, data):
        if i == gripper.ID:
            return resend(i, lambda: gripper.command(self.bus, data, True))
        return resend(i, lambda: exchange(self.bus, i, data, True))

    def tick(self, target, scale=1.0):
        # Pinned SDK YAM gains and gravity multipliers, zero velocity reference.
        self.cell.pose(self.q)
        tau = self.cell.gravity() * scale
        if not np.all(np.isfinite(tau)) or np.max(abs(tau)) > 25.0:
            raise RuntimeError("Too large torques")  # I2RT's own check and value.
        if not np.all(np.isfinite(target)):
            raise RuntimeError("Invalid target")
        target = np.clip(target, self.q - LEASH, self.q + LEASH)
        target = np.clip(target, *self.cell.limits.T)
        t = time.monotonic()
        if not self.latched and stopped():
            self.latched = True
            self.freeze(stop_reason())
            return
        self.t = t
        out = []
        for j, i in enumerate(JOINTS):
            data = bytes(pack_mit(target[j], 0, HW.kp[j], HW.kd[j], tau[j], SCALES[i]))
            out.append(self.drive(i, data))
        self.last_target = target.copy()
        self.q = np.array([s.position for s in out])
        self.vel = np.array([s.velocity for s in out])
        torque = [s.torque for s in out]
        heat = [x for s in out for x in (s.temperature_mos, s.temperature_rotor)]
        self.hottest = max(heat)
        self.rows.append([t, *self.q, *target, *self.vel, *torque, *heat])
        time.sleep(max(0, 0.004 - (time.monotonic() - t)))

    def freeze(self, reason, resume=True):
        hold(self, reason, resume)


def settled(bus, seconds=4):
    """Confirm that every motor is off. An arm switched off in mid-air first needs to come to rest."""
    until = time.monotonic() + seconds
    while True:
        time.sleep(0.4)
        try:
            return check_idle(bus)
        except RuntimeError:
            if time.monotonic() > until:
                raise


def carry_out(arm, transfer, steps, operator_ready):
    """Run the session. Any failure with working motors holds, then Back to home folds the arm."""

    def job():
        transfer.run(steps, operator_ready)

    while True:
        try:
            return job()
        except (can.CanError, TimeoutError):
            raise
        except Exception as error:
            if supported(arm.q):
                raise
            with suppress(HomeRequested):
                arm.freeze(f"{type(error).__name__}: {error}", resume=False)
            job = transfer.go_home


def run(task=None, serial=None, model=MODEL, confirmed=False, phone=None, minutes=15):
    """Rest, start pose, then the model until home. Without a task, wait for a manual operator."""
    if task is not None:
        if not task.strip():
            raise SystemExit("Empty task")
        print(f"Model: {model}\nTask: {task}")
    # Keep planning in a separate process, away from the servo loop.
    pool = ProcessPoolExecutor(max_workers=1, mp_context=mp.get_context("spawn"))
    if stopped() or not sys.stdin.isatty():
        raise SystemExit("Stop latched, stale panel or no operator console")
    question = "agent • Base secure, cell clear and at switch? Type AGENT: "
    if not confirmed and input(question) != "AGENT":
        return
    workspace = new_workspace()
    source = PANEL / "source.new"
    source.write_text(workspace.name)
    source.replace(PANEL / "source")
    prefer_interactive()
    serial = verify(serial)
    folder = Path("captures") / time.strftime("agent-%Y%m%d-%H%M%S")
    folder.mkdir()
    print(folder, flush=True)
    operator_ready = prepare_operator(workspace, folder, task, model) if task else None
    cell = Cell()
    with (
        session(PANEL),
        Camera().stream() as cam,
        scene(phone, workspace),
        MacBus(serial) as bus,
    ):
        state = check_idle(bus, True)
        if any(read_uint(bus, i, 9) != 8000 or read_uint(bus, i, 10) != 1 for i in MOTORS):
            raise RuntimeError("Watchdog or mode mismatch")
        q = np.array([state[i].position for i in JOINTS])
        if not supported(q, 0.015):
            raise RuntimeError(f"Fold the arm fully onto its stops first. Joints {q.round(3)}")
        # This pose is the session's rest. Check the whole way out and back to it before enable.
        steps = pool.submit(prepare, q).result()
        if stopped():
            raise RuntimeError("Panel not ready")
        (folder / "rest.jpg").write_bytes(cam.latest)
        (folder / "rest.json").write_text(json.dumps(dict(q=q.tolist())))
        arm = Arm(bus, cell, q)
        arm.camera = cam
        clear_actions()
        gc.collect()
        gc.disable()
        signal.signal(signal.SIGINT, lambda *args: latch())
        signal.signal(signal.SIGTERM, lambda *args: latch())
        transfer = None
        try:
            arm.enable()
            ramp = time.monotonic()
            while time.monotonic() - ramp < 0.9:
                arm.tick(q, blend((time.monotonic() - ramp) / 0.9))
            transfer = Live(arm, cam, folder, pool, workspace, rest=q, minutes=minutes)
            arm.transfer = transfer
            carry_out(arm, transfer, steps, operator_ready)
            if max(abs(arm.q - q)) > 0.055:
                arm.freeze("Check return to support")
            label("Settling at rest")
            t = time.monotonic()
            while time.monotonic() - t < 1.2:
                arm.tick(q, 1 - blend((time.monotonic() - t) / 1.2))
        finally:
            try:
                arm.disable()
                settled(bus)
                label("Idle • Drives disabled")
            finally:
                gc.enable()
                clear_actions()
                if transfer:
                    transfer.save()
                np.savetxt(
                    folder / "feedback.csv", arm.rows, delimiter=",", fmt="%.6f", header=COLUMNS
                )
            print("All drives disabled", flush=True)
