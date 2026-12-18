"""Supervised, finite YAM paths. No motor register writes."""

import gc
import json
import signal
import sys
import time
from pathlib import Path

import can
import numpy as np
from i2rt.motor_drivers.utils import DM_DISABLE, DM_ENABLE, pack_mit

from . import gripper
from .camera import Camera
from .cell import GMAX, HW, TMAX, Cell
from .diagnostics import SCALES, FeedbackTimeout, check_idle, drive_state, read_uint, verify
from .interlock import PANEL, label, latch, stopped
from .path import REST, Step, blend, stereo, survey, verify_path
from .transport import MacBus, prefer_interactive

JOINTS = tuple(range(1, 7))


def exchange(bus, i, data, enabled):
    if (
        i not in JOINTS
        or len(data) != 8
        or (data[:7] == b"\xff" * 7 and data not in (DM_ENABLE, DM_DISABLE))
    ):
        raise ValueError("Not a supported arm command")
    bus._send(can.Message(arbitration_id=i, is_extended_id=False, data=data), 0.015)
    return drive_state(bus, i, enabled, 0.022)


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
        self.healthy = False
        self.late = False
        self.paused = 0.0
        self.resumed_at = 0.0
        self.latched = False
        self.t = time.monotonic()

    def enable(self):
        for i in JOINTS:
            if stopped():
                raise RuntimeError("Stopped before enable")
            self.enabled.append(i)
            s = exchange(self.bus, i, DM_ENABLE, True)
            if abs(s.position - self.q[i - 1]) > 0.02:
                raise RuntimeError("Moved during enable")
        self.t = time.monotonic()

    def disable(self):
        errors = []
        motors = self.enabled + ([gripper.ID] if self.hand_on else [])
        for i in reversed(motors):
            try:
                if i == gripper.ID:
                    gripper.command(self.bus, DM_DISABLE, False)
                else:
                    exchange(self.bus, i, DM_DISABLE, False)
            except Exception:
                errors.append(i)
        if errors:
            raise RuntimeError(f"CUT POWER. Disable unverified for {errors}")
        self.enabled.clear()
        self.hand_on = False

    def drive(self, i, data):
        try:
            if i == gripper.ID:
                return gripper.command(self.bus, data, True)
            return exchange(self.bus, i, data, True)
        except FeedbackTimeout:
            # One outstanding setpoint. Wait for its reply within this cycle, never resend.
            self.late = True
            return drive_state(self.bus, i, True, max(0, self.t + 0.05 - time.monotonic()))

    def tick(self, target, scale=1.0):
        # Pinned SDK YAM gains and gravity multipliers, zero velocity reference.
        self.cell.pose(self.q)
        tau = self.cell.gravity() * scale
        if not np.all(np.isfinite(tau)) or np.any(abs(tau) > GMAX):
            raise RuntimeError("Gravity estimate invalid")
        target = np.clip(target, *self.cell.limits.T)
        if not np.all(np.isfinite(target)) or np.max(abs(target - self.q)) > 0.105:
            raise RuntimeError("Tracking bound")
        t = time.monotonic()
        if not self.latched and stopped():
            self.latched = True
            self.freeze("STOP requested")
            return
        elapsed = t - self.t
        self.t = t
        self.late = False
        out = []
        for j, i in enumerate(JOINTS):
            data = bytes(pack_mit(target[j], 0, HW.kp[j], HW.kd[j], tau[j], SCALES[i]))
            out.append(self.drive(i, data))
        self.last_target = target.copy()
        self.q = np.array([s.position for s in out])
        self.vel = np.array([s.velocity for s in out])
        torque = np.array([s.torque for s in out])
        if not self.latched:
            self.rows.append([t, *self.q, *target, *self.vel, *torque])
        self.healthy = bool(
            np.all(abs(torque) < TMAX)
            and max(max(s.temperature_mos, s.temperature_rotor) for s in out) < 50
        )
        if not self.latched:
            if np.max(abs(self.vel)) > 1.25 or np.any(abs(torque) > TMAX):
                self.freeze(f"Motion guard {elapsed:.3f}s velocity {self.vel} torque {torque}")
            if any(max(s.temperature_mos, s.temperature_rotor) > 55 for s in out):
                self.freeze("Temperature guard")
            if self.late or elapsed > 0.05:
                elapsed = max(elapsed, time.monotonic() - t)
                self.freeze(f"Timing {elapsed:.3f} s")
        time.sleep(max(0, 0.004 - (time.monotonic() - t)))

    def freeze(self, reason):
        from .recovery import hold

        hold(
            self,
            reason,
            reason.startswith("Timing") or reason in ("STOP requested", "Idle timeout"),
        )

    def move(self, start, step, cam, folder):
        print(f"{step.name} starting", flush=True)
        label("Moving • " + step.name)
        u = 0.0
        last = time.monotonic()
        while u < step.seconds + step.wait:
            now = time.monotonic()
            u += min(0.009, now - last)
            last = now
            cam.check()
            target = step.at(start, u / step.seconds)
            self.tick(target)
        p, R = self.cell.pose(self.q)
        print(step.name, "actual rad", self.q.round(4), "tip mm", (1000 * p).round(1), flush=True)
        frame = cam.latest
        record = dict(q=self.q.tolist(), tip_m=p.tolist(), tip_R=R.tolist(), t=self.t)
        (folder / (step.name + ".jpg")).write_bytes(frame)
        (folder / (step.name + ".json")).write_text(json.dumps(record))
        return step.q


def run():
    kind = sys.argv[1] if len(sys.argv) > 1 else "survey"

    task = None
    if len(sys.argv) > 2:
        if (
            kind != "agent"
            or len(sys.argv) != 4
            or sys.argv[2] != "--task"
            or not sys.argv[3].strip()
        ):
            raise SystemExit('Expected agent --task "goal"')
        task = sys.argv[3]
        print("Operator task:", task)

    pool = None
    if kind == "agent":
        import multiprocessing as mp
        from concurrent.futures import ProcessPoolExecutor

        from .gateway import prepare
        from .live import Live, new_workspace, prepare_operator

        pool = ProcessPoolExecutor(max_workers=1, mp_context=mp.get_context("spawn"))
        steps = pool.submit(prepare).result()
    elif kind in ("hold", "survey", "stereo"):
        steps = {"hold": survey()[:1], "survey": survey(), "stereo": stereo()}[kind]
        verify_path(steps, mode="survey" if kind == "hold" else kind)
    else:
        raise SystemExit("Expected agent, survey, hold or stereo")
    if stopped() or not sys.stdin.isatty():
        raise SystemExit("Stop latched, stale panel or no operator console")
    confirm = kind.upper() if kind == "agent" else "SURVEY"
    if input(f"{kind} • Base secure, cell clear and at switch? Type {confirm}: ") != confirm:
        return
    if kind == "agent":
        workspace = new_workspace()
        source = PANEL / "source.new"
        source.write_text(workspace.name)
        source.replace(PANEL / "source")
    prefer_interactive()
    serial = verify()
    folder = Path("captures") / time.strftime(kind + "-%Y%m%d-%H%M%S")
    folder.mkdir()
    print(folder, flush=True)
    operator_ready = prepare_operator(workspace, folder, task) if task else None
    cell = Cell()
    with Camera().stream() as cam, MacBus(serial) as bus:
        state = check_idle(bus, True)
        if any(
            read_uint(bus, i, 9) != 8000 or read_uint(bus, i, 10) != 1
            for i in (range(1, 8) if kind == "agent" else JOINTS)
        ):
            raise RuntimeError("Watchdog or mode mismatch")
        q = np.array([state[i].position for i in JOINTS])
        opening = state[7].position
        known_hand = abs(opening - 0.94) < 0.06 or (kind == "agent" and abs(opening + 1.023) < 0.06)
        # This supported pose was measured after the last successful return.
        # Validate the entire alignment curve before enable, including the actual wrist roll.
        supported = REST
        if kind == "agent":
            supported = np.array([3.0592, 0.0025, 0.0029, -0.0879, -0.0074, -0.0109])
        if max(abs(q - supported)) > 0.015 or not known_hand:
            raise RuntimeError(f"Unexpected rest pose {q}")
        if kind == "agent":
            verify_path([Step("align", REST, 0.9)], start_q=q)
        if stopped():
            raise RuntimeError("Panel not ready")
        (folder / "rest.jpg").write_bytes(cam.latest)
        (folder / "rest.json").write_text(json.dumps(dict(q=q.tolist())))
        arm = Arm(bus, cell, q)
        arm.camera = cam
        from .recovery import clear_actions

        clear_actions()
        gc.collect()
        gc.disable()
        signal.signal(signal.SIGINT, lambda *args: latch())
        signal.signal(signal.SIGTERM, lambda *args: latch())
        transfer = None
        try:
            arm.enable()
            try:
                ramp = time.monotonic()
                while time.monotonic() - ramp < 0.9:
                    fraction = blend((time.monotonic() - ramp) / 0.9)
                    goal = q + fraction * (REST - q) if kind == "agent" else REST
                    arm.tick(goal, fraction)
                transfer = None
                if kind == "agent":
                    transfer = Live(arm, cam, folder, pool, workspace)
                    arm.transfer = transfer
                    transfer.run(steps, operator_ready)
                else:
                    begin = REST
                    for step in steps:
                        begin = arm.move(begin, step, cam, folder)
                if max(abs(arm.q - REST)) > 0.055:
                    arm.freeze("Check return to support")
                label("Settling at rest")
                t = time.monotonic()
                while time.monotonic() - t < 1.2:
                    arm.tick(REST, 1 - blend((time.monotonic() - t) / 1.2))
            except Exception as error:
                if (
                    not arm.latched
                    and max(abs(arm.q - REST)) > 0.055
                    and not isinstance(error, (can.CanError, TimeoutError))
                ):
                    arm.freeze(str(error))
                raise
        finally:
            try:
                arm.disable()
                time.sleep(0.4)
                check_idle(bus)
                label("Idle • Drives disabled")
            finally:
                gc.enable()
                clear_actions()
                if transfer:
                    transfer.save()
                np.savetxt(folder / "feedback.csv", arm.rows, delimiter=",", fmt="%.6f")
            print("All drives disabled", flush=True)


if __name__ == "__main__":
    run()
