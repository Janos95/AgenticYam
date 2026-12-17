"""Supervised empty-jaw travel test. Only motor 7 can be driven."""

import csv
import time
from pathlib import Path

import can
from i2rt.motor_drivers.utils import DM_DISABLE, DM_ENABLE, pack_mit, unpack_mit_feedback

from .camera import Camera
from .diagnostics import SCALES, check_idle, read_state, read_uint, response, verify
from .transport import MacBus

ID = 7
MAX_EFFORT = 0.30
DAMPING = 0.18
PERIOD = 0.005
MAX_TRAVEL = 6.95


def drive_frame(effort):
    if not -MAX_EFFORT <= effort <= MAX_EFFORT:
        raise ValueError("Gripper test effort out of bounds")
    # Zero stiffness and zero velocity target. Viscous damping opposes motion.
    return bytes(pack_mit(0.0, 0.0, 0.0, DAMPING, effort, SCALES[ID]))


def command(bus, payload, enabled):
    # The ordinary bus.send() remains read-only. There is no motor ID argument here.
    if not (
        payload in (DM_ENABLE, DM_DISABLE)
        or len(payload) == 8
        and payload[:6] == drive_frame(0)[:6]
        and drive_frame(-MAX_EFFORT) <= payload <= drive_frame(MAX_EFFORT)
    ):
        raise ValueError("Unexpected gripper frame")
    msg = can.Message(arbitration_id=ID, is_extended_id=False, data=payload)
    bus._send(msg, 0.012)
    state = unpack_mit_feedback(response(bus, ID), SCALES[ID])
    if state.error != int(enabled):
        raise RuntimeError(f"Gripper drive state {state.error:#x}, expected {int(enabled)}")
    return state


def disable(bus):
    for _ in range(3):
        try:
            command(bus, DM_DISABLE, False)
            time.sleep(0.03)
            if read_state(bus, ID).error == 0:
                return
        except (RuntimeError, can.CanError, TimeoutError):
            pass
    raise RuntimeError("CUT POWER: could not verify gripper disable")


def guard(s, start, direction):
    travel = direction * (s.position - start)
    if not -0.08 < travel < MAX_TRAVEL or abs(s.position) > 12.1:
        raise RuntimeError(f"Unexpected gripper travel {travel:.3f} rad")
    if (
        abs(s.velocity) > 2.6
        or abs(s.torque) > 0.65
        or max(s.temperature_mos, s.temperature_rotor) > 50
    ):
        raise RuntimeError(f"Gripper speed, effort or temperature guard: {s}")


def sweep(bus, cam, direction, rows):
    phase = {-1: "open", 1: "close"}[direction]
    cam.check()
    before = check_idle(bus, quiet=True)[ID]
    if read_uint(bus, ID, 9) != 8000 or read_uint(bus, ID, 10) != 1:
        raise RuntimeError("Unexpected watchdog or mode register")
    print(f"{phase} starting at {before.position:.4f} rad", flush=True)
    start = last = time.monotonic()
    anchor = before.position
    stable_since = start
    try:
        command(bus, DM_ENABLE, True)
        while True:
            now = time.monotonic()
            if now - start > 12 or now - last > 0.035:
                raise TimeoutError(f"Stopped {phase} on duration or timing limit")
            cam.check()
            effort = direction * MAX_EFFORT * min(1, (now - start) / 0.28)
            s = command(bus, drive_frame(effort), True)
            rows.append((time.monotonic(), phase, effort, *s))
            guard(s, before.position, direction)
            if abs(s.position - anchor) > 0.008 or abs(s.velocity) > 0.12:
                anchor, stable_since = s.position, now
            if now - start > 0.40 and now - stable_since > 0.26:
                break
            last = now
            time.sleep(max(0, now + PERIOD - time.monotonic()))
    finally:
        disable(bus)
    time.sleep(0.7)
    released = check_idle(bus, quiet=True)[ID]
    rows.append((time.monotonic(), phase + "-released", 0, *released))
    print(
        f"{phase}: at stop {s.position:.4f} rad, released {released.position:.4f} rad", flush=True
    )
    return s.position


def test_travel(serial=None):
    serial = verify(serial)
    folder = Path("captures") / time.strftime("%Y%m%d-%H%M%S")
    folder.mkdir(parents=True, exist_ok=False)
    print(folder, flush=True)
    rows = []
    try:
        with Camera(folder).stream() as cam, MacBus(serial) as bus:
            opened = sweep(bus, cam, -1, rows)
            closed = sweep(bus, cam, 1, rows)
            check_idle(bus)
            print(f"Observed span {closed - opened:.4f} rad. All drives disabled.")
            time.sleep(0.45)
            cam.check()
    finally:
        with (folder / "motors.csv").open("w") as f:
            w = csv.writer(f)
            w.writerow(
                [
                    "monotonic_s",
                    "phase",
                    "command_Nm",
                    "state",
                    "position_rad",
                    "velocity_rad_s",
                    "torque_Nm",
                    "mos_C",
                    "rotor_C",
                ]
            )
            w.writerows(rows)
    return folder
