"""Deliberate re-entry after a controlled hold with live communications."""

import select
import sys
import time
from dataclasses import dataclass

import numpy as np

from . import gripper, motion
from .interlock import PANEL, label, latch, stopped


class ParkRequested(Exception):
    pass


@dataclass
class Recheck:
    good_since: float | None = None

    def update(self, t, healthy):
        if not healthy:
            self.good_since = None
        elif self.good_since is None:
            self.good_since = t
        return self.good_since is not None and t - self.good_since >= 2.0


def clear_actions():
    for name in ["CAN_PARK", "CAN_RESUME", "RESUME", "PARK"]:
        (PANEL / name).unlink(missing_ok=True)


def hold(arm, reason, can_recover):
    # No hand-off to a background controller. Continue holding with fresh feedback.
    from .path import clearance

    arm.latched = True
    started = time.monotonic()
    ref = arm.q.copy()
    target = arm.last_target.copy() if can_recover else ref.copy()
    clear_actions()
    latch()
    marker = (PANEL / "STOP").stat().st_mtime_ns
    automatic = reason.startswith("Timing") and not (PANEL / "MANUAL").exists()
    label("Holding • Rechecking")
    print("STOP:", reason, "holding, rechecking", flush=True)
    gate = Recheck()
    ready = False
    last = started
    transfer = arm.transfer
    jaw_ref = transfer.hand if transfer else None
    first_p = arm.cell.pose(ref)[0]
    fresh = 0
    while True:
        arm.tick(target)
        now = time.monotonic()
        ok = can_recover and arm.healthy and now - last < 0.05
        last = now
        if arm.hand_on:
            if jaw_ref is None:
                can_recover = False
                effort = 0.0
            else:
                effort = float(
                    np.clip(1.5 * (jaw_ref.position - transfer.hand.position), -0.2, 0.2)
                )
                if (
                    transfer.demand == motion.PINCH
                    and transfer.effort > 0.15
                    and abs(jaw_ref.velocity) < 0.08
                    and jaw_ref.torque > 0.12
                ):
                    effort = 0.20
            hand = arm.drive(gripper.ID, gripper.drive_frame(effort))
            if transfer:
                transfer.hand = hand
            ok = (
                ok
                and jaw_ref is not None
                and abs(hand.position - jaw_ref.position) < 0.10
                and abs(hand.velocity) < 0.13
                and abs(hand.torque) < 0.55
                and max(hand.temperature_rotor, hand.temperature_mos) < 50
            )
        try:
            arm.camera.check()
            p, R = arm.cell.pose(arm.q)
            clearance(p, R)
            ok = (
                ok
                and np.max(abs(arm.q - ref)) < 0.025
                and np.max(abs(p - first_p)) < 0.006
                and np.max(abs(arm.vel)) < 0.13
            )
            pulse = float((PANEL / "heartbeat").read_text())
            ok = ok and 0 <= time.monotonic() - pulse < 0.2
        except (OSError, RuntimeError, ValueError):
            ok = False
        was_ready = ready
        ready = gate.update(now, ok and not arm.late)
        if ready and now - fresh > 0.5:
            (PANEL / "held.jpg").write_bytes(arm.camera.latest)
            fresh = now
        if ready and not was_ready:
            print(
                "RECHECK OK. Inspect .local/panel/held.jpg. Use panel or timing recovery console.",
                flush=True,
            )
        allow_park = transfer is not None and transfer.reversible
        for name, permit in [("CAN_PARK", allow_park), ("CAN_RESUME", True)]:
            f = PANEL / name
            if ready and permit and not f.exists():
                f.touch()
            if not ready and f.exists():
                f.unlink()
        # A physical click always overrides a queued console command.
        request = None
        if select.select([sys.stdin], [], [], 0)[0]:
            cmd = sys.stdin.readline().strip()
            if (
                ready
                and automatic
                and cmd in ("RESUME", "PARK")
                and not (PANEL / "MANUAL").exists()
            ):
                stop = PANEL / "STOP"
                if stop.exists() and stop.stat().st_mtime_ns == marker:
                    stop.rename(PANEL / cmd)
        if (PANEL / "STOP").exists():
            continue
        if not ready or stopped():
            clear_actions()
            latch()
            continue
        if (PANEL / "PARK").exists() and allow_park:
            request = "PARK"
        if (PANEL / "RESUME").exists():
            request = "RESUME"
        if request is None:
            latch()
            continue
        (PANEL / "CAN_PARK").unlink(missing_ok=True)
        (PANEL / "CAN_RESUME").unlink(missing_ok=True)
        arm.latched = False
        arm.paused += time.monotonic() - started
        arm.resumed_at = arm.t = time.monotonic()
        label("Checked • " + request)
        if request == "PARK":
            raise ParkRequested
        return
