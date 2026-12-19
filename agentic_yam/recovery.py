"""Deliberate re-entry after a controlled hold with live communications."""

import select
import sys
import time
from dataclasses import dataclass

import numpy as np

from . import gripper, motion
from .interlock import PANEL, label, latch, stopped

TRACKING_LIMIT = 0.105


class ParkRequested(Exception):
    pass


class TrackingFault(RuntimeError):
    """A servo target exceeded the tracking bound before dispatch."""

    def __init__(self, joint, error):
        self.joint = joint
        self.servo_error_deg = round(float(np.degrees(error)), 2)
        super().__init__(f"Tracking bound J{joint + 1}: {abs(self.servo_error_deg):.2f}°")


class GuidedRest(Exception):
    """Leave the interrupted task and disable on the confirmed support."""


@dataclass
class Recheck:
    good_since: float | None = None

    def update(self, t, healthy):
        if not healthy:
            self.good_since = None
        elif self.good_since is None:
            self.good_since = t
        return self.good_since is not None and t - self.good_since >= 2.0


def settled(arm, ref, first_p):
    """Fresh vision, little drift from the hold pose and low measured speed."""
    arm.camera.check()
    p, _ = arm.cell.pose(arm.q)
    return (
        np.max(abs(arm.q - ref)) < 0.025
        and np.max(abs(p - first_p)) < 0.006
        and np.max(abs(arm.vel)) < 0.13
    )


def clear_actions():
    for name in [
        "CAN_PARK",
        "CAN_RESUME",
        "RESUME",
        "PARK",
        "CAN_GUIDE",
        "GUIDE",
        "CAN_DISABLE",
        "DISABLE",
    ]:
        (PANEL / name).unlink(missing_ok=True)


def hold(arm, reason, can_resume):
    # No hand-off to a background controller. Continue holding with fresh feedback.
    arm.latched = True
    started = time.monotonic()
    ref = arm.q.copy()
    # A tracking fault unwinds the task. Only the measured pose can be held.
    if isinstance(reason, TrackingFault):
        can_resume, can_guide = False, True
        reason = str(reason)
    else:
        can_guide = can_resume
    target = arm.last_target.copy() if can_resume else ref.copy()
    clear_actions()
    latch()
    marker = (PANEL / "STOP").stat().st_mtime_ns
    automatic = can_resume and reason.startswith("Timing") and not (PANEL / "MANUAL").exists()
    label("Holding • Rechecking")
    print("STOP:", reason, "holding, rechecking", flush=True)
    from .supervised import check_support

    gate = Recheck()
    motor_gate = Recheck()
    guiding = guided = False
    ready = False
    last = started
    transfer = arm.transfer
    jaw_ref = transfer.hand if transfer else None
    first_p = arm.cell.pose(ref)[0]
    fresh = 0
    guide = PANEL / "GUIDE"
    while True:
        if guiding:
            arm.tick(arm.q, guiding=guide.exists())
        else:
            arm.tick(target)
        ok = can_guide and arm.healthy
        if arm.hand_on:
            if jaw_ref is None:
                can_resume = can_guide = False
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
        # Include the gripper feedback in the cycle time before offering Guide.
        now = time.monotonic()
        ok = ok and now - last < 0.05
        last = now
        try:
            pulse = float((PANEL / "heartbeat").read_text())
            ok = ok and not arm.late and 0 <= time.monotonic() - pulse < 0.2
        except (OSError, ValueError):
            ok = False

        # Check the measured joint bounds before offering Guide as well as during it.
        ok = ok and np.all(abs(arm.q - np.clip(arm.q, *arm.cell.limits.T)) <= 0.002)
        # The STOP latch stays in place throughout hand guiding. A second STOP,
        # stale heartbeat or unhealthy cycle captures a new hold at the measured pose.
        if guiding:
            if (
                ok
                and guide.exists()
                and (PANEL / "STOP").exists()
                and (PANEL / "STOP").stat().st_mtime_ns == marker
                and np.max(abs(arm.vel)) < 0.5
            ):
                continue
            clear_actions()
            latch()
            guiding = False
            ref = target = arm.q.copy()
            first_p = arm.cell.pose(ref)[0]
            motor_gate = Recheck()
            label("Holding • Guided pose")
            continue

        stable = motor_gate.update(now, ok and np.max(abs(arm.vel)) < 0.13)
        if guide.exists():
            if stable and (PANEL / "STOP").exists():
                marker = (PANEL / "STOP").stat().st_mtime_ns
                guided = guiding = True
                automatic = False
                for name in ("CAN_GUIDE", "CAN_PARK", "CAN_RESUME", "CAN_DISABLE", "DISABLE"):
                    (PANEL / name).unlink(missing_ok=True)
                label("Hand Guide")
                continue
            guide.unlink(missing_ok=True)
        supported = False
        if guided and stable:
            try:
                check_support(arm.cell, arm.q)
                supported = True
            except RuntimeError:
                pass
        if (PANEL / "DISABLE").exists():
            (PANEL / "DISABLE").unlink(missing_ok=True)
            if supported and (PANEL / "STOP").exists():
                raise GuidedRest
        try:
            ok = settled(arm, ref, first_p) and ok
        except RuntimeError:
            automatic = False
            ok = False
        was_ready = ready
        ready = gate.update(now, can_resume and ok and not guided)
        if ready and now - fresh > 0.5:
            (PANEL / "held.jpg").write_bytes(arm.camera.latest)
            fresh = now
        if ready and not was_ready:
            print(
                "RECHECK OK. Inspect .local/panel/held.jpg. Use panel or timing recovery console.",
                flush=True,
            )
        allow_park = transfer is not None and transfer.reversible
        for name, permit in [
            ("CAN_PARK", ready and allow_park),
            ("CAN_RESUME", ready),
            ("CAN_GUIDE", stable),
            ("CAN_DISABLE", supported),
        ]:
            f = PANEL / name
            if permit and not f.exists():
                f.touch()
            if not permit and f.exists():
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
        # Keep PARK/RESUME until the panel observes a console acknowledgement.
        for name in ("CAN_PARK", "CAN_RESUME", "CAN_GUIDE", "CAN_DISABLE"):
            (PANEL / name).unlink(missing_ok=True)
        arm.latched = False
        arm.paused += time.monotonic() - started
        arm.resumed_at = arm.t = time.monotonic()
        label("Checked • " + request)
        if request == "PARK":
            raise ParkRequested
        return
