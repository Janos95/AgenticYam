"""Deliberate re-entry after a controlled hold with live communications."""

import time
from dataclasses import dataclass

import numpy as np

from . import gripper, motion
from .interlock import PANEL, label, latch, stopped


class HomeRequested(Exception):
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
    for name in ["CAN_HOME", "CAN_RESUME", "RESUME", "HOME"]:
        (PANEL / name).unlink(missing_ok=True)


def hold(arm, reason, resume=True):
    """Hold until the panel asks to resume or go home. The model's pending call waits meanwhile."""
    paused = arm.transfer.workspace / "paused" if arm.transfer else None
    if paused:
        paused.touch()
    try:
        _hold(arm, reason, resume)
    finally:
        if paused:
            paused.unlink(missing_ok=True)


def _hold(arm, reason, resume):
    # No hand-off to a background controller. Continue holding with fresh feedback.
    arm.latched = True
    started = time.monotonic()
    target = arm.last_target.copy()
    clear_actions()
    latch()
    label("Holding • Rechecking")
    print("STOP:", reason, "holding, rechecking", flush=True)
    gate = Recheck()
    ready = False
    transfer = arm.transfer
    jaw_ref = transfer.hand if transfer else None
    fresh = 0
    while True:
        arm.tick(target)
        now = time.monotonic()
        if jaw_ref is not None:
            effort = float(np.clip(1.5 * (jaw_ref.position - transfer.hand.position), -0.2, 0.2))
            if (
                transfer.demand == motion.PINCH
                and jaw_ref.torque > 0.12
                and abs(jaw_ref.velocity) < 0.08
            ):
                effort = 0.20  # Keep gripping. Jaws caught in motion hold still instead.
            transfer.hand = arm.drive(gripper.ID, gripper.drive_frame(effort))
        # The buttons only wait for the arm to be still and the panel to be alive.
        try:
            pulse = float((PANEL / "heartbeat").read_text())
        except (OSError, ValueError):
            pulse = -1
        was_ready = ready
        ready = gate.update(
            now, np.max(abs(arm.vel)) < 0.13 and 0 <= time.monotonic() - pulse < 0.2
        )
        if ready and now - fresh > 0.5:
            (PANEL / "held.jpg").write_bytes(arm.camera.latest)
            fresh = now
            label(f"Holding • {arm.hottest:.0f} °C")
        if ready and not was_ready:
            print(
                "RECHECK OK. Inspect .local/panel/held.jpg. Then use the panel.",
                flush=True,
            )
        returning = transfer is not None and transfer.returning
        allow_home = transfer is not None
        for name, permit in [("CAN_HOME", allow_home), ("CAN_RESUME", resume)]:
            f = PANEL / name
            if ready and permit and not f.exists():
                f.touch()
            if not ready and f.exists():
                f.unlink()
        request = None
        if (PANEL / "STOP").exists():
            continue
        if not ready or stopped():
            clear_actions()
            latch()
            continue
        if (PANEL / "HOME").exists() and allow_home:
            request = "HOME"
        if (PANEL / "RESUME").exists() and resume:
            request = "RESUME"
        if request is None:
            latch()
            continue
        (PANEL / "CAN_HOME").unlink(missing_ok=True)
        (PANEL / "CAN_RESUME").unlink(missing_ok=True)
        arm.latched = False
        arm.paused += time.monotonic() - started
        arm.resumed_at = arm.t = time.monotonic()
        label("Checked • " + request)
        # Already on the way home: carry on.
        if request == "HOME" and not returning:
            raise HomeRequested
        return
