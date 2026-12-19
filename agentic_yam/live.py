"""Live tool loop. Only the supervisor owns USB. Plan in a separate process."""

import json
import os
import shutil
import subprocess
import tempfile
import threading
import time
import uuid
from contextlib import suppress
from pathlib import Path

import numpy as np

from .camera import TOOLS, CameraLost
from .gateway import START, decode, route, rpy_degrees
from .interlock import label, stopped
from .motion import OPEN, PINCH, Motion
from .recovery import TRACKING_LIMIT, ParkRequested, TrackingFault, settled


def new_workspace(parent=TOOLS):
    """Fresh tool directory for each worker, without prior observations."""
    return Path(tempfile.mkdtemp(prefix="live-", dir=parent))


def prepare_operator(workspace, folder, task):
    """Prepare one launch outside the servo loop, gated on the first observation."""
    if not shutil.which("codex"):
        raise RuntimeError("Codex CLI not found")
    repo = TOOLS.parent
    shutil.copyfile(repo / "plans/operator.txt", folder / "operator.txt")
    ready = threading.Event()

    def launch():
        ready.wait()
        if stopped():
            return
        with (folder / "astra.txt").open("w") as out, (folder / "astra.log").open("w") as log:
            result = subprocess.run(
                [repo / "tools/operator.sh", workspace, task],
                stdin=subprocess.DEVNULL,
                stdout=out,
                stderr=log,
            )
            if result.returncode:
                print(f"Operator exited {result.returncode}. Check {folder}/astra.log", flush=True)

    threading.Thread(target=launch, daemon=True).start()
    return ready


class Live(Motion):
    def __init__(self, arm, cam, folder, pool, workspace):
        super().__init__(arm, cam, folder)
        self.pool = pool
        self.workspace = workspace
        self.seq = 0
        self.last_move_interrupted = False

    def save(self):
        super().save()
        with suppress(OSError):
            shutil.copyfile(self.workspace / "mcp.jsonl", self.folder / "mcp.jsonl")

    def paths(self, points, rest=False, roll=None):
        work = self.pool.submit(route, self.nominal, points, rest, roll)
        while not work.done():
            self.tick(self.nominal)
        return work.result()

    def can_hold(self):
        a = self.arm
        return (
            a.healthy
            and not a.late
            and not a.latched
            and not stopped()
            and np.all(abs(a.q - np.clip(a.q, *a.cell.limits.T)) <= 0.002)
        )

    def drive(self, steps):
        try:
            for s in steps:
                self.follow(s)
        except TrackingFault as fault:
            # Only a first trim-induced crossing during an operator move can
            # return control to the agent. Unwind the whole path before holding.
            a = self.arm
            lag = self.cursor - a.q
            if (
                not self.reversible
                or self.last_move_interrupted
                or np.max(abs(lag)) > TRACKING_LIMIT
                or not self.can_hold()
            ):
                raise
            self.last_move_interrupted = True
            self.bias.fill(0)
            self.nominal = self.cursor = a.q.copy()
            first_p, _ = a.cell.pose(a.q)
            self.wait(0.5, adapt=False)
            # A checked frame is < 0.30 s old, so it postdates the interruption.
            try:
                if not self.can_hold() or not settled(a, self.nominal, first_p):
                    raise
            except CameraLost:
                raise fault
            self.nominal = self.cursor = a.q.copy()
            return dict(
                joint=f"J{fault.joint + 1}",
                path_error_deg=round(float(np.degrees(lag[fault.joint])), 2),
                servo_error_deg=fault.servo_error_deg,
            )
        self.last_move_interrupted = False

    def hand_is_open(self):
        return (
            self.demand == OPEN and self.hand is not None and abs(self.hand.position - OPEN) <= 0.23
        )

    def move_request(self, cmd):
        target = decode(cmd, *self.arm.cell.pose(self.arm.q))
        op = cmd[0]
        if op == "park":
            if not self.reversible or self.hand is None:
                raise ValueError("Park unavailable")
            return self.paths([START], rest=True), None
        if op == "roll":
            return None, self.drive(self.paths([], roll=target))
        elif op == "close":
            if self.demand != OPEN:
                raise ValueError("Already closed")
            self.reversible = False
            self.demand = PINCH
            self.wait(3.75)
            if self.hand.position >= 0.916:
                self.demand = min(self.hand.position, 0.942)
            self.reversible = True
        elif op == "open":
            self.open_jaws()
        elif target is not None:
            return None, self.drive(self.paths(target if op == "path" else [target]))
        return None, None

    def open_jaws(self):
        self.reversible = False
        self.demand = OPEN
        self.wait(2.9)
        if self.hand is None or not abs(self.hand.position - OPEN) <= 0.23:
            self.arm.freeze("Opening obstruction")
            raise RuntimeError("Opening obstruction")
        self.reversible = True

    def park(self, steps):
        # Only an explicit park reaches here, after the whole return path passed validation.
        if not self.hand_is_open():
            label("Opening before park")
            self.open_jaws()
        self.reversible = False
        label("Returning to rest")
        for s in steps:
            if s.name == "back":
                self.end_hand()
            self.follow(s)

    def report(self, key, cmd, error=None, tracking=None, **extra):
        self.seq += 1
        name = f"action-{self.seq:03}"
        p, R = self.record(name)
        roll, pitch, yaw = rpy_degrees(R).round(2).tolist()
        data = dict(
            n=self.seq,
            action=cmd,
            tip_mm=(p * 1000).round(2).tolist(),
            q_deg=np.degrees(self.arm.q).round(2).tolist(),
            roll_deg=roll,
            pitch_deg=pitch,
            yaw_deg=yaw,
            jaw_rad=round(self.hand.position, 4) if self.hand else None,
            error=error,
            image=key + "-view.jpg",
            **extra,
        )
        if tracking:
            data["tracking"] = tracking
            data["error"] = f"Move interrupted at {tracking['joint']}. Remaining motion cancelled."
        if self.arm.clamped_deg:
            data["clamped_deg"] = self.arm.clamped_deg.copy()
            self.arm.clamped_deg.clear()
        if key == "initial":
            data["joint_limits_deg"] = np.degrees(self.arm.cell.limits).round(2).tolist()
        # Each immutable reply names its own frame, even if a later request arrives.
        self.view_id = key
        result = json.dumps(data).encode()
        for dest, contents in (
            (data["image"], (self.folder / (name + ".jpg")).read_bytes()),
            (key + ".json", result),
            ("ready", self.view_id.encode()),
        ):
            tmp = self.workspace / "report.tmp"
            tmp.write_bytes(contents)
            os.replace(tmp, self.workspace / dest)
        (self.folder / (name + "-result.json")).write_bytes(result)
        label("Observing")

    def handle(self, packet):
        try:
            msg = json.loads(packet)
            key = uuid.UUID(hex=msg["id"]).hex
        except (KeyError, TypeError, ValueError, AttributeError):
            return  # No usable reply address.
        self.arm.clamped_deg.clear()
        cmd, sent = msg.get("cmd"), msg.get("sent")
        if not isinstance(cmd, list) or not cmd or not all(isinstance(x, str) for x in cmd):
            return self.report(key, [], "Invalid command")
        now = time.monotonic()
        if (
            msg.get("view") != self.view_id
            or not isinstance(sent, (int, float))
            or sent < self.arm.resumed_at
            or not now - 3 < sent <= now
        ):
            return self.report(key, cmd, "Stale command")
        error = tracking = None
        try:
            park_steps, tracking = self.move_request(cmd)
        except ValueError as exc:
            print("Rejected:", exc, flush=True)
            park_steps, error = None, str(exc) or "Invalid request"
        self.report(key, cmd, error, tracking)
        self.idle_since = self.clock()
        return park_steps

    def run(self, steps, operator_ready=None):
        self.reversible = False
        self.drive(steps)
        self.start_hand()
        self.reversible = True
        ready = self.workspace / "ready"
        channel = self.workspace / "next"
        channel.unlink(missing_ok=True)
        try:
            self.report("initial", ["view"])
            if operator_ready is not None:
                operator_ready.set()
            print("AGENT INTERFACE READY", self.workspace, flush=True)
            self.idle_since = self.clock()
            while True:
                if self.clock() - self.idle_since >= 100:
                    # There is no map that would authorize a blind return on timeout.
                    self.arm.freeze("Idle timeout")
                    self.idle_since = self.clock()
                self.tick(self.nominal)
                if not channel.exists():
                    continue
                # Keep the single request slot occupied through publication of the reply.
                try:
                    if channel.stat().st_size > 1024:
                        continue
                    park_steps = self.handle(channel.read_bytes())
                finally:
                    channel.unlink(missing_ok=True)
                if park_steps:
                    break
        except ParkRequested:
            self.nominal = self.cursor.copy()
            self.reversible = False
            park_steps = self.paths([START], rest=True)
        finally:
            ready.unlink(missing_ok=True)
        self.park(park_steps)
