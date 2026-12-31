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

from .camera import TOOLS
from .gateway import decode, route, rpy_degrees, way_home
from .interlock import label, stopped
from .motion import OPEN, PINCH, Motion
from .path import REST
from .recovery import HomeRequested


def new_workspace(parent=TOOLS):
    """Fresh tool directory for each worker, without prior observations."""
    return Path(tempfile.mkdtemp(prefix="live-", dir=parent))


def operator_cli(model):
    """Claude models run in Claude Code, everything else in Codex. See tools/operator.sh."""
    return "claude" if model.startswith("claude") else "codex"


def prepare_operator(workspace, folder, task, model):
    """Prepare one launch outside the servo loop, gated on the first observation."""
    if not shutil.which(operator_cli(model)):
        raise RuntimeError(f"{operator_cli(model)} CLI not found")
    repo = TOOLS.parent
    shutil.copyfile(repo / "plans/operator.txt", folder / "operator.txt")
    ready = threading.Event()
    ready.finished = threading.Event()  # The operator has exited, with or without going home.

    def launch():
        ready.wait()
        if stopped():
            return
        with (folder / "model.txt").open("w") as out, (folder / "model.log").open("w") as log:
            result = subprocess.run(
                [repo / "tools/operator.sh", workspace, task, model],
                stdin=subprocess.DEVNULL,
                stdout=out,
                stderr=log,
            )
            if result.returncode:
                print(f"{model} exited {result.returncode}. Check {folder}/model.log", flush=True)
        ready.finished.set()

    threading.Thread(target=launch, daemon=True).start()
    return ready


class Live(Motion):
    def __init__(self, arm, cam, folder, pool, workspace, rest=REST, minutes=15):
        super().__init__(arm, cam, folder, rest)
        self.pool = pool
        self.workspace = workspace
        self.minutes = minutes  # For a model, from its first image, not counting pauses.
        self.seq = 0

    def save(self):
        super().save()
        with suppress(OSError):
            shutil.copyfile(self.workspace / "mcp.jsonl", self.folder / "mcp.jsonl")
        for image in self.workspace.glob("scene-*.jpg"):
            shutil.copyfile(image, self.folder / image.name)

    def plan(self, solve, *args):
        work = self.pool.submit(solve, self.nominal, *args)
        while not work.done():
            self.tick(self.nominal)
        return work.result()

    def drive(self, steps):
        for s in steps:
            self.follow(s)

    def hand_is_open(self):
        return (
            self.demand == OPEN and self.hand is not None and abs(self.hand.position - OPEN) <= 0.23
        )

    def move_request(self, cmd):
        target = decode(cmd, *self.arm.cell.pose(self.arm.q))
        op = cmd[0]
        if op == "home":
            return self.plan(way_home, self.rest)
        if op == "roll":
            self.drive(self.plan(route, [], False, target))
        elif op == "close":
            if self.demand != OPEN:
                raise ValueError("Already closed")
            self.demand = PINCH
            self.wait(3.75)
            if self.hand.position >= 0.916:
                self.demand = min(self.hand.position, 0.942)
        elif op == "open":
            self.open_jaws()
            if not self.hand_is_open():
                raise ValueError(f"Jaws did not open fully, at {self.hand.position:.2f} rad")
        elif target is not None:
            self.drive(self.plan(route, [target]))
        return None

    def open_jaws(self):
        self.demand = OPEN
        self.wait(2.9)

    def go_home(self, steps=None):
        """Open, back out and fold. Without steps, plan them from wherever the arm was heading."""
        self.returning = True
        if steps is None:
            self.nominal = self.cursor.copy()
            steps = self.plan(way_home, self.rest)
        if self.hand is not None and not self.hand_is_open():
            label("Opening before going home")
            self.open_jaws()
        label("Returning to rest")
        for s in steps:
            if s.name == "back":
                self.end_hand()
            self.follow(s)

    def report(self, key, cmd, error=None):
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
        )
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
        label(f"Model • Observing • {self.arm.hottest:.0f} °C")

    def handle(self, packet):
        try:
            msg = json.loads(packet)
            key = uuid.UUID(hex=msg["id"]).hex
        except (KeyError, TypeError, ValueError, AttributeError):
            return  # No usable reply address.
        cmd, sent = msg.get("cmd"), msg.get("sent")
        if not isinstance(cmd, list) or not cmd or not all(isinstance(x, str) for x in cmd):
            return self.report(key, [], "Invalid command")
        now = time.monotonic()
        if not isinstance(sent, (int, float)) or sent > now:
            return self.report(key, cmd, "Not executed: invalid send time")
        if sent < self.arm.resumed_at:
            return self.report(key, cmd, "Not executed: the arm was paused")
        if msg.get("view") != self.view_id:
            return self.report(key, cmd, "Not executed: based on an older image")
        if sent <= now - 3:
            return self.report(key, cmd, "Not executed: the command arrived too late")
        error = None
        try:
            home_steps = self.move_request(cmd)
        except ValueError as exc:
            print("Rejected:", exc, flush=True)
            home_steps, error = None, str(exc) or "Invalid request"
        self.report(key, cmd, error)
        return home_steps

    def run(self, steps, operator_ready=None):
        try:
            self.drive(steps)
            self.start_hand()
            home_steps = self.serve(operator_ready)
        except HomeRequested:
            self.ended("Back to home pressed")
            home_steps = None
        self.go_home(home_steps)

    def ended(self, how):
        """Why the run ended, kept with the recording. It says nothing about the task itself."""
        print("Run ended:", how, flush=True)
        (self.folder / "ended.txt").write_text(how + "\n")

    def serve(self, operator_ready):
        """Carry out the model's requests until it asks for home. Returns the way there."""
        ready = self.workspace / "ready"
        channel = self.workspace / "next"
        channel.unlink(missing_ok=True)
        try:
            self.report("initial", ["view"])
            if operator_ready is not None:
                operator_ready.set()
            print("AGENT INTERFACE READY", self.workspace, flush=True)
            until = self.clock() + 60 * self.minutes
            while True:
                self.tick(self.nominal)
                if operator_ready is not None and self.clock() > until:
                    self.ended(f"Timed out after {self.minutes:g} minutes")
                    return self.plan(way_home, self.rest)
                if not channel.exists():
                    if operator_ready is not None and operator_ready.finished.is_set():
                        self.ended("The model quit")
                        return self.plan(way_home, self.rest)
                    continue
                # Keep the single request slot occupied through publication of the reply.
                try:
                    if channel.stat().st_size > 1024:
                        continue
                    home_steps = self.handle(channel.read_bytes())
                finally:
                    channel.unlink(missing_ok=True)
                if home_steps:
                    self.ended("The model asked for home")
                    return home_steps
        finally:
            ready.unlink(missing_ok=True)
