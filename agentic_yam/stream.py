"""Supervised, fixed-depth waypoint streaming. No visual target estimation."""

import json
import select
import sys
import threading
import time
import uuid

import numpy as np

from .cell import Cell
from .gateway import START
from .interlock import PANEL, label, latch, stopped
from .live import Live
from .recovery import ParkRequested
from .sim import ROOT, launch
from .tracking import hold, plan

HANDOFF = 0.20
TRIAL = 30.0
CONSOLE = PANEL / "console"  # GO or PARK, written by anyone who can start the run.


def console_words():
    words = []
    if sys.stdin.isatty() and select.select([sys.stdin], [], [], 0)[0]:
        words.append(sys.stdin.readline().strip())
    taken = CONSOLE.with_suffix(".taken")
    try:
        CONSOLE.replace(taken)
    except FileNotFoundError:
        return words
    return words + taken.read_text().split()


def end(proc):
    if proc is not None and proc.poll() is None:
        proc.terminate()


def waypoints(cmd, observed):
    if not cmd or cmd[0] not in ("move", "delta", "path"):
        raise ValueError("Expected move, delta, path, view or stop")
    if len(cmd) != (5 if cmd[0] == "path" else 3):
        raise ValueError("Expected Y Z per waypoint")
    yz = np.array(cmd[1:], float).reshape(-1, 2) / 1000
    if cmd[0] == "delta":
        yz += observed[1:]
    if not np.isfinite(yz).all() or np.max(abs(yz - START[1:])) > 0.045001:
        raise ValueError("Outside Y 29–119, Z 202–292 mm")
    return [np.r_[START[0], p] for p in yz]


def checked_plan(previous, splice, points):
    cell = Cell()
    p = cell.pose(previous.state(splice)[0])[0]
    for dest in points:
        if np.linalg.norm(dest - p) > 0.040001:
            raise ValueError("40 mm maximum from planned handoff or prior waypoint")
        p = dest
    # The normal-speed curve passes the physical controller's full path check.
    chunk = plan(cell, previous, splice, points, pace=1, minimum=1.8)
    for q in chunk.curve(np.linspace(0, chunk.seconds, 2 + int(chunk.seconds * 100))):
        tip, _ = cell.pose(q)
        if not np.all(abs(tip - START) <= [0.003, 0.05, 0.05]):
            raise ValueError("Path leaves the motion plane")
    return chunk


class Stream(Live):
    def run(self, steps, task):
        self.drive(steps)
        self.start_hand()
        self.reversible = True
        self.sol = None
        CONSOLE.unlink(missing_ok=True)
        try:
            self.session(task)
        except ParkRequested:
            self.nominal = self.cursor.copy()
        finally:
            end(self.sol)
            (self.workspace / "ready").unlink(missing_ok=True)
        self.reversible = False
        self.park(self.paths([START], rest=True))

    def session(self, task):
        channel = self.workspace / "next"
        allowed = self.arm.resumed_at
        chunk = hold(self.nominal)
        started = None
        finished = False
        requested_park = False
        attempt = 0
        last = self.clock()
        pending = None
        idle = last
        elapsed = 0.0
        print("UNPARKED • Holding for GO or PARK", self.workspace, flush=True)
        label("Holding • Awaiting GO")

        def start_operator(n, resumed_at):
            # Reread the prompt on every GO so edits apply to the next attempt.
            prompt = (ROOT / "plans/stream.txt").read_text().rstrip() + "\n\n" + task + "\n"
            (self.folder / f"operator-{n}.txt").write_text(prompt)
            if not stopped() and self.arm.resumed_at == resumed_at:
                self.sol = launch(
                    self.folder, "low", prompt, workspace=self.workspace, name=f"sol-{n}"
                )

        while True:
            now = self.clock()
            elapsed += min(0.009, max(0, now - last))
            last = now
            self.nominal = chunk.state(elapsed)[0]
            self.tick(self.nominal)
            if self.arm.resumed_at != allowed:
                # A stop invalidates the attempt, its request and the remaining path.
                end(self.sol)
                self.nominal = self.cursor.copy()
                chunk = hold(self.nominal)
                allowed = self.arm.resumed_at
                pending = None
                started = None
                finished = requested_park
                (self.workspace / "ready").unlink(missing_ok=True)
                last = idle = self.clock()
                status = (
                    "Holding for PARK" if finished else "Attempt cancelled • Holding • Awaiting GO"
                )
                label(status)
                print(status, flush=True)
                continue
            p = self.arm.cell.pose(self.arm.q)[0]
            if not np.all(abs(p - START) <= [0.023, 0.070, 0.070]):
                self.arm.freeze("Measured position outside streaming bounds")
            for word in console_words():
                if word == "PARK":
                    requested_park = finished = True
                    pending = None
                    end(self.sol)
                elif (
                    word == "GO"
                    and (started is None or finished)
                    and not requested_park
                    and not stopped()
                ):
                    # A new attempt replaces any operator left from the last timed trial.
                    end(self.sol)
                    channel.unlink(missing_ok=True)
                    self.cam.check()
                    self.report("initial", ["view"], done=False, time_s=0)
                    observed = p
                    started = idle = now
                    finished = False
                    attempt += 1
                    threading.Thread(
                        target=start_operator, args=(attempt, allowed), daemon=True
                    ).start()
                    print(f"GO {attempt} • Sol 6.2 Ultrafast", flush=True)
            if requested_park and elapsed >= chunk.start + chunk.seconds:
                return
            if now - idle > 100:
                self.arm.freeze("Idle timeout")
                continue
            if started is None or finished:
                continue
            if pending is None and channel.exists():
                if channel.stat().st_size > 1024:
                    self.arm.freeze("Invalid command packet")
                    continue
                msg = json.loads(channel.read_bytes())
                key = uuid.UUID(hex=msg["id"]).hex
                cmd = msg["cmd"]
                error = None
                splice = elapsed + HANDOFF
                done = now - started >= TRIAL
                stale = (
                    msg["view"] != self.view_id
                    or msg["sent"] < allowed
                    or not 0 <= time.monotonic() - msg["sent"] < 1
                )
                if cmd == ["stop"]:
                    latch()
                    continue
                if stale:
                    error = "Stale command"
                elif not isinstance(cmd, list) or not all(isinstance(w, str) for w in cmd):
                    error = "Invalid command"
                elif not done and cmd != ["view"]:
                    try:
                        points = waypoints(cmd, observed)
                        pending = self.pool.submit(checked_plan, chunk, splice, points)
                    except ValueError as exc:
                        error = str(exc)
            elif pending is None:
                continue
            if pending is not None:
                if elapsed < splice:
                    continue
                if not pending.done() or elapsed - splice > 0.010 or now - started >= TRIAL:
                    pending.cancel()
                    error = "Missed handoff"
                else:
                    try:
                        chunk = pending.result()
                    except ValueError as exc:
                        error = str(exc)
                pending = None
            channel.unlink(missing_ok=True)
            self.cam.check()
            finished = now - started >= TRIAL
            self.report(key, cmd, error, done=finished, time_s=round(now - started, 3))
            observed = p
            idle = now
            if finished:
                label("Holding • Awaiting GO or PARK")
                print("Timed trial complete • Holding for GO or PARK", flush=True)
