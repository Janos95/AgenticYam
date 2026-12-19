"""Supervised, fixed-depth waypoint streaming. Parallel operators sample frames while the arm moves."""

import json
import os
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

HANDOFF = 0.10  # Planning takes about 30 ms, so commands can land at up to 10 Hz.
TRIAL = 30.0  # Seconds from the first command.
MAX_AGE = 3.0  # Oldest frame a command may answer, in s.
# Streaming speed caps, joint rad/s and tip m/s. The servo adds velocity feedforward
# and its 1.25 rad/s measured-speed guard stays in force.
SPEEDS = (0.8, 0.15)
FLOOR = 0.150  # Lowest fingertip height in m, above the bench.
SEGMENT = 0.020  # Subdivide long moves so the path stays in the depth plane.
CONSOLE = PANEL / "console"  # GO or PARK, written by anyone who can start the run.
# Parallel operators, started STAGGER s apart. Astra on the normal tier takes about
# 1.7 s per step, so 16 give about 10 Hz at the lowest plan usage per command.
OPERATORS = int(os.getenv("YAM_OPERATORS", "16"))
MODEL = os.getenv("YAM_MODEL", "gpt-6.3-astra")
TIER = os.getenv("YAM_TIER", "default")  # default, fast or ultrafast (Sol only).
STAGGER = 0.1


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


def end(procs):
    for proc in procs:
        if proc.poll() is None:
            proc.terminate()


def smoothing(arrivals):
    """Stretch each path to about the gap between commands, so motion blends instead of darting."""
    gaps = np.diff(arrivals)
    return float(np.clip(np.median(gaps), 0.25, 1.5)) if len(gaps) >= 2 else 0.25


def waypoints(cmd, observed):
    if not cmd or cmd[0] not in ("move", "delta", "path"):
        raise ValueError("Expected move, delta, path, view or stop")
    if len(cmd) != (5 if cmd[0] == "path" else 3):
        raise ValueError("Expected Y Z per waypoint")
    yz = np.array(cmd[1:], float).reshape(-1, 2) / 1000
    if cmd[0] == "delta":
        yz += observed[1:]
    if not np.isfinite(yz).all():
        raise ValueError("Invalid waypoint")
    if np.min(yz[:, 1]) < FLOOR:
        raise ValueError(f"Below Z {FLOOR * 1000:.0f} mm")
    return [np.r_[START[0], p] for p in yz]


def checked_plan(previous, splice, points, minimum=0.25):
    cell = Cell()
    p = cell.pose(previous.state(splice)[0])[0]
    dense = []
    for dest in points:
        n = max(1, int(np.ceil(np.linalg.norm(dest - p) / SEGMENT)))
        dense += [p + (dest - p) * (k / n) for k in range(1, n + 1)]
        p = dest
    # The curve passes the physical controller's full path check at streaming speed.
    chunk = plan(cell, previous, splice, dense, minimum=minimum, speeds=SPEEDS, leg_floor=0.0)
    for q in chunk.curve(np.linspace(0, chunk.seconds, 2 + int(chunk.seconds * 100))):
        tip, _ = cell.pose(q)
        if abs(tip[0] - START[0]) > 0.003 or tip[2] < FLOOR - 0.003:
            raise ValueError("Path leaves the depth plane or goes below the floor")
    return chunk


class Stream(Live):
    def run(self, steps, task):
        self.drive(steps)
        self.start_hand()
        self.reversible = True
        self.operators = []
        self.live = None  # Attempt whose operators should be kept running.
        CONSOLE.unlink(missing_ok=True)
        try:
            self.session(task)
        except ParkRequested:
            self.nominal = self.cursor.copy()
        finally:
            self.live = None
            end(self.operators)
            (self.workspace / "ready").unlink(missing_ok=True)
        self.reversible = False
        self.park(self.paths([START], rest=True))

    def session(self, task):
        channel = self.workspace / "next"
        allowed = self.arm.resumed_at
        chunk = hold(self.nominal)
        started = first = None
        finished = requested_park = False
        attempt = 0
        last = idle = self.clock()
        pending = late = timing = None
        splice = elapsed = 0.0
        views = {}  # Reply id -> (monotonic time, measured tip) for recent frames.
        newest = 0.0  # Time of the frame behind the last accepted command.
        arrivals = []  # Recent command arrival times.
        print("UNPARKED • Holding for GO or PARK", self.workspace, flush=True)
        label("Holding • Awaiting GO")
        (self.workspace / "image_size").write_text("640 360")

        def start_operators(n, resumed_at):
            # Reread the prompt on every GO so edits apply to the next attempt.
            prompt = (ROOT / "plans/stream.txt").read_text().rstrip() + "\n\n" + task + "\n"
            (self.folder / f"operator-{n}.txt").write_text(prompt)

            def active():
                return self.live == n and self.arm.resumed_at == resumed_at and not stopped()

            def start(k):
                return launch(
                    self.folder,
                    "low",
                    prompt,
                    workspace=self.workspace,
                    name=f"sol-{n}-{k}",
                    model=MODEL,
                    tier=TIER,
                )

            for k in range(OPERATORS):
                if not active():
                    return
                self.operators.append(start(k + 1))
                time.sleep(STAGGER)
            # Replace operators that quit early, for example after declining to move.
            k = OPERATORS
            while active() and k < 3 * OPERATORS:
                time.sleep(0.5)
                for i, proc in enumerate(self.operators):
                    if proc.poll() is not None and active():
                        k += 1
                        self.operators[i] = start(k)
                        print(f"Operator {i + 1} exited, relaunched as sol-{n}-{k}", flush=True)

        while True:
            now = self.clock()
            dt = max(0, now - last)
            step = min(0.009, dt)
            elapsed += step
            last = now
            self.nominal, velocity, _ = chunk.state(elapsed)
            # Trajectory time runs slow after a late cycle, so scale the feedforward to match.
            self.tick(self.nominal, velocity=velocity * (step / dt if dt > 0 else 0.0))
            if self.arm.resumed_at != allowed:
                # A stop invalidates the attempt, its requests and the remaining path.
                self.live = None
                end(self.operators)
                self.nominal = self.cursor.copy()
                chunk = hold(self.nominal)
                allowed = self.arm.resumed_at
                pending = late = None
                started = first = None
                finished = requested_park
                views.clear()
                (self.workspace / "ready").unlink(missing_ok=True)
                last = idle = self.clock()
                status = (
                    "Holding for PARK" if finished else "Attempt cancelled • Holding • Awaiting GO"
                )
                label(status)
                print(status, flush=True)
                continue
            p = self.arm.cell.pose(self.arm.q)[0]
            if abs(p[0] - START[0]) > 0.023 or p[2] < FLOOR - 0.010:
                self.arm.freeze("Measured position outside the depth plane or below the floor")
            for word in console_words():
                if word == "PARK":
                    requested_park = finished = True
                    pending = None
                    self.live = None
                    end(self.operators)
                elif (
                    word == "GO"
                    and (started is None or finished)
                    and not requested_park
                    and not stopped()
                ):
                    # A new attempt replaces any operators left from the last timed trial.
                    self.live = None
                    end(self.operators)
                    self.operators = []
                    channel.unlink(missing_ok=True)
                    self.cam.check()
                    self.report("initial", ["view"], done=False, time_s=0)
                    views = {"initial": (time.monotonic(), p)}
                    newest = 0.0
                    arrivals = []
                    started = idle = now
                    first = None
                    finished = False
                    attempt += 1
                    self.live = attempt
                    threading.Thread(
                        target=start_operators, args=(attempt, allowed), daemon=True
                    ).start()
                    print(f"GO {attempt} • {OPERATORS} × {MODEL} {TIER}", flush=True)
            if requested_park and elapsed >= chunk.start + chunk.seconds:
                return
            if now - idle > 100:
                self.arm.freeze("Idle timeout")
                continue
            if started is None or finished:
                continue
            if pending is not None and elapsed >= splice:
                # Splice the planned path in, or record why it was dropped.
                if not pending.done() or elapsed - splice > 0.010:
                    pending.cancel()
                    late = "Missed handoff"
                else:
                    try:
                        chunk = pending.result()
                    except ValueError as exc:
                        late = str(exc)
                timing.update(applied=late is None, error=late, spliced=time.monotonic())
                self.log_timing(timing)
                pending = None
            if pending is not None or not channel.exists():
                continue
            if channel.stat().st_size > 1024:
                self.arm.freeze("Invalid command packet")
                continue
            msg = json.loads(channel.read_bytes())
            channel.unlink(missing_ok=True)
            key = uuid.UUID(hex=msg["id"]).hex
            cmd = msg["cmd"]
            if cmd == ["stop"]:
                latch()
                continue
            received = time.monotonic()
            first = now if first is None else first
            done = now - first >= TRIAL
            arrivals = [*arrivals[-8:], received]
            view = views.get(msg["view"])
            timing = dict(
                id=key,
                cmd=" ".join(map(str, cmd)),
                sent=msg["sent"],
                received=received,
                frame_age=None if view is None else received - view[0],
            )
            error = None
            if (
                view is None
                or received - view[0] > MAX_AGE
                or msg["sent"] < allowed
                or not 0 <= received - msg["sent"] < 1
            ):
                error = "Stale command"
            elif view[0] < newest:
                error = "A newer frame already set the path"
            elif not isinstance(cmd, list) or not all(isinstance(w, str) for w in cmd):
                error = "Invalid command"
            elif not done and cmd != ["view"]:
                try:
                    points = waypoints(cmd, view[1])
                    splice = elapsed + HANDOFF
                    pending = self.pool.submit(
                        checked_plan, chunk, splice, points, smoothing(arrivals)
                    )
                    newest = view[0]
                except ValueError as exc:
                    error = str(exc)
            # Reply at once with the newest frame. The move lands in the background.
            self.cam.check()
            finished = done
            previous, late = late, None
            self.report(
                key,
                cmd,
                error,
                done=finished,
                time_s=round(now - first, 3),
                previous_error=previous,
            )
            sent_at = time.monotonic()
            views = {k: v for k, v in views.items() if sent_at - v[0] <= MAX_AGE}
            views[key] = (sent_at, p)
            timing["replied"] = sent_at
            if pending is None:
                timing.update(applied=False, error=error)
                self.log_timing(timing)
            idle = now
            if finished:
                self.live = None
                end(self.operators)
                label("Holding • Awaiting GO or PARK")
                print("Timed trial complete • Holding for GO or PARK", flush=True)

    def log_timing(self, row):
        with (self.folder / "timing.jsonl").open("a") as log:
            print(json.dumps(row), file=log)
