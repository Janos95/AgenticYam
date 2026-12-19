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
MAX_AGE = 4.0  # Oldest frame a command may answer, in s.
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
# Commands only update a target estimate. Every REPLAN s the arm replans toward the
# mean of the targets from frames in the last WINDOW s, over a path of at least SMOOTH s.
# LEAD extrapolates that mean along the targets' trend, as a fraction of their age.
REPLAN = 0.10
SMOOTH = float(os.getenv("YAM_SMOOTH", "1.0"))
WINDOW = float(os.getenv("YAM_WINDOW", "0.6"))
LEAD = float(os.getenv("YAM_LEAD", "0"))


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


def estimate(targets, now):
    frames = np.array([t for t, _ in targets])
    points = np.array([p for _, p in targets])
    recent = frames >= frames.max() - WINDOW
    t, pts = frames[recent], points[recent]
    aim = pts.mean(axis=0)
    if LEAD > 0 and len(t) >= 4 and np.ptp(t) > 0.2:
        slope = np.polyfit(t - t.mean(), pts, 1)[0]
        shift = slope * LEAD * (now - t.mean())
        aim = aim + shift * min(1.0, 0.1 / max(1e-9, np.linalg.norm(shift)))
    aim[0] = START[0]
    aim[2] = max(aim[2], FLOOR)
    return aim


def waypoints(cmd, observed):
    if not cmd or cmd[0] not in ("move", "delta"):
        raise ValueError("Expected move, delta, view or stop")
    if len(cmd) != 3:
        raise ValueError("Expected Y Z")
    yz = np.array(cmd[1:], float) / 1000
    if cmd[0] == "delta":
        yz += observed[1:]
    if not np.isfinite(yz).all():
        raise ValueError("Invalid waypoint")
    if yz[1] < FLOOR:
        raise ValueError(f"Below Z {FLOOR * 1000:.0f} mm")
    return np.r_[START[0], yz]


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
        pending = late = None
        splice = elapsed = 0.0
        views = {}  # Reply id -> (monotonic time, measured tip) for recent frames.
        targets = []  # (frame time, target) from every operator.
        planned = 0.0
        aim_mm = None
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
                targets = []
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
                    targets = []
                    planned = 0.0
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
            if first is None and time.monotonic() - views["initial"][0] > 0.5:
                # Operators take seconds to start, so keep their first frame fresh.
                self.report("initial", ["view"], done=False, time_s=0)
                views["initial"] = (time.monotonic(), p)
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
                self.log_row("plans", dict(t=time.monotonic(), aim_mm=aim_mm, error=late))
                pending = None
            if pending is None and targets and now - planned >= REPLAN:
                # Steer at a fixed rate toward the estimate from every operator's recent targets.
                aim = estimate(targets, time.monotonic())
                aim_mm = (aim * 1000).round(1).tolist()
                splice = elapsed + HANDOFF
                pending = self.pool.submit(checked_plan, chunk, splice, [aim], SMOOTH)
                planned = now
            if not channel.exists():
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
            view = views.get(msg["view"])
            error = target = None
            if (
                view is None
                or received - view[0] > MAX_AGE
                or msg["sent"] < allowed
                or not 0 <= received - msg["sent"] < 1
            ):
                error = "Frame too old, command ignored. Keep tracking."
            elif not isinstance(cmd, list) or not all(isinstance(w, str) for w in cmd):
                error = "Invalid command"
            elif not done and cmd != ["view"]:
                try:
                    # A target counts from the moment its frame was taken.
                    target = waypoints(cmd, view[1])
                    targets = [*targets[-30:], (view[0], target)]
                except ValueError as exc:
                    error = str(exc)
            # Reply at once with the newest frame. The target feeds the next plan.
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
            self.log_row(
                "timing",
                dict(
                    id=key,
                    op=msg.get("op"),
                    cmd=" ".join(map(str, cmd)),
                    sent=msg["sent"],
                    received=received,
                    replied=sent_at,
                    frame_age=None if view is None else received - view[0],
                    accepted=error is None and cmd != ["view"] and not done,
                    error=error,
                    target_mm=None if target is None else (target * 1000).round(1).tolist(),
                ),
            )
            idle = now
            if finished:
                self.live = None
                end(self.operators)
                label("Holding • Awaiting GO or PARK")
                print("Timed trial complete • Holding for GO or PARK", flush=True)

    def log_row(self, name, row):
        with (self.folder / f"{name}.jsonl").open("a") as log:
            print(json.dumps(row), file=log)
