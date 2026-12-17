"""Live tool loop. Only the supervisor owns USB. Plan in a separate process."""

import json
import os
import time
import uuid

import numpy as np

from .gateway import DROP, ROOT, decode, retreat, route
from .interlock import label
from .pickup import OPEN, PINCH, Transfer
from .recovery import ParkRequested


class Live(Transfer):
    def __init__(self, arm, cam, folder, pool):
        super().__init__(arm, cam, folder)
        self.pool = pool
        self.loaded = False
        self.anchor = None
        self.trial_done = False
        self.clear = False
        self.seq = 0
        self.reversible = True
        self.location = None
        self.session = uuid.uuid4().hex

    def position(self):
        return self.arm.cell.pose(self.arm.q)[0]

    def paths(self, points, rest=False, slow=False):
        work = self.pool.submit(route, self.nominal, points, rest, slow)
        while not work.done():
            self.tick(self.nominal)
        return work.result()

    def drive(self, steps):
        for s in steps:
            self.location = s.name
            self.follow(s)
        self.location = None

    def jaws(self, close):
        if close:
            p = self.position()
            _, R = self.arm.cell.pose(self.arm.q)
            if not (
                -0.471 < p[0] < -0.421
                and 0.047 < p[1] < 0.10
                and 0.202 < p[2] < 0.235
                and abs(R[2, 2]) < 0.045
            ):
                raise ValueError("Not in checked pinch volume")
            if self.loaded or self.demand != OPEN:
                raise ValueError("Open after miss before another close")
            self.demand = PINCH
            self.wait(3.75)
            self.loaded = 0.28 < self.hand.position < 0.916
            if not self.loaded:
                self.demand = min(self.hand.position, 0.942)
            self.trial_done = False
            self.clear = False
            self.anchor = self.position()
        else:
            self.demand = OPEN
            self.wait(2.9)
            if abs(self.hand.position - OPEN) > 0.23:
                self.arm.freeze("Opening obstruction")
            self.loaded = False
            self.anchor = None
            self.trial_done = self.clear = False

    def move_request(self, cmd):
        p = self.position()
        target = decode(cmd, p, self.loaded, self.anchor, self.trial_done, self.clear)
        op = cmd[0]
        if op == "park":
            return True
        if op == "view":
            return False
        if op == "close":
            self.jaws(True)
        elif op == "open":
            if self.loaded and not (
                p[0] > -0.32
                and p[2] < 0.30
                or np.linalg.norm(p[:2] - self.anchor[:2]) < 0.01
                and p[2] < 0.24
            ):
                raise ValueError("Lower to release area first")
            self.jaws(False)
        else:
            if self.demand != OPEN and not self.loaded:
                raise ValueError("Open after miss before moving")
            if self.loaded and self.hand.position > 0.918:
                self.loaded = False
                raise ValueError("Grip lost. Inspect and open.")
            if self.loaded and not self.clear:
                target[:2] = self.anchor[:2]
            leg = self.paths([target], slow=p[2] < 0.26 and (p[0] < -0.395 or target[0] < -0.39))
            self.drive(leg)
            if self.loaded and not self.trial_done:
                self.trial_done = self.position()[2] - self.anchor[2] > 0.005
            if self.loaded and self.position()[2] > 0.447:
                self.clear = True
        return False

    def park(self):
        label("Returning to rest")
        self.reversible = False
        p = self.position()
        if self.loaded:
            if not self.clear or np.linalg.norm(self.anchor[:2] - p[:2]) < 0.015:
                self.drive(self.paths([self.anchor], slow=True))
            else:
                points = []
                if p[0] < -0.32:
                    points.append([-0.285, 0.026, 0.454])
                points.append(DROP.tolist())
                self.drive(self.paths(points))
            self.jaws(False)
        elif self.demand != OPEN:
            self.jaws(False)
        self.drive(self.paths(retreat(self.position())))
        self.end_hand()
        self.drive(self.paths([], rest=True))

    def report(self, key, cmd, error=None):
        self.seq += 1
        name = f"action-{self.seq:03}"
        p, R = self.record(name)
        data = dict(
            n=self.seq,
            action=cmd,
            tip_mm=(p * 1000).round(2).tolist(),
            q=self.arm.q.round(4).tolist(),
            tilt_deg=round(float(np.degrees(np.arcsin(R[2, 2]))), 2),
            jaw_rad=round(self.hand.position, 4) if self.hand else None,
            load=bool(self.loaded),
            trial=bool(self.trial_done),
            clear=bool(self.clear),
            error=error,
            image="view.jpg",
        )
        (ROOT / "current.jpg").write_bytes((self.folder / (name + ".jpg")).read_bytes())
        tmp = ROOT / (key + ".tmp")
        tmp.write_text(json.dumps(data))
        os.replace(tmp, ROOT / (key + ".json"))
        (self.folder / (name + "-result.json")).write_text(json.dumps(data))
        label("Astra • Observing")

    def run(self, steps):
        self.reversible = False
        self.drive(steps)
        self.start_hand()
        self.reversible = True
        ROOT.mkdir(exist_ok=True)
        ready = ROOT / "ready"
        channel = ROOT / "next"
        channel.unlink(missing_ok=True)
        try:
            self.report("initial", ["view"])
            ready.write_text(self.session)
            print("AGENT INTERFACE READY", flush=True)
            last = self.clock()
            while self.clock() - last < 100:
                self.tick(self.nominal)
                if not channel.exists():
                    continue
                packet = channel.read_bytes()
                channel.unlink(missing_ok=True)
                try:
                    if len(packet) > 1024:
                        continue
                    msg = json.loads(packet)
                    key = uuid.UUID(hex=msg["id"]).hex
                    if (
                        msg["session"] != self.session
                        or not 0 <= time.monotonic() - msg["sent"] < 3
                    ):
                        continue
                    cmd = msg["cmd"]
                    if (
                        not isinstance(cmd, list)
                        or not cmd
                        or not all(isinstance(x, str) for x in cmd)
                    ):
                        continue
                except (KeyError, TypeError, ValueError, AttributeError):
                    continue
                error = None
                try:
                    done = self.move_request(cmd)
                except ValueError as exc:
                    done = False
                    error = str(exc)
                    print("Rejected:", error, flush=True)
                self.report(key, cmd, error)
                last = self.clock()
                if done:
                    break
        except ParkRequested:
            self.nominal = self.cursor.copy()
        finally:
            ready.unlink(missing_ok=True)
        self.park()
