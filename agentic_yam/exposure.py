"""Meter the upright wrist image independently of the motor loop."""

import fcntl
import io
import re
import subprocess
import sys
import time
from contextlib import contextmanager

import numpy as np
from PIL import Image

from .camera import TOOLS, Camera

# UVC units of 100 us. This ELP darkens unexpectedly at 31..45 and above 62.
LEVELS = (2, 3, 4, 5, 7, 10, 12, 15, 18, 20, 23, 25, 28, 30, 50, 55, 60, 62)


def measure(luma):
    # Ignore small sunlit patches and the dark jaws. Meter the area between the tips.
    tips = luma[42:69, 78:114]
    work = luma[40:76, 68:124]
    return int(np.percentile(tips, 80)), int(np.percentile(work, 90))


class Meter:
    def __init__(self, initial):
        self.level = min(LEVELS, key=lambda v: abs(v - initial))
        self.pending = 0
        self.blocked = None
        self.before_increase = None

    def update(self, tips, work):
        # Wait for two consecutive samples and let the sensor settle after a write.
        if tips > 222 or work >= 248:
            direction = -1
        elif tips < 165 and work < 232:
            direction = 1
        else:
            direction = 0
            self.before_increase = None
        if self.blocked is not None:
            # A coarse step clipped the highlights. Don't immediately bounce back up.
            if work < self.blocked - 15:
                self.blocked = None
            elif direction > 0:
                direction = 0
        if not direction or direction != self.pending:
            self.pending = direction
            return self.level
        self.pending = 0
        index = LEVELS.index(self.level)
        step = 2 if direction > 0 and tips < 85 and work < 150 else 1
        target = LEVELS[max(0, min(len(LEVELS) - 1, index + direction * step))]
        if target < self.level:
            self.blocked = self.before_increase
        self.before_increase = work if target > self.level else None
        self.level = target
        return target


@contextmanager
def writer():
    with (TOOLS / "exposure.lock").open("a") as lock:
        try:
            fcntl.flock(lock, fcntl.LOCK_EX | fcntl.LOCK_NB)
        except BlockingIOError:
            raise SystemExit("An ELP exposure writer is already running") from None
        yield


def readback(value=None):
    args = [TOOLS / "elp"] + ([] if value is None else [str(value)])
    result = subprocess.check_output(args, text=True, timeout=2)
    match = re.match(r"ELP mode (\d+), exposure (\d+) x", result)
    if not match:
        raise RuntimeError("Unknown ELP response")
    mode, actual = map(int, match.groups())
    if value is not None and (mode != 1 or actual != value):
        raise RuntimeError(f"ELP exposure write failed: {result.strip()}")
    return mode, actual


def track(cam=None):
    if cam is None:
        with Camera().stream() as standalone:
            return track(standalone)
    print("pts_s,tip_p80,work_p90,measured_setting,next_setting", flush=True)
    last = 0
    meter = None
    while not cam.done.wait(0.05):
        pts, jpeg = cam.frame
        if pts - last < 0.25 or time.monotonic() - pts >= 0.30:
            continue
        try:
            if meter is None or pts - last > 0.6:
                mode, current = readback()
                meter = Meter(meter.level if meter is not None else current)
                if mode != 1 or current != meter.level:
                    current = readback(meter.level)[1]
            last = pts
            with Image.open(io.BytesIO(jpeg)) as image:
                image.draft("L", (192, 108))
                luma = np.asarray(image.convert("L").resize((192, 108)))
            tips, work = measure(luma)
            target = meter.update(tips, work)
            if target != current:
                readback(target)
            print(f"{pts:.6f},{tips},{work},{current},{target}", flush=True)
            current = target
        except (RuntimeError, OSError, subprocess.SubprocessError) as exc:
            print(f"Exposure: {exc}. Retrying.", file=sys.stderr)
            meter = None
            cam.done.wait(1)
