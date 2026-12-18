"""Independent ELP exposure meter. No connection to the robot or operator workspace."""

import fcntl
import re
import struct
import subprocess
import time
from contextlib import contextmanager

import numpy as np

from .camera import TOOLS

# UVC units of 100 us. This ELP darkens unexpectedly at 31..45 and above 62.
LEVELS = (2, 3, 4, 5, 7, 10, 12, 15, 18, 20, 23, 25, 28, 30, 50, 55, 60, 62)


def measure(luma):
    # Upper percentiles keep the black gripper from dominating when the jaws meet.
    tips = luma[33:65, 75:117]
    work = luma[25:78, 55:137]
    return int(np.percentile(tips, 95)), int(np.percentile(work, 98))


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
        elif tips < 145 and work < 232:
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


def panel_present():
    try:
        pulse = float((TOOLS / "panel" / "heartbeat").read_text())
        return 0 <= time.monotonic() - pulse < 3
    except (OSError, ValueError):
        return False


def track():
    follow_panel = panel_present()
    mode, current = readback()
    meter = Meter(current)
    if mode != 1 or current != meter.level:
        current = readback(meter.level)[1]
    print("pts_s,tip_p95,work_p98,measured_setting,next_setting", flush=True)
    with subprocess.Popen([TOOLS / "wrist", "--meter"], stdout=subprocess.PIPE) as proc:
        try:
            while not follow_panel or panel_present():
                packet = proc.stdout.read(8 + 108 * 192)
                if len(packet) != 8 + 108 * 192:
                    raise RuntimeError("ELP metering stream ended")
                pts = struct.unpack_from("<d", packet)[0]
                if not 0 <= time.monotonic() - pts < 0.30:
                    continue
                luma = np.frombuffer(packet, dtype=np.uint8, offset=8).reshape(108, 192)
                tips, work = measure(luma)
                target = meter.update(tips, work)
                if target != current:
                    readback(target)
                print(f"{pts:.6f},{tips},{work},{current},{target}", flush=True)
                current = target
        finally:
            proc.terminate()
