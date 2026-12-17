"""Read-only, sequential seven motor round trips. No retries and no pipelining."""

import time
from contextlib import nullcontext

import numpy as np

from .camera import Camera
from .diagnostics import check_idle, read_state, verify
from .transport import MOTORS, MacBus


def bench(seconds, with_camera, serial=None):
    serial = verify(serial)
    period = 1 / 250
    durations = []
    starts = []
    with Camera().stream() if with_camera else nullcontext() as cam, MacBus(serial) as bus:
        check_idle(bus, quiet=True)
        t0 = due = time.monotonic()
        while (start := time.monotonic()) < t0 + seconds:
            starts.append(start)
            for i in MOTORS:
                state = read_state(bus, i)
                if state.error != 0:
                    raise RuntimeError(f"Motor {i} status changed to {state.error:#x}")
            durations.append(time.monotonic() - start)
            if cam:
                cam.check()
            due += period
            now = time.monotonic()
            if due < now:
                due = now
            else:
                time.sleep(due - now)
        end = time.monotonic()
        if cam:
            frames = np.array([(t, a) for t, a in cam.times if t0 < a <= end])
            if len(frames) < 2:
                raise RuntimeError("No camera samples")
            age = 1000 * (frames[:, 1] - frames[:, 0])
            print(
                f"ELP {len(frames) / (end - t0):.1f} fps, PTS to host arrival ms p50 / p95 / max: "
                f"{np.percentile(age, [50, 95, 100]).round(2)}"
            )
        check_idle(bus, quiet=True)
        print(
            f"{len(durations) * len(MOTORS)} status replies in {end - t0:.3f}s, {len(durations) / (end - t0):.1f} full reads/s"
        )
        times = 1000 * np.array(durations)
        print(
            f"Seven reads ms p50 / p95 / p99 / max: {np.percentile(times, [50, 95, 99, 100]).round(3)}"
        )
        print(
            f"Over 4 ms: {(times > 4).sum()}/{len(times)}. Longest interval between starts: {max(np.diff(starts)) * 1000:.2f} ms"
        )
