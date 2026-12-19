"""Closed-loop orchestration test: real Stream session and real Codex operators,
an ideal arm, and a synthetic wrist camera showing a red ball that moves like a hand.

Usage from the repo root: PYTHONPATH=. uv run python tools/stream_sim/run.py OUTDIR (SIM_FAKE=1 for stand-ins),
then tools/stream_sim/report.py OUTDIR/tmp... and render.py OUTDIR/tmp... video.mp4.
"""

import io
import json
import math
import multiprocessing as mp
import os
import sys
import tempfile
import threading
import time
from concurrent.futures import ProcessPoolExecutor
from pathlib import Path

import numpy as np
from PIL import Image, ImageDraw, ImageFilter

import agentic_yam.live as live
import agentic_yam.motion as motion
import agentic_yam.stream as st
from agentic_yam.cell import Cell
from agentic_yam.gateway import START, prepare

W, H = 640, 360
CENTER = np.array([322.0, 186.0])  # Where a ball level with the tips appears.
PX_PER_M = 178.0 / 0.25  # Focal 178 px at 640 wide, ball 25 cm ahead of the camera.
T0 = time.monotonic()


def ball_at(t):
    """Hand-like motion: smooth, up to about 150 mm/s, within ±90 mm Y and ±60 mm Z."""
    y = 0.060 * math.sin(0.9 * t) + 0.030 * math.sin(2.3 * t + 1)
    z = 0.040 * math.sin(0.7 * t + 2) + 0.020 * math.sin(1.9 * t)
    return START + np.array([0.0, y, z])


rng = np.random.default_rng(0)
BACKGROUND = (
    Image.fromarray((np.clip(rng.normal(150, 25, (H // 8, W // 8, 3)), 0, 255)).astype(np.uint8))
    .resize((W, H), Image.BILINEAR)
    .filter(ImageFilter.GaussianBlur(4))
)


class Cam:
    def __init__(self, arm):
        self.arm = arm
        self.log = []

    @property
    def latest(self):
        t = time.monotonic() - T0
        tip = self.arm.cell.pose(self.arm.q)[0]
        ball = ball_at(t)
        u, v = CENTER + PX_PER_M * np.array([ball[1] - tip[1], -(ball[2] - tip[2])])
        img = BACKGROUND.copy()
        d = ImageDraw.Draw(img)
        d.ellipse([u - 70, v + 10, u + 40, v + 120], fill=(205, 160, 135))  # hand below
        d.ellipse([u - 25, v - 25, u + 25, v + 25], fill=(200, 25, 30))
        buf = io.BytesIO()
        img.save(buf, "JPEG", quality=85)
        return buf.getvalue()

    def check(self):
        pass


class Arm:
    def __init__(self, q):
        self.q = q.copy()
        self.cell = Cell()
        self.resumed_at = 0.0
        self.late = self.latched = False
        self.clamped_deg = {}
        self.t = time.monotonic()
        self.healthy = True
        self.trace = []

    def tick(self, target, velocity=None):
        self.q = np.array(target)
        self.t = time.monotonic()
        if not self.trace or self.t - self.trace[-1][0] > 0.02:
            self.trace.append((self.t, self.q.copy()))
        time.sleep(0.004)

    def freeze(self, reason):
        raise RuntimeError("FREEZE " + reason)


if __name__ == "__main__":
    root = Path(tempfile.mkdtemp(dir=sys.argv[1] if len(sys.argv) > 1 else None))
    folder, workspace = root / "capture", root / "live"
    folder.mkdir()
    workspace.mkdir()
    labels = []
    for m in (st, live, motion):
        m.stopped = lambda *a: False
        m.label = lambda text, *a, **k: labels.append(text)
    st.latch = lambda *a: print("LATCH (operator sent stop)", flush=True)
    st.CONSOLE = root / "console"
    if os.getenv("SIM_FAKE"):
        import subprocess

        def fake_launch(folder, effort, prompt, *, workspace, name, model, tier):
            out = (folder / f"{name}.txt").open("w")
            env = {**os.environ, "YAM_OPERATOR": name}
            return subprocess.Popen(
                [sys.executable, str(Path(__file__).parent / "standin.py"), str(workspace)],
                stdout=out,
                stderr=out,
                env=env,
            )

        st.launch = fake_launch
    st.TRIAL = float(__import__("os").getenv("SIM_TRIAL", "30"))
    q0 = prepare()[-1].q
    arm = Arm(q0)
    cam = Cam(arm)
    pool = ProcessPoolExecutor(max_workers=1, mp_context=mp.get_context("spawn"))
    s = st.Stream(arm, cam, folder, pool, workspace)
    s.nominal = s.cursor = q0
    s.operators = []
    s.live = None
    errors = []
    task = "Follow the red ball held in front of the arm as quickly as possible, keeping it centered in the wrist image."

    def run():
        try:
            s.session(task)
        except Exception as exc:
            errors.append(repr(exc))

    th = threading.Thread(target=run, daemon=True)
    th.start()
    time.sleep(1.0)
    st.CONSOLE.write_text("GO\n")
    go = time.monotonic()
    while time.monotonic() - go < st.TRIAL + 60:
        if any("Awaiting GO or PARK" in x for x in labels) or errors:
            break
        time.sleep(0.5)
    st.CONSOLE.write_text("PARK\n")
    th.join(timeout=15)
    print("folder:", folder)
    print("session errors:", errors)
    (root / "trace.json").write_text(
        json.dumps([(t - T0, arm.cell.pose(q)[0].tolist()) for t, q in arm.trace])
    )
    (root / "t0.json").write_text(json.dumps(T0))
    pool.shutdown()
