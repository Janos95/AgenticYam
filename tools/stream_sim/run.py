"""Stream session in MuJoCo: the real Stream controller and Codex operators drive the
simulated servo (SDK gains, fitted friction and load), while the wrist view is rendered
through the calibrated ELP fisheye at about 30 fps. A person's hand holds a red ball
about 25 cm in front of the camera and moves it around.

Usage from the repo root:
  PYTHONPATH=. uv run python tools/stream_sim/run.py OUTDIR      (SIM_FAKE=1 for stand-ins)
  PYTHONPATH=. uv run python tools/stream_sim/report.py OUTDIR/tmp...
  PYTHONPATH=. uv run python tools/stream_sim/render.py OUTDIR/tmp... video.mp4
"""

import io
import json
import multiprocessing as mp
import os
import subprocess
import sys
import tempfile
import threading
import time
from concurrent.futures import ProcessPoolExecutor
from pathlib import Path

import mujoco as mj
import numpy as np

import agentic_yam.live as live
import agentic_yam.motion as motion
import agentic_yam.stream as st
from agentic_yam import fisheye, sphere
from agentic_yam.cell import Cell
from agentic_yam.gateway import START, prepare
from agentic_yam.tracking import Follower

APERTURE = 0.037
RADIUS = 0.032  # A 64 mm ball.
SKIN = [0.80, 0.60, 0.50]


def ball_start():
    """25 cm along the camera ray through the fingertip pixel, at the start pose."""
    cell = Cell()
    p, R = cell.pose(prepare()[-1].q, APERTURE)
    origin, Rc = fisheye.pose(p, R)
    return origin + 0.25 * Rc @ fisheye.ray([967, 559])


BALL0 = ball_start()
OFFSET = BALL0 - START  # Ball relative to the tips when it is centered.


def ball_at(t):
    """Hand-like motion in a vertical plane: up to about 150 mm/s, ±90 mm Y, ±60 mm Z."""
    y = 0.060 * np.sin(0.9 * t) + 0.030 * np.sin(2.3 * t + 1)
    z = 0.040 * np.sin(0.7 * t + 2) + 0.020 * np.sin(1.9 * t)
    return BALL0 + np.array([0.0, y, z])


def tip_goal(t):
    """Where the tips must be for the ball to sit on the fingertip pixel."""
    return ball_at(t) - OFFSET


class Scene(sphere.View):
    """The sphere experiment's scene, with a hand-held ball instead of a free sphere."""

    def frame(self, q, ball):
        sphere.target = lambda _t: ball
        sphere.RADIUS = RADIUS
        return super().frame(q, 0.0)

    def geom(self, kind, pos, size, color):
        if kind == mj.mjtGeom.mjGEOM_SPHERE:  # The ball is drawn last: hold it first.
            self.hand(np.asarray(pos))
        return super().geom(kind, pos, size, color)

    def hand(self, b):
        sc = self.renderer.scene

        def capsule(a, c, r):
            g = sc.geoms[sc.ngeom]
            mj.mjv_initGeom(
                g,
                mj.mjtGeom.mjGEOM_CAPSULE,
                np.zeros(3),
                np.zeros(3),
                np.eye(3).ravel(),
                np.array([*SKIN, 1], np.float32),
            )
            mj.mjv_connector(
                g, mj.mjtGeom.mjGEOM_CAPSULE, r, np.array(a, float), np.array(c, float)
            )
            sc.ngeom += 1

        palm = b + [-0.012, 0, -RADIUS - 0.012]
        self.geom(mj.mjtGeom.mjGEOM_BOX, palm, [0.040, 0.042, 0.011], SKIN)
        # Fingers curl up the far side of the ball, the thumb up the near left.
        for dy in (-0.027, -0.009, 0.009, 0.027):
            base = palm + [-0.035, dy, 0.004]
            capsule(base, b + [-RADIUS - 0.004, dy * 0.8, 0.012], 0.0085)
        capsule(palm + [0.02, -0.04, 0.0], b + [0.012, -RADIUS - 0.006, 0.0], 0.010)
        capsule(palm + [-0.03, 0, -0.01], palm + [-0.28, 0.02, -0.22], 0.032)  # forearm


class SimArm:
    """The Stream controller's arm interface on the MuJoCo servo model, run in wall time."""

    def __init__(self, q0):
        self.f = Follower(START)
        m, d = self.f.cell.m, self.f.cell.d
        d.qpos[:6] = q0
        d.qpos[6:8] = APERTURE / 2
        d.qvel[:] = 0
        mj.mj_forward(m, d)
        self.cell = Cell()  # Kinematics only, so the session never touches the physics.
        self.lock = threading.Lock()
        self.wall0, self.sim0 = time.monotonic(), d.time
        self.resumed_at = 0.0
        self.late = self.latched = False
        self.clamped_deg = {}
        self.healthy = True
        self.t = time.monotonic()
        self.trace = []
        self.peak_effort = np.zeros(6)

    @property
    def q(self):
        with self.lock:
            return self.f.cell.d.qpos[:6].copy()

    def state(self):
        with self.lock:
            return self.f.cell.d.qpos[:8].copy()

    def tick(self, target, velocity=None):
        with self.lock:
            f = self.f
            d = f.cell.d
            f.vref = np.zeros(6) if velocity is None else np.asarray(velocity)
            command = np.clip(target, *self.cell.limits.T)
            until = self.sim0 + time.monotonic() - self.wall0
            while d.time < until:
                f.step(command)
            now = time.monotonic()
            if not self.trace or now - self.trace[-1][0] > 0.02:
                self.trace.append((now, d.qpos[:8].tolist()))
        self.t = time.monotonic()
        time.sleep(0.003)

    def freeze(self, reason):
        raise RuntimeError("FREEZE " + reason)


class Camera:
    latest = None

    def check(self):
        pass


def main():
    root = Path(tempfile.mkdtemp(dir=sys.argv[1] if len(sys.argv) > 1 else None))
    folder, workspace = root / "capture", root / "live"
    folder.mkdir()
    workspace.mkdir()
    labels = []
    for mod in (st, live, motion):
        mod.stopped = lambda *a: False
        mod.label = lambda text, *a, **k: labels.append(text)
    st.latch = lambda *a: print("LATCH (operator sent stop)", flush=True)
    st.CONSOLE = root / "console"
    st.TRIAL = float(os.getenv("SIM_TRIAL", "30"))
    if os.getenv("SIM_FAKE"):

        def fake_launch(folder, effort, prompt, *, workspace, name, model, tier):
            out = (folder / f"{name}.txt").open("w")
            env = {**os.environ, "YAM_OPERATOR": name}
            here = Path(__file__).parent
            return subprocess.Popen(
                [sys.executable, str(here / "standin.py"), str(workspace)],
                stdout=out,
                stderr=out,
                env=env,
            )

        st.launch = fake_launch
    q0 = prepare()[-1].q
    arm = SimArm(q0)
    cam = Camera()
    view = Scene()  # Rendering stays on the main thread.
    t0 = time.monotonic()

    def capture():
        img = view.frame(arm.state(), ball_at(time.monotonic() - t0))
        buf = io.BytesIO()
        img.save(buf, "JPEG", quality=88)
        cam.latest = buf.getvalue()

    capture()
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
    go = time.monotonic() + 1.0
    sent = parked = False
    while th.is_alive():
        capture()  # About 30 fps, with the 30-40 ms render as camera latency.
        now = time.monotonic()
        if not sent and now >= go:
            st.CONSOLE.write_text("GO\n")
            sent = True
        done = any("Awaiting GO or PARK" in x for x in labels) or now - go > st.TRIAL + 90
        if sent and not parked and (done or errors):
            st.CONSOLE.write_text("PARK\n")
            parked = True
    print("folder:", folder)
    print("session errors:", errors)
    (root / "t0.json").write_text(json.dumps(t0))
    (root / "trace.json").write_text(
        json.dumps([(t - t0, arm.cell.pose(np.array(q[:6]))[0].tolist(), q) for t, q in arm.trace])
    )
    view.close()
    pool.shutdown()


if __name__ == "__main__":
    main()
