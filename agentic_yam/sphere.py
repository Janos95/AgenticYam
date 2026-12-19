"""A camera-only Sol tracking experiment in MuJoCo. Never opens any devices."""

import argparse
import time

import mujoco as mj
import numpy as np
from PIL import Image

from . import fisheye, sim
from .cell import ARM, BASE_OFFSET, HAND, Cell, combine_arm_and_gripper_xml
from .tracking import Follower

ROOT = sim.ROOT
START = np.array([-0.40, 0.09, 0.25])
RADIUS = 0.014


def phase(t, rate, reverse_at=0):
    return rate * (np.minimum(t, 2 * reverse_at - t) if reverse_at else t)


def target(t):
    return START + np.stack(
        [
            0.018 * np.sin(0.31 * t),
            0.067 * np.cos(0.19 * t + 0.36),
            0.052 * np.sin(0.19 * t + 0.36),
        ],
        axis=-1,
    )


def display_model():
    """Add the printed bracket, board and barrel to the external replay only."""
    spec = mj.MjSpec.from_file(combine_arm_and_gripper_xml(ARM, HAND))
    wrist = spec.body("gripper")
    spec.add_mesh(name="bracket", file=str(ROOT / "hardware/elp-mount.obj"), scale=[0.001] * 3)
    # Undo centering on the print bed and rotate U,V,W to V,-U,W.
    wrist.add_geom(
        type=mj.mjtGeom.mjGEOM_MESH,
        meshname="bracket",
        pos=[0.0041, -0.05607, 0.03474],
        quat=[0.707107, 0, 0, -0.707107],
        rgba=[0.93, 0.43, 0.13, 1],
        mass=0,
        contype=0,
        conaffinity=0,
    )
    a = np.deg2rad(35)
    for kind, size, offset, color in [
        (mj.mjtGeom.mjGEOM_BOX, [0.019, 0.019, 0.00085], 0.00085, [0.08, 0.34, 0.29, 1]),
        (mj.mjtGeom.mjGEOM_CYLINDER, [0.0085, 0.008, 0], 0.0097, [0.10, 0.13, 0.16, 1]),
        (mj.mjtGeom.mjGEOM_CYLINDER, [0.0065, 0.001, 0], 0.018, [0.19, 0.33, 0.5, 1]),
    ]:
        wrist.add_geom(
            type=kind,
            size=size,
            quat=[np.cos(a / 2), -np.sin(a / 2), 0, 0],
            pos=[0, -0.0695 + offset * np.sin(a), 0.051 + offset * np.cos(a)],
            rgba=color,
            mass=0,
            contype=0,
            conaffinity=0,
        )
    m = spec.compile()
    m.qpos0[0] += BASE_OFFSET  # The same turned mount as Cell.
    return m


class View:
    def __init__(self, width=768, height=512, wrist=True):
        self.cell = Cell()
        self.wrist = wrist
        if wrist:
            self.lens = fisheye.Lens()
            width = height = fisheye.FACE
        else:
            self.cell.m = display_model()
            self.cell.d = mj.MjData(self.cell.m)
        m = self.cell.m
        m.vis.global_.offwidth = width
        m.vis.global_.offheight = height
        m.vis.global_.fovy = 90 if wrist else 35
        m.vis.quality.shadowsize = 1024
        m.vis.quality.offsamples = 2
        m.vis.headlight.ambient[:] = 0.44
        m.vis.headlight.diffuse[:] = 0.19
        m.vis.headlight.specular[:] = 0.15
        m.site_rgba[:, 3] = 0
        dark, enamel, blue = [0.095, 0.14, 0.205], [0.81, 0.857, 0.92], [0.13, 0.4, 0.73]
        m.geom_rgba[:6, :3] = [dark, blue, enamel, enamel, blue, dark]
        m.geom_rgba[[6, -2, -1], :3] = [0.075, 0.076, 0.090]
        m.vis.map.znear = 0.001
        self.cam = mj.MjvCamera()
        mj.mjv_defaultCamera(self.cam)
        self.cam.lookat[:] = [-0.158, 0.04, 0.21]
        self.cam.azimuth, self.cam.elevation, self.cam.distance = (61, -22, 0.99)
        self.renderer = mj.Renderer(m, height, width)

    def close(self):
        self.renderer.close()

    def geom(self, kind, pos, size, color):
        sc = self.renderer.scene
        g = sc.geoms[sc.ngeom]
        mj.mjv_initGeom(
            g,
            kind,
            np.array(size, float),
            pos,
            np.eye(3).ravel(),
            np.array([*color, 1], np.float32),
        )
        sc.ngeom += 1
        return g

    def room(self):
        # White work surface, sunlit windows and railings outside the bench.
        def box(pos, size, rgb):
            return self.geom(mj.mjtGeom.mjGEOM_BOX, pos, size, rgb)

        box([-0.30, 0, -0.018], [0.56, 0.57, 0.017], [0.93, 0.92, 0.89])
        box([0, 0, -0.76], [5, 5, 0.02], [0.49, 0.42, 0.34])
        box([-1.65, 0.98, 0.55], [0.02, 1.15, 1.4], [0.80, 0.77, 0.71])
        box([0, 1.35, 0.55], [2, 0.02, 1.4], [0.66, 0.61, 0.59])
        frame = [0.18, 0.20, 0.23]
        for x in (-1.65, -0.65, 0.35):
            box([x, -0.95, 0.55], [0.035, 0.04, 1.45], frame)
        box([-1.64, -0.55, 0.55], [0.04, 0.43, 1.45], [0.91, 0.89, 0.85]).emission = 0.5
        box([0, -1.6, 0.4], [3, 0.02, 0.022], frame)
        for x in np.arange(-3, 3, 0.11):
            box([x, -1.60, -0.21], [0.01, 0.014, 0.61], frame)
        box([0, -4, 1], [5, 0.04, 3], [0.45, 0.65, 0.86]).emission = 1.2
        box([-3, 0, 1], [0.02, 3, 3], [0.62, 0.77, 0.94]).emission = 1.2
        # A chair at the far end of the desk.
        box([-1.08, 0.035, -0.075], [0.038, 0.19, 0.30], [0.33, 0.27, 0.25])

    def frame(self, q, t):
        cam = self.cam
        p, R = self.cell.pose(q[:6], q[6] + q[7])
        self.renderer.update_scene(self.cell.d, camera=cam)
        sc = self.renderer.scene
        if self.wrist:
            self.extrinsics = fisheye.pose(p, R)
        light = sc.lights[1]
        light.type = mj.mjtLightType.mjLIGHT_DIRECTIONAL
        light.dir[:] = [0.38, 0.32, -0.86]
        light.pos[:] = [-0.5, -0.5, 1.4]
        light.diffuse[:] = 0.68
        light.specular[:] = 0.44
        light.castshadow = True
        sc.nlight = 2
        box = mj.mjtGeom.mjGEOM_BOX
        if self.wrist:
            light.dir[:] = [0.3, 0.70, -0.68]
            light.diffuse[:] = [0.96, 0.9, 0.83]
            sc.lights[0].ambient[:] = 0.28
            self.room()
        else:
            self.geom(box, [0, 0, -0.021], [3, 3, 0.02], [0.67, 0.735, 0.79])
            self.geom(box, [-1.1, 0, 1], [0.01, 3, 1.5], [0.68, 0.74, 0.80])
            self.geom(box, [0, 1.1, 1], [3, 0.01, 1.5], [0.68, 0.74, 0.80])
            self.geom(box, [1.1, 0, 1], [0.01, 3, 1.5], [0.74, 0.79, 0.84])
            for i in range(-15, 16):
                for axis in (0, 1):
                    size = [1.5, 1.5, 0.0001]
                    size[axis] = 0.00034
                    pos = [0, 0, -0.0008]
                    pos[axis] = 0.05 * i
                    self.geom(box, pos, size, [0.54, 0.62, 0.70])
        ball = self.geom(mj.mjtGeom.mjGEOM_SPHERE, target(t), [RADIUS] * 3, [0.98, 0.018, 0.032])
        ball.specular = 0.45
        ball.shininess = 0.42
        if self.wrist:
            return Image.fromarray(self.lens.render(self.renderer, self.extrinsics))
        return Image.fromarray(self.renderer.render())


def run(folder, seconds, target_speed=2, effort="low", baseline=False, reverse_at=0):
    arm, view = Follower(START), View()
    pace = 1 if baseline else 2

    def image_at(state, pts):
        return view.frame(state, phase(pts, target_speed, reverse_at))

    try:
        sim.run(
            folder,
            seconds,
            arm=arm,
            image_at=image_at,
            goal="Follow the red sphere.",
            effort=effort,
            pace=pace,
        )
    finally:
        view.close()
        np.savez_compressed(
            folder / "run.npz",
            history=arm.history,
            max_effort=arm.max_effort,
            max_lag=arm.max_lag,
            target_speed=target_speed,
            reverse_at=reverse_at,
            pace=pace,
            effort=effort,
        )


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--seconds", type=int, default=60)
    parser.add_argument("--target-speed", type=int, default=2, choices=(1, 2))
    parser.add_argument("--effort", choices=("low", "medium"))
    parser.add_argument(
        "--baseline",
        action="store_true",
        help="Use original timing and speed with the same camera and commands",
    )
    parser.add_argument(
        "--reverse-at",
        type=float,
        default=0,
        help="Reverse the target at this second without warning Sol",
    )
    args = parser.parse_args()
    if not 0 <= args.reverse_at < args.seconds:
        parser.error("Reversal must fall within the run")
    if args.seconds < 1:
        parser.error("--seconds must be positive")
    folder = ROOT / "captures" / time.strftime("sphere-%Y%m%d-%H%M%S")
    print(folder, flush=True)
    run(
        folder,
        args.seconds,
        args.target_speed,
        args.effort or ("medium" if args.baseline else "low"),
        args.baseline,
        args.reverse_at,
    )
