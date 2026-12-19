"""Approximate ELP USBFHD01M-L180, in the orientation delivered by wrist.m.

The inverse radial fit uses saved wrist feature matches, the printed mount
and finger silhouettes. Coordinates in the tool frame are right, down, forward.
"""

import cv2
import numpy as np
from scipy.spatial.transform import Rotation

WIDTH, HEIGHT = 1920, 1080
CENTER = np.array([956.0, 553.0])
FOCAL = 533.0
ASPECT = 0.998
RIM = 768.0
OFFSET = np.array([0.001, -0.060, -0.0805])
ROTATION = Rotation.from_euler("xyz", [-36.05, -1.33, 1.165], degrees=True).as_matrix()
FACE = 1088


def angle(r):
    x = (r / 800) ** 2
    return (r / FOCAL) * (1 + x * (0.003 + 0.20 * x))


def ray(uv):
    """Unproject a full-resolution pixel, including rays behind the front hemisphere."""
    x, y = (np.asarray(uv) - CENTER) / [1, ASPECT]
    r = np.hypot(x, y)
    if r > RIM:
        raise ValueError("Pixel outside lens")
    theta = angle(r)
    k = np.sin(theta) / r if r else 1 / FOCAL
    return np.array([x * k, y * k, np.cos(theta)])


def pose(tip, rotation):
    return tip + rotation @ OFFSET, rotation @ ROTATION


class Lens:
    """Render the fisheye from five perspective faces with a single optical center."""

    def __init__(self):
        # Face coordinates use right, down, forward vectors in camera space.
        x, y, z = np.eye(3)
        self.faces = [(x, y, z), (-z, y, x), (z, y, -x), (x, -z, y), (x, z, -y)]
        v, u = np.indices((HEIGHT, WIDTH), dtype=np.float32)
        x = u - CENTER[0].item()
        y = (v - CENTER[1].item()) / ASPECT
        r = np.hypot(x, y)
        theta = angle(r)
        k = np.sin(theta) / np.maximum(r, 0.001)
        rays = np.stack((x * k, y * k, np.cos(theta)), axis=-1)
        face = np.argmax(
            np.stack((rays[:, :, 2], rays[:, :, 0], -rays[:, :, 0], rays[:, :, 1], -rays[:, :, 1])),
            axis=0,
        )
        maps = np.zeros((HEIGHT, WIDTH, 2), np.float32)
        for i, axes in enumerate(self.faces):
            mask = (face == i) & (r <= RIM + 8)
            xyz = np.einsum("ij,nj->ni", np.float32(axes), rays[mask])
            xy = xyz[:, :2] / xyz[:, 2:]
            maps[mask] = np.clip((xy + 1) * (FACE / 2) - 0.5, 0, FACE - 1) + [0, i * FACE]
        self.maps = cv2.convertMaps(maps, None, cv2.CV_16SC2)
        # Circular sensor coverage and soft edge rolloff measured in saved frames.
        gain = np.clip((RIM + 6 - r) / 12, 0, 1) * (1 - 0.30 * (np.minimum(r / RIM, 1) ** 4))
        self.gain = np.repeat(gain[:, :, None], 3, axis=2)
        self.atlas = np.empty((5 * FACE, FACE, 3), np.uint8)

    def render(self, renderer, camera):
        origin, R = camera
        for i, (_, down, forward) in enumerate(self.faces):
            for eye in renderer.scene.camera:
                eye.pos[:] = origin
                eye.forward[:] = R @ forward
                eye.up[:] = -R @ down
            renderer.render(out=self.atlas[i * FACE : (i + 1) * FACE])
        img = cv2.remap(self.atlas, *self.maps, cv2.INTER_LINEAR)
        img = cv2.multiply(img, self.gain, dtype=cv2.CV_8U)
        return cv2.GaussianBlur(img, (5, 5), 0.95)
