"""Stand-in for an Astra operator: finds the red ball in each frame, takes ~1.7 s
per step like Astra normal, and commands the tip toward it with a little noise."""

import asyncio
import base64
import io
import json
import os
import random
import sys

import numpy as np
from PIL import Image

os.chdir(sys.argv[1])
sys.path.insert(0, str(__import__("pathlib").Path(__file__).resolve().parents[1]))
import act  # noqa: E402

CENTER = np.array([322.0, 186.0])
PX_PER_MM = 178.0 / 250.0


def ball_px(result):
    jpeg = base64.b64decode(result.content[1].data)
    a = np.asarray(Image.open(io.BytesIO(jpeg)).convert("RGB")).astype(int)
    red = (a[..., 0] > 150) & (a[..., 1] < 80) & (a[..., 2] < 80)
    ys, xs = np.nonzero(red)
    return None if len(xs) < 20 else np.array([xs.mean(), ys.mean()])


async def main():
    result = await act.answer("view", 0)
    data = json.loads(result.content[0].text)
    while not data["done"]:
        await asyncio.sleep(max(0.8, random.gauss(1.66, 0.2)))
        px = ball_px(result)
        if px is None:
            cmd = "view"
        else:
            off = (px - CENTER) / PX_PER_MM + np.random.normal(0, 6, 2)  # mm, estimation noise
            y, z = data["tip_mm"][1] + off[0], max(150, data["tip_mm"][2] - off[1])
            cmd = f"move {y:.0f} {z:.0f}"
        result = await act.answer(cmd, data["n"])
        data = json.loads(result.content[0].text)


asyncio.run(main())
