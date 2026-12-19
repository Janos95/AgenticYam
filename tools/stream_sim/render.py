"""Render a real-time video of a MuJoCo stream run: fisheye wrist view, outside view, operator lanes."""

import colorsys
import json
import subprocess
import sys
from pathlib import Path

import numpy as np
from PIL import Image, ImageDraw, ImageFont

sys.path.insert(0, str(Path(__file__).parent))
from run import Scene, ball_at, tip_goal  # noqa: E402

root, out = Path(sys.argv[1]), sys.argv[2]
title = sys.argv[3] if len(sys.argv) > 3 else ""
T0 = json.loads((root / "t0.json").read_text())
trace = json.loads((root / "trace.json").read_text())
tt = np.array([x[0] for x in trace])
tips = np.array([x[1] for x in trace])
qs = np.array([x[2] for x in trace])
rows = [json.loads(line) for line in open(root / "capture/timing.jsonl")]
plans = [json.loads(line) for line in open(root / "capture/plans.jsonl")]
for r in rows:
    r["t"] = r["received"] - T0
for p in plans:
    p["t"] = p["t"] - T0
ops = sorted(
    {r["op"] for r in rows if r.get("op")}, key=lambda o: [int(x) for x in o.split("-")[1:]]
)
lane_of = {}
for o in ops:  # Relaunched operators reuse the lane of the slot they replaced, in order.
    lane_of[o] = len(lane_of) % 16
start = rows[0]["t"] - 1.0
stop = rows[-1]["t"] + 1.0
FPS = 25
W, H = 1280, 720
font = ImageFont.truetype("/System/Library/Fonts/HelveticaNeue.ttc", 20)
small = ImageFont.truetype("/System/Library/Fonts/HelveticaNeue.ttc", 15)
big = ImageFont.truetype("/System/Library/Fonts/HelveticaNeue.ttc", 28)


def color(i):
    r, g, b = colorsys.hsv_to_rgb(i / 16, 0.75, 0.95)
    return int(r * 255), int(g * 255), int(b * 255)


def tip_at(t):
    return np.array([np.interp(t, tt, tips[:, k]) for k in range(3)])


def q_at(t):
    return np.array([np.interp(t, tt, qs[:, k]) for k in range(8)])


wrist_view, outside_view = Scene(), Scene(640, 360, wrist=False)
PX0, PY0 = 630, 20
outside_view.cam.lookat[:] = [-0.30, 0.07, 0.20]
outside_view.cam.azimuth, outside_view.cam.elevation, outside_view.cam.distance = (35, -18, 0.95)


def wrist(t):
    img = wrist_view.frame(q_at(t), ball_at(t)).resize((640, 360), Image.BILINEAR)
    d = ImageDraw.Draw(img)
    cx, cy = 322, 186
    d.line([cx - 12, cy, cx + 12, cy], fill="white", width=2)
    d.line([cx, cy - 12, cx, cy + 12], fill="white", width=2)
    return img


ff = subprocess.Popen(
    [
        "ffmpeg",
        "-y",
        "-loglevel",
        "error",
        "-f",
        "rawvideo",
        "-pix_fmt",
        "rgb24",
        "-s",
        f"{W}x{H}",
        "-r",
        str(FPS),
        "-i",
        "-",
        "-c:v",
        "libx264",
        "-pix_fmt",
        "yuv420p",
        "-crf",
        "20",
        out,
    ],
    stdin=subprocess.PIPE,
)
first_cmd = rows[0]["t"]
for f in range(int((stop - start) * FPS)):
    t = start + f / FPS
    frame = Image.new("RGB", (W, H), (18, 18, 22))
    d = ImageDraw.Draw(frame)
    frame.paste(wrist(t), (10, 20))
    d.text(
        (18, 24), "Wrist camera, ELP fisheye model (what operators see)", font=small, fill="white"
    )
    frame.paste(outside_view.frame(q_at(t), ball_at(t)), (PX0, PY0))
    d.text((PX0 + 8, PY0 + 4), "Outside view (MuJoCo, servo model)", font=small, fill="black")
    # Operator lanes: last 6 s, one row per operator slot.
    LX, LY, LW, LH = 90, 414, 1170, 246
    d.text(
        (10, LY - 30), "16 operators: each tick is one command (time ->)", font=small, fill="white"
    )
    for i in range(16):
        y = LY + i * LH / 16 + LH / 32
        d.text((10, y - 8), f"op {i + 1:2}", font=small, fill=color(i))
        d.line([LX, y, LX + LW, y], fill=(45, 45, 52))
    for r in rows:
        if t - 6 <= r["t"] <= t and r.get("op") in lane_of:
            i = lane_of[r["op"]]
            x = LX + LW * (1 - (t - r["t"]) / 6)
            y = LY + i * LH / 16 + LH / 32
            c = color(i) if r["accepted"] else (90, 90, 90)
            d.rectangle([x - 2, y - 6, x + 2, y + 6], fill=c)
    recent = [r for r in rows if t - 1 <= r["t"] <= t]
    planned = [p for p in plans if t - 1 <= p["t"] <= t and not p["error"]]
    err = np.linalg.norm((tip_at(t) - tip_goal(t))[1:]) * 1000
    clock = max(0.0, t - first_cmd)
    d.text(
        (10, H - 44),
        f"t = {clock:5.1f} s    commands {len(recent):2d} Hz    arm replans {len(planned):2d} Hz    tracking error {err:4.0f} mm",
        font=big,
        fill="white",
    )
    if title:
        d.text(
            (W - 10 - d.textlength(title, font=small), LY - 30),
            title,
            font=small,
            fill=(160, 160, 170),
        )
    ff.stdin.write(frame.tobytes())
ff.stdin.close()
ff.wait()
print("wrote", out)
