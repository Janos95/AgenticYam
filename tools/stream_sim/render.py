"""Render a real-time video of a sim run: wrist view, ball vs tip, and 16 operator lanes."""

import colorsys
import json
import subprocess
import sys
from pathlib import Path

import numpy as np
from PIL import Image, ImageDraw, ImageFont

sys.path.insert(0, str(Path(__file__).parent))
from run import BACKGROUND, CENTER, PX_PER_M, ball_at  # noqa: E402

root, out = Path(sys.argv[1]), sys.argv[2]
title = sys.argv[3] if len(sys.argv) > 3 else ""
T0 = json.loads((root / "t0.json").read_text())
trace = json.loads((root / "trace.json").read_text())
tt = np.array([x[0] for x in trace])
tips = np.array([x[1] for x in trace])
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


def wrist(t):
    tip, ball = tip_at(t), ball_at(t)
    u, v = CENTER + PX_PER_M * np.array([ball[1] - tip[1], -(ball[2] - tip[2])])
    img = BACKGROUND.copy()
    d = ImageDraw.Draw(img)
    d.ellipse([u - 70, v + 10, u + 40, v + 120], fill=(205, 160, 135))
    d.ellipse([u - 25, v - 25, u + 25, v + 25], fill=(200, 25, 30))
    cx, cy = CENTER
    d.line([cx - 14, cy, cx + 14, cy], fill="white", width=2)
    d.line([cx, cy - 14, cx, cy + 14], fill="white", width=2)
    return img


# World plot frame: Y right, Z up, ±130 mm around the start.
PX0, PY0, PW, PH = 660, 20, 600, 340
Y0, Z0 = 0.074, 0.247


def world(p):
    return PX0 + PW / 2 + (p[1] - Y0) * 1000 * 2.2, PY0 + PH / 2 - (p[2] - Z0) * 1000 * 2.2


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
    d.text((18, 24), "Wrist camera (what operators see)", font=small, fill="white")
    # World view.
    d.rectangle([PX0, PY0, PX0 + PW, PY0 + PH], outline=(60, 60, 70))
    d.text(
        (PX0 + 8, PY0 + 4),
        "Front view, Y-Z plane: ball (red), fingertips (white), plan aim (green)",
        font=small,
        fill="white",
    )
    hist = np.linspace(max(start, t - 2.5), t, 60)
    for a, b in zip(hist, hist[1:]):
        d.line([world(ball_at(a)), world(ball_at(b))], fill=(150, 40, 40), width=2)
        d.line([world(tip_at(a)), world(tip_at(b))], fill=(170, 170, 170), width=2)
    for r in rows:
        if r.get("target_mm") and t - 1.0 <= r["t"] <= t:
            x, y = world(np.array(r["target_mm"]) / 1000)
            c = color(lane_of.get(r["op"], 0))
            d.ellipse([x - 3, y - 3, x + 3, y + 3], outline=c)
    aim = [p for p in plans if p["t"] <= t and p["aim_mm"]]
    if aim:
        x, y = world(np.array(aim[-1]["aim_mm"]) / 1000)
        d.line([x - 7, y - 7, x + 7, y + 7], fill=(60, 220, 90), width=3)
        d.line([x - 7, y + 7, x + 7, y - 7], fill=(60, 220, 90), width=3)
    bx, by = world(ball_at(t))
    d.ellipse([bx - 9, by - 9, bx + 9, by + 9], fill=(220, 30, 35))
    tx, ty = world(tip_at(t))
    d.ellipse([tx - 7, ty - 7, tx + 7, ty + 7], outline="white", width=3)
    # Operator lanes: last 6 s, one row per operator slot.
    LX, LY, LW, LH = 90, 400, 1170, 260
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
    err = np.linalg.norm((tip_at(t) - ball_at(t))[1:]) * 1000
    clock = max(0.0, t - first_cmd)
    d.text(
        (10, H - 44),
        f"t = {clock:5.1f} s    commands {len(recent):2d} Hz    arm replans {len(planned):2d} Hz    ball-tip distance {err:4.0f} mm",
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
