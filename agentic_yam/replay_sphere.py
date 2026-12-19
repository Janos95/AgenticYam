"""Render measured simulation state and the exact wrist frames sent to Sol."""

import argparse
import json
import subprocess
from functools import lru_cache
from pathlib import Path

import numpy as np
from PIL import Image, ImageDraw, ImageFont

from .sphere import View, phase, target

FPS = 24
INK = "#101c2a"
WHITE = "#f1f6fa"
MUTED = "#a2b4c7"
TEAL = "#55ebce"
RED = "#ff6265"


@lru_cache
def font(size, bold=False):
    return ImageFont.truetype("/System/Library/Fonts/HelveticaNeue.ttc", size, index=int(bold))


def render(folder, stats_only=False):
    events = json.loads((folder / "events.json").read_text())
    run = np.load(folder / "run.npz")
    history = run["history"]
    rate = int(run.get("target_speed", 1))
    t = history[:, 0]
    tips = history[:, -3:]
    reverse_at = float(run.get("reverse_at", 0))
    trajectory = phase(t, rate, reverse_at)
    goals = target(trajectory)
    err = np.linalg.norm(tips - goals, axis=1) * 1000
    speed = np.linalg.norm(np.diff(tips, axis=0), axis=1) / np.diff(t) * 1000
    # In an assisted run camera updates can be more frequent than Sol actions.
    servo = folder / "servo.json"
    updates = json.loads(servo.read_text()) if servo.exists() else events
    plans = [e for e in updates if "end" in e]
    mode = "Direct XYZ"
    if servo.exists():
        mode = "Optical flow"
    elif any("estimate_mm" in e for e in events):
        mode = "Predictor"
    model = f"Sol 6.2 Ultrafast    ·    {mode}"
    first = plans[0]["splice"] if plans else 0
    duration = round(t[-1] + t[1], 3)
    print(
        f"{duration}s, {len(plans)} plans, {sum(e['overlap'] for e in plans)} overlaps, "
        f"{sum(bool(e.get('error')) for e in updates)} rejected. Median error {np.median(err):.1f} mm, "
        f"p90 {np.percentile(err, 90):.1f} mm. Moving >1 mm/s after first plan "
        f"{(speed[t[1:] > first] > 1).mean():.1%}",
        flush=True,
    )
    latencies = [
        e["splice"] - (e["pts"] if "pts" in e else events[i - 1]["time_s"])
        for i, e in enumerate(updates)
        if "end" in e
    ]
    if len(plans) > 1:
        print(
            f"Median plan interval {np.median(np.diff([e['splice'] for e in plans])):.3f} s, "
            f"frame to plan {np.median(latencies):.3f} s, average tip speed {speed.mean():.1f} mm/s"
        )
    if stats_only:
        return
    view = View(960, 648, False)

    def projection(arr):
        return np.array([1200, 558]) + (arr[:, 1:] - [0.09, 0.25]) * [1220, -1220]

    def at(s):
        return 150 + 880 * s / duration

    traces = [(projection(goals), RED), (projection(tips), TEAL)]
    wrist = None
    encoder = subprocess.Popen(
        [
            "ffmpeg",
            "-y",
            "-v",
            "error",
            "-f",
            "rawvideo",
            "-pix_fmt",
            "rgb24",
            "-s",
            "1440x810",
            "-r",
            str(FPS),
            "-i",
            "-",
            "-c:v",
            "libx264",
            "-crf",
            "17",
            "-preset",
            "veryfast",
            "-pix_fmt",
            "yuv420p",
            "-movflags",
            "+faststart",
            str(folder / "tracking.mp4"),
        ],
        stdin=subprocess.PIPE,
    )
    try:
        for frame in range(round(FPS * duration)):
            now = frame / FPS
            i = max(0, t.searchsorted(now + 1e-7) - 1)
            e = next(evt for evt in reversed(events) if evt.get("sampled_s", evt["time_s"]) <= now)
            if wrist != e["image"]:
                wrist = e["image"]
                with Image.open(folder / "agent" / wrist) as photo:
                    size = photo.size
                    inset = photo.resize(
                        (432, round(432 * photo.height / photo.width)), Image.Resampling.LANCZOS
                    )
            canvas = Image.new("RGB", (1440, 810), INK)
            canvas.paste(view.frame(history[i, 1:9], trajectory[i]), (0, 72))
            canvas.paste(inset, (984, 72))
            d = ImageDraw.Draw(canvas)

            def label(x, y, s, size=20, color=WHITE, bold=False, anchor="lm"):
                d.text((x, y), s, font=font(size, bold), fill=color, anchor=anchor)

            label(32, 36, f"YAM  /  Sphere tracking  ·  {rate}×", 28, WHITE, True)
            label(928, 36, model, 20, MUTED, anchor="rm")
            label(984, 36, "Sol’s last wrist image", 21, WHITE, True)
            label(1416, 36, f"{e['time_s']:.1f} s", 20, MUTED, anchor="rm")
            if size == (1920, 1080):
                action = e["action"]
                if d.textlength(action, font=font(18)) > 320:
                    action = action.split()[0] + " …"
                label(984, 346, action, 18, MUTED)
                label(1416, 346, f"{speed[max(i - 1, 0)]:.0f} mm/s", 18, TEAL, True, "rm")
            label(984, 401, "3D error", 21, WHITE, True)
            label(1416, 398, f"{err[i]:.0f} mm", 34, WHITE, True, "rm")
            d.line((984, 431, 1416, 431), fill="#314456", width=2)
            for x in range(1017, 1410, 61):
                d.line((x, 456, x, 656), fill="#203244")
            for y in range(466, 670, 46):
                d.line((999, y, 1401, y), fill="#203244")
            for coords, color in traces:
                track = coords[max(0, i - 4000) : i : 12]
                if len(track) > 1:
                    d.line([tuple(pt) for pt in track], fill=color, width=3)
                x, y = coords[i]
                d.ellipse((x - 8, y - 8, x + 8, y + 8), fill=color, outline=INK, width=2)
            for x, color, s in [(984, RED, "Sphere"), (1108, TEAL, "Fingertips")]:
                d.ellipse((x, 686, x + 12, 698), fill=color)
                label(x + 20, 692, s, 18)
            label(1416, 692, "Y–Z  /  8 s", 17, MUTED, anchor="rm")
            active = [a for a in plans if a["splice"] <= now]
            label(32, 765, f"{now:04.1f} s", 24, WHITE, True)
            d.line((150, 764, 1030, 764), fill="#35475b", width=5)
            for a in active:
                d.line((at(a["splice"]), 764, at(min(now, a["end"])), 764), fill=TEAL, width=5)
            for a in active:
                x = at(a["splice"])
                d.line((x, 753, x, 775), fill=WHITE, width=2)
            if reverse_at and now >= reverse_at:
                d.line((at(reverse_at), 745, at(reverse_at), 783), fill=RED, width=4)
                if now < reverse_at + 2:
                    d.rounded_rectangle((25, 94, 297, 144), 10, fill=INK)
                    label(46, 119, "Target reversed", 23, RED, True)
            x = at(now)
            d.ellipse((x - 6, 758, x + 6, 770), fill=WHITE)
            recent = next((a for a in reversed(updates) if a.get("arrival", 1e6) <= now), None)
            status = "Waiting for plan"
            if active:
                last = active[-1]
                status = f"Plan {len(active):02d}   /   " + (
                    "Blending"
                    if last["overlap"] and now - last["splice"] < 0.7
                    else "Moving"
                    if now < last["end"]
                    else "Holding"
                )
            if recent and recent.get("error") and now - recent["arrival"] < 1:
                status = "Update rejected"
            label(1416, 765, status, 22, TEAL if "rejected" not in status else RED, True, "rm")
            if frame == FPS * 5:
                canvas.save(folder / "preview.jpg", quality=96)
            encoder.stdin.write(canvas.tobytes())
    finally:
        view.close()
        encoder.stdin.close()
        if encoder.wait():
            raise RuntimeError("Video encoder failed")


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("folder", type=Path)
    parser.add_argument("--stats-only", action="store_true")
    args = parser.parse_args()
    render(args.folder, args.stats_only)
