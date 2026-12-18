"""Render a wrist replay from the measured host timing of an arm session, offline."""

import argparse
import json
import subprocess
from pathlib import Path


def render(root, speed):
    rows = json.loads((root / "timing.json").read_text())
    frames = sorted(root.glob("[0-9]" * 5 + ".jpg"))
    with (root / "replay.ffconcat").open("w") as timeline:
        for j, frame in enumerate(frames):
            if j >= len(rows) or int(frame.stem) != rows[j][0]:
                raise ValueError(f"Frame sequence disagrees with timing at {frame.name}")
            print(f"file '{frame.name}'\noption framerate 1000", file=timeline)
            if j + 1 < len(frames):
                print(f"duration {(rows[j + 1][1] - rows[j][1]) / speed:.6f}", file=timeline)
    video = root / f"wrist-{speed}x.mp4"
    filters = (
        "crop=1584:900:168:120,scale=1264:720,setsar=1,fps=30,format=yuv420p,"
        "drawbox=x=22:y=22:w=316:h=42:color=black@0.72:t=fill,"
        f"drawtext=text='YAM   /   WRIST    •    {speed}x':x=40:y=33:fontsize=21:fontcolor=white"
    )
    subprocess.run(
        [
            "ffmpeg",
            "-nostdin",
            "-v",
            "error",
            "-y",
            "-f",
            "concat",
            "-safe",
            "0",
            "-i",
            "replay.ffconcat",
            "-vf",
            filters,
            "-c:v",
            "libx264",
            "-crf",
            "18",
            "-preset",
            "veryfast",
            "-movflags",
            "+faststart",
            video.name,
        ],
        cwd=root,
        check=True,
    )
    print(f"{video} ({len(frames)} frames from {len(rows)} timing samples)")


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("folder", type=Path)
    parser.add_argument("--speed", type=int, default=4, choices=[1, 2, 4])
    args = parser.parse_args()
    render(args.folder, args.speed)
