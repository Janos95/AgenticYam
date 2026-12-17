"""ELP via AVFoundation. Device timestamps and CAN reads use host monotonic time."""

import struct
import subprocess
import threading
import time
from contextlib import contextmanager
from pathlib import Path

TOOLS = Path(__file__).resolve().parents[1] / ".local"
HEADER = struct.Struct("<dI")


class Camera:
    def __init__(self, folder=None):
        self.folder = folder
        self.times = []
        self.latest = None
        self.proc = None
        self.error = None

    def _read(self):
        try:
            while h := self.proc.stdout.read(HEADER.size):
                pts, n = HEADER.unpack(h)
                if not 0 < n <= 10_000_000:
                    raise ValueError("Invalid frame length")
                jpeg = self.proc.stdout.read(n)
                arrived = time.monotonic()
                if (
                    len(jpeg) != n
                    or not jpeg.startswith(b"\xff\xd8")
                    or not jpeg.endswith(b"\xff\xd9")
                ):
                    raise ValueError("Invalid JPEG")
                if self.folder:
                    (self.folder / f"{len(self.times):04}.jpg").write_bytes(jpeg)
                self.latest = jpeg
                self.times.append((pts, arrived))
        except Exception as exc:
            self.error = exc

    def check(self):
        if self.error:
            raise RuntimeError("Camera read failed") from self.error
        if (
            not self.times
            or self.proc.poll() is not None
            or not -0.01 < time.monotonic() - self.times[-1][0] < 0.30
        ):
            raise RuntimeError("Wrist camera stalled or unavailable")

    @contextmanager
    def stream(self):
        self.proc = subprocess.Popen([TOOLS / "wrist"], stdout=subprocess.PIPE)
        reader = threading.Thread(target=self._read, daemon=True)
        reader.start()
        try:
            end = time.monotonic() + 8
            while (
                len(self.times) < 15
                and time.monotonic() < end
                and self.proc.poll() is None
                and self.error is None
            ):
                time.sleep(0.02)
            self.check()
            yield self
        finally:
            self.proc.terminate()
            try:
                self.proc.wait(2)
            except subprocess.TimeoutExpired:
                self.proc.kill()
                self.proc.wait()
            reader.join(2)
            self.proc.stdout.close()
            if self.folder:
                (self.folder / "frames.csv").write_text(
                    "frame,pts_s,arrival_s\n"
                    + "".join(f"{i},{t:.6f},{a:.6f}\n" for i, (t, a) in enumerate(self.times))
                )


def still(path):
    path = Path(path)
    path.parent.mkdir(parents=True, exist_ok=True)
    with Camera().stream() as cam:
        path.write_bytes(cam.latest)
    print(path)


def replay(folder):
    """Preserve acquisition intervals, including dropped frames, in a cropped MP4."""
    import csv
    import math

    folder = Path(folder)
    with (folder / "frames.csv").open() as src:
        frames = list(csv.DictReader(src))
    if len(frames) < 2:
        raise ValueError("No frame sequence")
    # The first prototype stored only ffmpeg arrival times.
    clock = "pts_s" if "pts_s" in frames[0] else "monotonic_s"
    with (folder / "sequence.txt").open("w") as timeline:
        for i, entry in enumerate(frames):
            if i != int(entry["frame"]):
                raise ValueError("Missing frame")
            print(f"file '{i:04d}.jpg'\noption framerate 1000", file=timeline)
            if i + 1 < len(frames):
                dt = float(frames[i + 1][clock]) - float(entry[clock])
                if not math.isfinite(dt) or not 0 < dt < 2:
                    raise ValueError("Unexpected camera time interval")
                print(f"duration {dt:.6f}", file=timeline)
    subprocess.run(
        [
            "ffmpeg",
            "-nostdin",
            "-loglevel",
            "error",
            "-y",
            "-f",
            "concat",
            "-safe",
            "0",
            "-i",
            "sequence.txt",
            "-vf",
            "crop=1536:580:192:470,fps=30,format=yuv420p",
            "-c:v",
            "libx264",
            "-crf",
            "17",
            "-movflags",
            "+faststart",
            "travel.mp4",
        ],
        cwd=folder,
        check=True,
    )
    print(folder / "travel.mp4")
