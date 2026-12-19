"""One ELP capture for the panel, exposure meter and supervised controller."""

import os
import select
import socket
import struct
import subprocess
import sys
import threading
import time
from contextlib import contextmanager
from pathlib import Path

TOOLS = Path(__file__).resolve().parents[1] / ".local"
SOCKET = TOOLS / "panel" / "wrist.sock"
HEADER = struct.Struct("<dI")


class CameraLost(RuntimeError):
    pass


def read_exact(stream, size, timeout=1.0):
    # Raw pipes and sockets only. Even a partial frame must time out.
    end = time.monotonic() + timeout
    buf = bytearray()
    while len(buf) < size:
        if not select.select([stream], [], [], max(0, end - time.monotonic()))[0]:
            raise TimeoutError("No wrist data")
        chunk = os.read(stream.fileno(), size - len(buf))
        if not chunk:
            raise EOFError("Wrist stream ended")
        buf.extend(chunk)
    return bytes(buf)


@contextmanager
def source(shared):
    if shared:
        with socket.socket(socket.AF_UNIX) as sock:
            sock.settimeout(1)
            sock.connect(str(SOCKET))
            sock.setblocking(True)
            yield sock
    else:
        with subprocess.Popen([TOOLS / "wrist"], stdout=subprocess.PIPE, bufsize=0) as proc:
            try:
                yield proc.stdout
            finally:
                proc.kill()


class Camera:
    def __init__(self, folder=None):
        self.folder = folder
        self.times = []
        self.frame = (0.0, None)
        self.done = threading.Event()

    @property
    def latest(self):
        return self.frame[1]

    def _read(self, shared, owner=False):
        while not self.done.is_set():
            try:
                with source(shared) as stream:
                    timeout = 4
                    while not self.done.is_set():
                        pts, n = HEADER.unpack(read_exact(stream, HEADER.size, timeout))
                        timeout = 1
                        if not 0 < n <= 10_000_000:
                            raise ValueError("Invalid frame length")
                        jpeg = read_exact(stream, n)
                        now = time.monotonic()
                        if not jpeg.startswith(b"\xff\xd8") or not jpeg.endswith(b"\xff\xd9"):
                            raise ValueError("Invalid JPEG")
                        if pts <= self.frame[0] or not -0.01 < now - pts < 0.30:
                            raise ValueError("Stale camera timestamp")
                        if self.folder:
                            (self.folder / f"{len(self.times):04}.jpg").write_bytes(jpeg)
                        self.frame = pts, jpeg
                        if not owner:
                            self.times.append((pts, now))
            except (EOFError, OSError, ValueError) as exc:
                if not self.done.is_set():
                    print(f"Wrist: {exc}. Retrying.", file=sys.stderr, flush=True)
                    self.done.wait(0.75)

    def check(self):
        if not -0.01 < time.monotonic() - self.frame[0] < 0.30 or self.latest is None:
            raise CameraLost("Wrist camera stalled or unavailable")

    @contextmanager
    def stream(self, *, owner=False):
        shared = not owner and SOCKET.exists()
        reader = threading.Thread(target=self._read, args=(shared, owner), daemon=True)
        reader.start()
        try:
            if not owner:
                end = time.monotonic() + 8
                while len(self.times) < 15 and time.monotonic() < end:
                    time.sleep(0.02)
                self.check()
            yield self
        finally:
            self.done.set()
            reader.join(5)
            if self.folder:
                (self.folder / "frames.csv").write_text(
                    "frame,pts_s,arrival_s\n"
                    + "".join(f"{i},{t:.6f},{a:.6f}\n" for i, (t, a) in enumerate(self.times))
                )


def send_frames(cam, write, period, client=False):
    last = 0
    started = time.monotonic()
    while not cam.done.wait(period):
        pts, jpeg = cam.frame
        if pts > last and time.monotonic() - pts < 0.30:
            try:
                write(HEADER.pack(pts, len(jpeg)) + jpeg)
            except OSError:
                return
            last = pts
        elif client and time.monotonic() - max(started, last) > 1:
            return


def serve(cam, server):
    while not cam.done.is_set():
        try:
            conn, _ = server.accept()
        except OSError:
            return

        def feed(client):
            with client:
                client.settimeout(1)
                send_frames(cam, client.sendall, 0.005, client=True)

        threading.Thread(target=feed, args=(conn,), daemon=True).start()


def panel():
    from .exposure import track, writer

    SOCKET.parent.mkdir(mode=0o700, exist_ok=True)
    with writer(), socket.socket(socket.AF_UNIX) as server:
        SOCKET.unlink(missing_ok=True)
        server.bind(str(SOCKET))
        try:
            SOCKET.chmod(0o600)
            server.listen()
            with subprocess.Popen([TOOLS / "stop", SOCKET.parent], stdin=subprocess.PIPE) as ui:
                with Camera().stream(owner=True) as cam:
                    threading.Thread(target=serve, args=(cam, server), daemon=True).start()
                    threading.Thread(target=track, args=(cam,), daemon=True).start()
                    threading.Thread(
                        target=send_frames, args=(cam, ui.stdin.write, 0.04), daemon=True
                    ).start()
                    ui.wait()
        finally:
            SOCKET.unlink(missing_ok=True)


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
