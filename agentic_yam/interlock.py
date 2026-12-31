"""Fail closed on stop request, stale UI heartbeat, or missing status directory."""

import os
import time
from contextlib import contextmanager

from .camera import TOOLS

PANEL = TOOLS / "panel"


def stopped(folder=PANEL):
    try:
        if (folder / "STOP").exists():
            return True
        t = float((folder / "heartbeat").read_text())
        return not 0 <= time.monotonic() - t < 0.20
    except (ValueError, OSError):
        return True


def stop_reason(folder=PANEL):
    """Tell a pressed button from a panel that went quiet. Read it before latching."""
    if (folder / "STOP").exists():
        return "STOP pressed"
    try:
        age = time.monotonic() - float((folder / "heartbeat").read_text())
        return f"Panel silent for {age:.2f} s"
    except (ValueError, OSError):
        return "Panel not running"


def label(message, folder=PANEL):
    path = folder / "status.new"
    path.write_text(message)
    os.replace(path, folder / "status")


@contextmanager
def session(folder=PANEL):
    """Tell the panel that a controller owns the arm. Without one, Resume only clears the stop."""
    path = folder / "session"
    path.write_text(str(os.getpid()))
    try:
        yield
    finally:
        path.unlink(missing_ok=True)


def latch(folder=PANEL):
    (folder / "STOP").touch()
