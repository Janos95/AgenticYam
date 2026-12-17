"""Fail closed on stop request, stale UI heartbeat, or missing status directory."""

import os
import time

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


def label(message, folder=PANEL):
    path = folder / "status.new"
    path.write_text(message)
    os.replace(path, folder / "status")


def latch(folder=PANEL):
    (folder / "STOP").touch()
