"""Replay client replies in temporary folders. No camera or arm access."""

import json
import shutil
import subprocess
import sys
import time

from PIL import Image

from agentic_yam.live import new_workspace


def test_client_observation_history(tmp_path):
    if not shutil.which("ffmpeg"):
        import pytest

        pytest.skip("No ffmpeg for client images")
    folder = new_workspace(tmp_path)
    (folder / "ready").write_text("session")
    for n, cmd in enumerate(["view", "roll -45", "move -345 67 300 45 -20 10", "close", "open"]):
        Image.new("RGB", (1920, 1080), (50 * n, 5, 85)).save(folder / "current.jpg")
        with subprocess.Popen(
            [sys.executable, "act.py", *cmd.split()], cwd=folder, stdout=subprocess.PIPE
        ) as client:
            deadline = time.monotonic() + 4
            while time.monotonic() < deadline:
                if (folder / "next").exists() and (folder / "history.json").exists():
                    history = json.loads((folder / "history.json").read_text())
                    if history[-1]["state"] == "pending":
                        break
                time.sleep(0.01)
            else:
                client.kill()
                raise AssertionError("Command never entered pending state")
            req = json.loads((folder / "next").read_text())
            (folder / "next").unlink()
            assert history[-1]["cmd"] == req["cmd"] == cmd.split()
            out = {"image": "view.jpg", "error": "Rejected" if n == 3 else None}
            (folder / "reply").write_text(json.dumps(out))
            (folder / "reply").rename(folder / (req["id"] + ".json"))
            assert json.loads(client.communicate(timeout=5)[0]) == out
            assert client.returncode == 0
        rows = json.loads((folder / "history.json").read_text())
        for key in ["jaws", "view"]:
            assert (folder / (req["id"] + "-" + key + ".jpg")).read_bytes() == (
                folder / (key + ".jpg")
            ).read_bytes()
    assert [row["cmd"][0] for row in rows] == ["move", "close", "open"]
    assert [row["state"] for row in rows] == ["done", "rejected", "done"]
