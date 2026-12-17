"""One request per invocation. Run a copy inside the live operator directory."""

import json
import os
import shutil
import subprocess
import sys
import time
import uuid
from pathlib import Path

root = Path(__file__).resolve().parent


def publish(result=None):
    """Best-effort panel feed on the client side, outside the motor loop."""
    history = root / "history.json"
    try:
        rows = json.loads(history.read_text()) if history.exists() else []
        rows = [r for r in rows if r["id"] != name][-2:]
        if result and result.get("image"):
            for frame in ("view", "jaws"):
                shutil.copyfile(root / f"{frame}.jpg", root / f"{name}-{frame}.jpg")
        rows.append(
            dict(
                id=name,
                cmd=req["cmd"],
                state="pending"
                if result is None
                else "rejected"
                if result.get("error")
                else "done",
            )
        )
        draft = history.with_suffix(".tmp")
        draft.write_text(json.dumps(rows))
        os.replace(draft, history)
    except (OSError, ValueError, KeyError, TypeError):
        pass


session = root / "ready"
if not session.is_file():
    raise SystemExit("No running operator session")
name = uuid.uuid4().hex
tmp = root / name
req = dict(session=session.read_text(), id=name, cmd=sys.argv[1:], sent=time.monotonic())
tmp.write_text(json.dumps(req))
try:
    os.link(tmp, root / "next")
except FileExistsError:
    raise SystemExit("Controller already has a pending action")
finally:
    tmp.unlink()
publish()
reply = root / (name + ".json")
until = time.monotonic() + 70
while not reply.exists():
    if time.monotonic() > until or not session.exists() and not reply.exists():
        publish({"error": "timeout"})
        raise SystemExit("No reply. Check status before issuing another command.")
    time.sleep(0.05)
data = json.loads(reply.read_text())
print(json.dumps(data), flush=True)
if data.get("image"):
    subprocess.run(
        [
            "ffmpeg",
            "-v",
            "error",
            "-y",
            "-i",
            str(root / "current.jpg"),
            "-vf",
            "scale=1024:-2",
            "-q:v",
            "2",
            str(root / "view.jpg"),
            "-vf",
            "crop=820:680:550:210",
            "-q:v",
            "2",
            str(root / "jaws.jpg"),
        ],
        check=True,
    )
publish(data)
