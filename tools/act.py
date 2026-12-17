"""One request per invocation. Run a copy inside the live operator directory."""

import json
import os
import subprocess
import sys
import time
import uuid
from pathlib import Path

root = Path(__file__).resolve().parent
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
reply = root / (name + ".json")
until = time.monotonic() + 70
while not reply.exists():
    if time.monotonic() > until or not session.exists() and not reply.exists():
        raise SystemExit("No reply. Check status before issuing another command.")
    time.sleep(0.05)
data = json.loads(reply.read_text())
print(json.dumps(data), flush=True)
if data.get("image"):
    subprocess.run(
        [
            "/opt/homebrew/bin/ffmpeg",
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
