"""One local MCP tool per supervised session. Only the controller owns USB."""

import asyncio
import base64
import json
import os
import time
import uuid
from contextlib import suppress
from io import BytesIO
from pathlib import Path

from mcp.server.fastmcp import FastMCP
from mcp.types import CallToolResult, ImageContent, TextContent
from PIL import Image

server = FastMCP("yam", log_level="WARNING")
# This operator's last reply. Several operators can share one controller, so each
# answers its own latest frame rather than the newest frame overall.
LAST = {}
LOCK = asyncio.Lock()


def stamp(event, n, **fields):
    row = dict(t=time.monotonic(), event=event, n=n, **fields)
    with suppress(OSError), open("mcp.jsonl", "a") as log:
        print(json.dumps(row), file=log)


def publish(key, cmd, state):
    """Best-effort panel feed outside the motor loop."""
    history = Path("history.json")
    try:
        rows = json.loads(history.read_text()) if history.exists() else []
        rows = [r for r in rows if r["id"] != key][-2:]
        rows.append(dict(id=key, cmd=cmd, state=state))
        draft = history.with_suffix(".tmp")
        draft.write_text(json.dumps(rows))
        os.replace(draft, history)
    except (OSError, ValueError, KeyError, TypeError):
        pass


async def request(view, cmd):
    key = uuid.uuid4().hex
    req = dict(view=view, id=key, cmd=cmd, sent=time.monotonic(), op=os.environ.get("YAM_OPERATOR"))
    packet = json.dumps(req).encode()
    if len(packet) > 1024:
        raise ValueError("Command too long")
    tmp = Path(key)
    tmp.write_bytes(packet)
    try:
        # Another operator's command may hold the slot for a moment.
        until = time.monotonic() + 0.5
        while True:
            try:
                os.link(tmp, "next")
                break
            except FileExistsError:
                if time.monotonic() > until:
                    raise RuntimeError("Controller already has a pending action") from None
                await asyncio.sleep(0.003)
    finally:
        tmp.unlink()
    publish(key, cmd, "pending")
    reply = Path(key + ".json")
    until = time.monotonic() + 70
    while not reply.exists():
        if time.monotonic() > until or not Path("ready").exists() and not reply.exists():
            publish(key, cmd, "rejected")
            raise RuntimeError("No reply. Stop and check status.")
        await asyncio.sleep(0.003)
    data = json.loads(reply.read_text())
    publish(key, cmd, "rejected" if data["error"] else "done")
    return key, data


def shrink(jpeg):
    """Resize to the size the controller requested in image_size, if any."""
    size = Path("image_size")
    if not size.exists():
        return jpeg
    w, h = map(int, size.read_text().split())
    im = Image.open(BytesIO(jpeg))
    im.draft("RGB", (w, h))  # Fast DCT downscale before the exact resize.
    out = BytesIO()
    im.convert("RGB").resize((w, h), Image.BILINEAR).save(out, "JPEG", quality=85)
    return out.getvalue()


@server.tool()
async def step(action: str, n: int) -> CallToolResult:
    """Start with view and n=0. Then send one action with the last observation number n."""
    if LOCK.locked():
        raise RuntimeError("One step at a time. No command sent.")
    async with LOCK:
        return await answer(action, n)


async def answer(action, n):
    stamp("command", n, action=action)
    ready = Path("ready")
    if not ready.is_file():
        raise RuntimeError("No running operator session")
    if (action, n) == ("view", 0):
        view = ready.read_text()
        data = json.loads(Path(view + ".json").read_text())
    else:
        if n != LAST.get("n"):
            raise ValueError("Stale observation number. No command sent.")
        view, data = await request(LAST["view"], action.split())
    LAST.update(view=view, n=data["n"])
    frame = shrink(Path(data.pop("image")).read_bytes())
    result = CallToolResult(
        content=[
            TextContent(type="text", text=json.dumps(data)),
            ImageContent(
                type="image",
                mimeType="image/jpeg",
                data=base64.b64encode(frame).decode(),
                _meta={"codex/imageDetail": "original"},
            ),
        ]
    )
    stamp("observation", data["n"])
    return result


if __name__ == "__main__":
    server.run()
