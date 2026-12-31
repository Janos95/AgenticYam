"""One local MCP tool per supervised session. Only the controller owns USB."""

import asyncio
import base64
import json
import os
import time
import uuid
from contextlib import suppress
from pathlib import Path

from mcp.server.fastmcp import FastMCP
from mcp.types import CallToolResult, ImageContent, TextContent

server = FastMCP("yam", log_level="WARNING")


def stamp(event, n, **fields):
    row = dict(t=time.monotonic(), event=event, n=n, **fields)
    with suppress(OSError), open("mcp.jsonl", "a") as log:
        print(json.dumps(row), file=log)


def publish(key, cmd, state, **more):
    """Best-effort panel feed outside the motor loop."""
    history = Path("history.json")
    try:
        rows = json.loads(history.read_text()) if history.exists() else []
        rows = [r for r in rows if r["id"] != key][-2:]
        rows.append(dict(id=key, cmd=cmd, state=state, **more))
        draft = history.with_suffix(".tmp")
        draft.write_text(json.dumps(rows))
        os.replace(draft, history)
    except (OSError, ValueError, KeyError, TypeError):
        pass


async def request(view, cmd):
    key = uuid.uuid4().hex
    req = dict(view=view, id=key, cmd=cmd, sent=time.monotonic())
    packet = json.dumps(req).encode()
    if len(packet) > 1024:
        raise ValueError("Command too long")
    tmp = Path(key)
    tmp.write_bytes(packet)
    try:
        os.link(tmp, "next")
    except FileExistsError:
        raise RuntimeError("Controller already has a pending action") from None
    finally:
        tmp.unlink()
    publish(key, cmd, "pending")
    reply = Path(key + ".json")
    until = time.monotonic() + 600
    while not reply.exists():
        if Path("paused").exists():  # Stopped at the panel. Wait for Resume or Back to home.
            until = time.monotonic() + 600
        if time.monotonic() > until or not Path("ready").exists() and not reply.exists():
            publish(key, cmd, "rejected")
            raise RuntimeError("No reply. Stop and check status.")
        await asyncio.sleep(0.005)
    data = json.loads(reply.read_text())
    publish(key, cmd, "rejected" if data["error"] else "done")
    return data


async def scene(n):
    """The second camera's first image taken after this reply arrived, or None."""
    path = Path("scene.jpg")
    since = time.time()
    while time.time() < since + 3:
        with suppress(OSError):
            if path.stat().st_mtime > since:
                image = path.read_bytes()
                draft = Path("scene.draft")
                draft.write_bytes(image)
                os.replace(draft, f"scene-{n:03}.jpg")  # The panel shows it too.
                return image
        await asyncio.sleep(0.005)
    return None


def picture(jpeg):
    return ImageContent(
        type="image",
        mimeType="image/jpeg",
        data=base64.b64encode(jpeg).decode(),
        _meta={"codex/imageDetail": "original"},
    )


@server.tool()
async def step(action: str, n: int) -> CallToolResult:
    """Start with view and n=0. Then send one action with the last observation number n."""
    stamp("command", n, action=action)
    ready = Path("ready")
    if not ready.is_file():
        raise RuntimeError("No running operator session")
    view = ready.read_text()
    data = json.loads(Path(view + ".json").read_text())
    key = None
    if (action, n) != ("view", 0):
        if n != data["n"]:
            raise ValueError("Not executed: n is not the latest observation number.")
        data = await request(view, action.split())
        key = data["image"].removesuffix("-view.jpg")
    frame = Path(data.pop("image")).read_bytes()
    content = [picture(frame)]
    if Path("scene.jpg").exists():
        second = await scene(data["n"])
        if second:
            content.append(picture(second))
            if key:  # Show it on the panel with the wrist image of the same step.
                state = "rejected" if data["error"] else "done"
                publish(key, action.split(), state, scene=f"scene-{data['n']:03}.jpg")
        else:
            data["fixed_camera"] = "no image"
    content.insert(0, TextContent(type="text", text=json.dumps(data)))
    stamp("observation", data["n"])
    return CallToolResult(content=content)


if __name__ == "__main__":
    server.run()
