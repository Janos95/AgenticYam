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
        await asyncio.sleep(0.05)
    data = json.loads(reply.read_text())
    publish(key, cmd, "rejected" if data["error"] else "done")
    return data


@server.tool()
async def step(action: str, n: int) -> CallToolResult:
    """Start with view and n=0. Then send one action with the last observation number n."""
    stamp("command", n, action=action)
    ready = Path("ready")
    if not ready.is_file():
        raise RuntimeError("No running operator session")
    view = ready.read_text()
    data = json.loads(Path(view + ".json").read_text())
    if (action, n) != ("view", 0):
        if n != data["n"]:
            raise ValueError("Stale observation number. No command sent.")
        data = await request(view, action.split())
    frame = Path(data.pop("image")).read_bytes()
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
