"""Exercise the operator's actual stdio connection with synthetic frames."""

import asyncio
import base64
import io
import json
import subprocess
import sys
from pathlib import Path

from mcp import ClientSession, StdioServerParameters
from mcp.client.stdio import stdio_client
from PIL import Image

from agentic_yam.live import Live, new_workspace


def test_client_observation_history(tmp_path):
    folder = new_workspace(tmp_path)
    script = Path(__file__).resolve().parents[1] / "tools" / "act.py"
    params = StdioServerParameters(command=sys.executable, args=["-I", str(script)], cwd=folder)

    def reply(key, n):
        name = f"{key}-view.jpg"
        Image.new("RGB", (1920, 1080), (35 * n, 5, 85)).save(folder / name)
        data = dict(n=n, image=name, error="Table clearance" if n == 4 else None)
        (folder / "reply").write_text(json.dumps(data))
        (folder / "reply").rename(folder / f"{key}.json")
        (folder / "ready").write_text(key)
        return (folder / name).read_bytes()

    def check(result, n, image):
        assert not result.isError
        text, frame = result.content
        assert json.loads(text.text) == dict(n=n, error="Table clearance" if n == 4 else None)
        assert frame.meta == {"codex/imageDetail": "original"}
        assert frame.mimeType == "image/jpeg" and base64.b64decode(frame.data) == image
        assert Image.open(io.BytesIO(image)).size == (1920, 1080)

    async def run():
        async with stdio_client(params) as (read, write), ClientSession(read, write) as session:
            await session.initialize()
            assert [t.name for t in (await session.list_tools()).tools] == ["step"]

            async def step(cmd, n):
                return await session.call_tool("step", {"action": cmd, "n": n})

            initial = reply("initial", 1)
            check(await step("view", 0), 1, initial)
            for n, cmd in enumerate(["roll -45", "move -345 67 300 45 -20 10", "close", "open"], 1):
                pending = asyncio.create_task(step(cmd, n))
                async with asyncio.timeout(3):
                    while not (folder / "next").exists():
                        await asyncio.sleep(0.01)
                req = json.loads((folder / "next").read_text())
                assert req["cmd"] == cmd.split()
                assert (await step("open", n)).isError
                assert json.loads((folder / "next").read_text()) == req
                image = reply(req["id"], n + 1)
                (folder / "next").unlink()
                check(await pending, n + 1, image)
                assert (await step("open", n)).isError
                assert not (folder / "next").exists()
            (folder / "ready").unlink()
            assert (await step("open", 5)).isError

    asyncio.run(run())
    rows = json.loads((folder / "history.json").read_text())
    assert [row["cmd"][0] for row in rows] == ["move", "close", "open"]
    assert [row["state"] for row in rows] == ["done", "rejected", "done"]

    Live(None, None, tmp_path, None, folder).save()
    events = [json.loads(line) for line in (tmp_path / "mcp.jsonl").read_text().splitlines()]
    assert all(a["t"] <= b["t"] for a, b in zip(events, events[1:]))
    assert [e["n"] for e in events if e["event"] == "observation"] == [1, 2, 3, 4, 5]
    assert [e.get("action") for e in events[:3]] == ["view", None, "roll -45"]
    assert events[-1]["event"] == "command"  # No observation after shutdown.


def test_operator_launch_waits_for_ready(monkeypatch, tmp_path):
    import threading

    from agentic_yam import live

    workspace = new_workspace(tmp_path)
    started = threading.Event()
    calls = []

    def run(cmd, **kwargs):
        calls.append(cmd)
        started.set()
        return subprocess.CompletedProcess(cmd, 0)

    monkeypatch.setattr(live.shutil, "which", lambda name: name == "claude")
    monkeypatch.setattr(live, "stopped", lambda: False)
    monkeypatch.setattr(live.subprocess, "run", run)
    task = "A goal with spaces"
    gate = live.prepare_operator(workspace, tmp_path, task, "claude-opus-5-6")
    assert not started.wait(0.05)
    gate.set()
    assert started.wait(2)
    assert calls == [[live.TOOLS.parent / "tools/operator.sh", workspace, task, "claude-opus-5-6"]]


def test_second_camera(tmp_path):
    """The reply carries a phone image from after the arm settled, or says there is none."""
    import threading
    import time

    folder = new_workspace(tmp_path)
    script = Path(__file__).resolve().parents[1] / "tools" / "act.py"
    params = StdioServerParameters(command=sys.executable, args=["-I", str(script)], cwd=folder)
    (folder / "wrist.jpg").write_bytes(b"wrist")
    (folder / "key.json").write_text(json.dumps(dict(n=1, image="wrist.jpg", error=None)))
    (folder / "ready").write_text("key")
    (folder / "scene.jpg").write_bytes(b"before")

    def refresh():
        time.sleep(1)
        (folder / "scene.tmp").write_bytes(b"after")
        (folder / "scene.tmp").rename(folder / "scene.jpg")

    async def run():
        async with stdio_client(params) as (read, write), ClientSession(read, write) as session:
            await session.initialize()
            first = asyncio.create_task(session.call_tool("step", {"action": "view", "n": 0}))
            threading.Thread(target=refresh).start()
            text, *images = (await first).content
            assert [base64.b64decode(i.data) for i in images] == [b"wrist", b"after"]
            assert "fixed_camera" not in json.loads(text.text)
            text, *images = (await session.call_tool("step", {"action": "view", "n": 0})).content
            assert [base64.b64decode(i.data) for i in images] == [b"wrist"]
            assert json.loads(text.text)["fixed_camera"] == "no image"
            # An action's two images belong to the same step on the panel.
            pending = asyncio.create_task(session.call_tool("step", {"action": "close", "n": 1}))
            async with asyncio.timeout(3):
                while not (folder / "next").exists():
                    await asyncio.sleep(0.01)
            key = json.loads((folder / "next").read_text())["id"]
            (folder / f"{key}-view.jpg").write_bytes(b"closed")
            data = dict(n=2, image=f"{key}-view.jpg", error=None)
            (folder / "reply").write_text(json.dumps(data))
            (folder / "reply").rename(folder / f"{key}.json")
            threading.Thread(target=refresh).start()
            assert len((await pending).content) == 3
            rows = json.loads((folder / "history.json").read_text())
            assert rows == [dict(id=key, cmd=["close"], state="done", scene="scene-002.jpg")]

    asyncio.run(run())
    assert (folder / "scene-001.jpg").read_bytes() == b"after"
    Live(None, None, tmp_path, None, folder).save()
    assert (tmp_path / "scene-001.jpg").exists()


def test_prompt_mentions_only_the_cameras_in_use(tmp_path):
    import os

    folder = new_workspace(tmp_path)
    (folder / "ready").write_text("key")
    (tmp_path / "codex").write_text("#!/bin/sh\ncat\n")
    (tmp_path / "codex").chmod(0o755)
    script = Path(__file__).resolve().parents[1] / "tools" / "operator.sh"
    env = dict(os.environ, PATH=f"{tmp_path}:{os.environ['PATH']}")
    task = r"Say \1 & 'done'"

    def prompt():
        cmd = [script, folder, task, "gpt-6.3-astra"]
        return subprocess.run(cmd, env=env, capture_output=True, text=True, check=True).stdout

    alone = prompt()
    assert f"\nTask: {task}\n" in alone and "second image" not in alone and "[phone]" not in alone
    (folder / "scene.jpg").touch()
    both = prompt()
    assert "\nEach reply also has a second image" in both and "[phone]" not in both
