"""Real-time simulated operator. Motion comes exclusively from the agent's waypoints."""

import json
import subprocess
import sys
import time
from pathlib import Path

import numpy as np

from . import fisheye
from .cell import Cell
from .tracking import destinations, plan

ROOT = Path(__file__).resolve().parents[1]


def launch(
    folder, effort, prompt, *, workspace=None, name="sol", model="gpt-6.2-sol", tier="ultrafast"
):
    workspace = workspace or folder / "agent"
    server = (
        f"mcp_servers.yam={{command='{sys.executable}',args=['-I','{ROOT}/tools/act.py'],"
        f"cwd='{workspace}',required=true,tool_timeout_sec=80,tools.step.approval_mode='approve',env={{YAM_OPERATOR='{name}'}}}}"
    )
    with (folder / f"{name}.txt").open("w") as out, (folder / f"{name}.log").open("w") as log:
        return subprocess.Popen(
            [
                "codex",
                "exec",
                "--ephemeral",
                "--skip-git-repo-check",
                "--strict-config",
                "-C",
                str(workspace),
                "-s",
                "read-only",
                "-m",
                model,
                "-c",
                f'model_reasoning_effort="{effort}"',
                "-c",
                f'service_tier="{tier}"',
                "--disable",
                "memories",
                "--disable",
                "shell_tool",
                "--disable",
                "apps",
                "--disable",
                "plugins",
                "-c",
                "agents.enabled=false",
                "--color",
                "never",
                "-c",
                server,
                prompt,
            ],
            cwd=workspace,
            stdin=subprocess.DEVNULL,
            stdout=out,
            stderr=log,
        )


def run(folder, seconds, *, arm, image_at, goal, effort, pace):
    """Show the model the scene's images. Only explicit motion commands replace a path."""
    workspace = folder / "agent"
    workspace.mkdir(parents=True)
    ready, request = workspace / "ready", workspace / "next"
    handoff = 0.25 if pace == 1 else 0.085
    planner = Cell()
    prompt = (
        (ROOT / "plans/sim.txt")
        .read_text()
        .format(
            handoff=handoff,
            duration=3.6 / pace,
            forecast="1, 2 and 3" if pace == 1 else "0.5, 1 and 1.5",
            focal=round(fisheye.FOCAL),
            width=fisheye.WIDTH,
            height=fisheye.HEIGHT,
            goal=goal,
        )
    )
    (folder / "prompt.txt").write_text(prompt)
    events = []

    def observe(key, event):
        t = arm.cell.d.time
        pts, state, point = arm.frame_state()
        chunk = arm.chunk
        image = key + "-view.jpg"
        image_at(state, pts).save(workspace / image, quality=92)
        data = dict(
            n=len(events) + 1,
            time_s=round(pts, 3),
            sampled_s=round(t, 3),
            tip_mm=(point * 1000).round(1).tolist(),
            done=t >= seconds - 0.001,
            error=event.get("error"),
            image=image,
        )
        future = [planner.pose(chunk.state(pts + dt / pace)[0])[0] for dt in (1, 2, 3)]
        data["future_tip_mm"] = (np.array(future) * 1000).round(1).tolist()
        data["remaining_s"] = round(max(0, chunk.start + chunk.seconds - pts), 2)
        events.append({**data, **event})
        print(
            data["time_s"],
            event["action"],
            event.get("error") or event.get("overlap", ""),
            flush=True,
        )
        tmp = workspace / "reply.tmp"
        tmp.write_text(json.dumps(data))
        tmp.replace(workspace / (key + ".json"))
        ready.write_text(key)
        return point

    observed = observe("initial", dict(action="view"))
    proc = launch(folder, effort, prompt)
    try:
        log = workspace / "mcp.jsonl"
        start = time.monotonic()
        while not (log.exists() and '"observation"' in log.read_text()):
            if proc.poll() is not None or time.monotonic() - start > 60:
                raise RuntimeError(f"Sol did not start. See {folder}/sol.log")
            time.sleep(0.01)
        origin = time.monotonic()
        while proc.poll() is None:
            now = time.monotonic() - origin
            arm.advance(min(now, seconds))
            if now > seconds + 30:
                raise TimeoutError("No final step")
            if not request.exists():
                time.sleep(0.005)
                continue
            req = json.loads(request.read_text())
            request.unlink()
            action = " ".join(req["cmd"])
            event = dict(action=action, arrival=now)
            if now < seconds and action != "view":
                try:
                    if req["view"] != ready.read_text():
                        raise ValueError("Stale view")
                    splice = now + handoff
                    points = destinations(action, observed)
                    if splice < seconds:
                        new = plan(planner, arm.chunk, splice, points, pace=pace)
                        event["planning_s"] = time.monotonic() - origin - now
                        if time.monotonic() - origin > splice:
                            raise ValueError("Missed handoff")
                        event.update(
                            splice=splice,
                            end=splice + new.seconds,
                            overlap=bool(splice < arm.chunk.start + arm.chunk.seconds),
                        )
                        arm.advance(splice)
                        arm.chunk = new
                except ValueError as exc:
                    event["error"] = str(exc)
            reply = min(now + (0.55 if pace == 1 else handoff), seconds)
            time.sleep(max(0, origin + reply - time.monotonic()))
            arm.advance(reply)
            observed = observe(req["id"], event)
            if events[-1]["done"]:
                proc.wait(timeout=30)
                break
        if proc.returncode or not events[-1]["done"]:
            raise RuntimeError(f"Sol exited early. See {folder}/sol.log")
    finally:
        ready.unlink(missing_ok=True)
        if proc.poll() is None:
            proc.terminate()
            proc.wait(timeout=10)
        (folder / "events.json").write_text(json.dumps(events, indent=2))
