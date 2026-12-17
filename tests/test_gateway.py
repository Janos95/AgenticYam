import json
import uuid
from types import SimpleNamespace

import numpy as np
import pytest

from agentic_yam import live, motion
from agentic_yam.cell import Cell
from agentic_yam.gateway import START, decode, prepare, route
from agentic_yam.path import DOWN, REST, clearance


def test_cartesian_limits():
    for cmd in (
        "move nan 74 215",
        "move -480 70 218",
        "delta 0 0 101",
        "park now",
        "move -320 74 120",
        "open 0",
    ):
        with pytest.raises(ValueError):
            decode(cmd.split(), START)
    assert np.allclose(decode("delta 0 0 100".split(), START), START + [0, 0, 0.1])
    assert np.allclose(decode("move -425 80 225".split(), START), [-0.425, 0.08, 0.225])
    with pytest.raises(ValueError, match="Table"):
        clearance(np.array([-0.32, 0.03, 0.14]), np.eye(3))
    with pytest.raises(ValueError, match="Workspace"):
        clearance(np.array([-0.51, 0.04, 0.22]), DOWN)


def test_session_isolation(tmp_path):
    one = live.new_workspace(tmp_path)
    (one / "view.jpg").touch()
    two = live.new_workspace(tmp_path)
    assert one != two and [p.name for p in two.iterdir()] == ["act.py"]


def test_live_loop(monkeypatch, tmp_path):
    """Run real IK, path checks, gripper state and protocol with simulated hardware."""
    clock = [0.0]

    def now():
        return clock[0]

    for module in (live, motion):
        monkeypatch.setattr(module, "time", SimpleNamespace(monotonic=now))
        monkeypatch.setattr(module, "label", lambda *args: None)
    monkeypatch.setattr(motion, "stopped", lambda: False)

    workspace = live.new_workspace(tmp_path)
    commands = [
        "view",
        "move -325 60 250",
        "close",
        "delta 20 5 -10",
        "park",
        "open",
        "delta 0 0 101",
        "park",
    ]
    ids = [uuid.uuid4().hex for _ in commands]
    pending = list(zip(ids, commands))

    class Arm:
        cell = Cell()
        t = 0.0
        q = REST.copy()
        bus = None

        def tick(self, q):
            clock[0] += 0.008
            self.t = now()
            self.q = q.copy()
            if (
                (workspace / "ready").exists()
                and pending
                and task.seq + len(pending) == len(commands) + 1
            ):
                key, cmd = pending.pop(0)
                msg = dict(session=task.session, id=key, cmd=cmd.split(), sent=now())
                (workspace / "next").write_text(json.dumps(msg))

        def freeze(self, reason):
            pytest.fail(reason)

    class Pool:
        def submit(self, fn, *args):
            result = fn(*args)
            return SimpleNamespace(done=lambda: True, result=lambda: result)

    def feedback(*args):
        return SimpleNamespace(
            position=0.83 if task.demand == motion.PINCH else motion.OPEN,
            temperature_mos=30,
            temperature_rotor=30,
            velocity=0.0,
            torque=0.0,
        )

    monkeypatch.setattr(motion.gripper, "command", feedback)
    task = live.Live(
        Arm(), SimpleNamespace(latest=b"frame", check=lambda: None), tmp_path, Pool(), workspace
    )
    task.run(prepare())
    results = [json.loads((workspace / (key + ".json")).read_text()) for key in ids]
    assert [i for i, r in enumerate(results) if r["error"]] == [4, 6]
    assert results[6]["error"] == "Rejected"
    assert set(results[0]) == {
        "n",
        "action",
        "tip_mm",
        "q",
        "tilt_deg",
        "jaw_rad",
        "error",
        "image",
    }
    assert results[3]["jaw_rad"] == 0.83
    assert np.allclose(results[3]["tip_mm"], [-305, 65, 240], atol=1)
    assert not (workspace / "ready").exists()
    assert np.allclose(task.arm.q, REST, atol=0.004)
    assert task.hand is None and task.demand == motion.OPEN


def test_return_from_workspace():
    nominal = prepare()[-1].q
    for point in ([-0.47, 0.09, 0.205], [-0.295, 0.035, 0.395]):
        there = route(nominal, [point])
        home = route(there[-1].q, [START], rest=True)
        assert np.allclose(home[-1].q, REST)
