import json
import threading
import uuid
from types import SimpleNamespace
from unittest.mock import Mock

import numpy as np
import pytest
from scipy.spatial.transform import Rotation

from agentic_yam import gateway, live, motion
from agentic_yam.cell import Cell
from agentic_yam.gateway import (
    START,
    decode,
    orientation,
    prepare,
    route,
    rpy_degrees,
    way_home,
)
from agentic_yam.path import JOINT_PACE, LEVEL, REST, TIP_PACE, VIEW, pose_goal


def roll_degrees(R):
    return float(rpy_degrees(R)[0])


def test_malformed_commands():
    for cmd in (
        "move nan 74 215",
        "home now",
        "open 0",
        "roll",
        "roll 45 10",
        "roll nan",
        "roll inf",
        "roll 90.1",
        "roll -91",
        "move 340 -14 220 15 0",
        "move 340 -14 220 91 0 0",
        "move 340 -14 220 0 -95 0",
        "move 340 -14 220 0 0 181",
        "move 340 -14 220 0 nan 0",
        "move 340 -14 220 0 0 inf",
    ):
        with pytest.raises(ValueError):
            decode(cmd.split(), START)
    assert np.allclose(decode("delta 0 0 100".split(), START), START + [0, 0, 0.1])
    assert np.allclose(decode("move 425 6 225".split(), START), [0.425, 0.006, 0.225])


def test_pose_convention():
    assert np.allclose(orientation(0), LEVEL)
    assert np.allclose(orientation(0, -90, 0)[:, 2], [0, 0, -1])
    assert np.allclose(orientation(0, 0, 90)[:, 2], [0, 1, 0])
    assert np.allclose(orientation(90)[:, 0], [0, 0, -1])
    for angles in ((-45, 12, 20), (90, -60, -15), (0, -90, 10)):
        R = orientation(*angles)
        assert np.allclose(orientation(*rpy_degrees(R)), R)
    R = orientation(25, -30, 10)
    goal = decode("delta 15 0 10 -5 10 -20".split(), START, R)
    assert np.allclose(goal, [0.36, 0.0, 0.257, 20, -20, -10])
    assert np.allclose(decode("move 360 0 257 20 -20 -10".split(), START, R), goal)
    with pytest.raises(ValueError):
        decode("delta 0 0 0 80 0 0".split(), START, R)


@pytest.mark.parametrize("sign", [-1, 1])
def test_vertical_feedback_and_delta(sign):
    pitch = sign * 90
    for roll, yaw in [(0, 0), (60, -60 * sign), (-60, 60 * sign)]:
        R = orientation(roll, pitch, yaw)
        assert np.allclose(orientation(*rpy_degrees(R)), R)
        cmd = f"delta 0 0 0 0 {-20 * sign} 0".split()
        for axis in np.vstack([np.eye(3), -np.eye(3)]):
            measured = Rotation.from_rotvec(axis * 0.001).as_matrix() @ R
            assert np.allclose(decode(cmd, START, measured), decode(cmd, START, R), atol=0.06)


def test_vertical_translate_roll_home():
    c = Cell()
    q = pose_goal("pre", [0.32, -0.064, 0.12], 1, R=orientation(0, -90, 0)).q
    q = route(q, [[0.32, -0.064, 0.117]])[-1].q
    assert np.allclose(c.pose(q)[1], orientation(0, -90, 0))
    q = route(q, [], roll=20)[-1].q
    assert np.allclose(c.pose(q)[1], orientation(20, -90, 0), atol=1e-5)
    assert np.allclose(route(q, [START], home=True)[-1].q, REST)


def test_yaw_uses_short_arc_across_wrap(monkeypatch):
    start = np.r_[START, 0, 0, 179]
    end = np.r_[START, 0, 0, -179]
    steps = []

    def segment(cell, q, a, b):
        steps.append(b[5] - a[5])
        return [(1, q)]

    monkeypatch.setattr(gateway, "_segment", segment)
    gateway._line(Cell(), REST, start, end, "orient")
    assert steps == [2]


def test_pitch_yaw_pivot_and_interrupted_home():
    c = Cell()
    q = prepare()[-1].q
    turn = route(q, [np.r_[START, 25, -30, 12]])
    for s in turn:
        p, R = c.pose(s.q)
        assert np.linalg.norm(p - START) < 0.00015
    assert np.allclose(rpy_degrees(R), [25, -30, 12], atol=0.01)
    next_q = route(s.q, [], roll=-15)[-1].q
    assert np.allclose(rpy_degrees(c.pose(next_q)[1]), [-15, -30, 12], atol=0.01)
    mid = len(turn) // 2
    cursor = turn[mid].at(q, 0.5)
    home = route(cursor, [START], home=True)
    assert np.allclose(c.pose(home[-4].q)[1], LEVEL, atol=0.001)
    assert np.allclose(home[-1].q, REST)


def test_session_isolation(tmp_path):
    one = live.new_workspace(tmp_path)
    (one / "current.jpg").touch()
    two = live.new_workspace(tmp_path)
    assert one != two and not list(two.iterdir())


def test_stale_request_replies_without_motion(monkeypatch, tmp_path):
    monkeypatch.setattr(live, "label", lambda *args: None)
    monkeypatch.setattr(live, "time", SimpleNamespace(monotonic=lambda: 10))
    folder = live.new_workspace(tmp_path)
    arm = SimpleNamespace(q=REST, t=10, cell=Cell(), resumed_at=9, hottest=30.0)
    task = live.Live(arm, SimpleNamespace(latest=b"frame"), tmp_path, None, folder)
    task.move_request = lambda cmd: pytest.fail("stale command reached motion")
    task.report("initial", ["view"])
    old = (folder / "ready").read_text()
    for sent, resumed, reason in [
        (8.9, 9, "the arm was paused"),
        (10, 9, "based on an older image"),
        (10.1, 9, "invalid send time"),
        (6, 0, "the command arrived too late"),
    ]:
        arm.resumed_at = resumed
        key = uuid.uuid4().hex
        view = old if sent == 10 else task.view_id
        msg = dict(view=view, id=key, cmd=["close"], sent=sent)
        task.handle(json.dumps(msg))
        result = json.loads((folder / f"{key}.json").read_text())
        assert result["error"] == f"Not executed: {reason}"
        assert (folder / "ready").read_text() != view


def test_absolute_wrist_roll_and_return():
    c = Cell()
    q = prepare()[-1].q
    for angle in (90, 90, -90, -35.5, 0):
        command = decode(["roll", str(angle)], START)
        steps = route(q, [], roll=command)
        if angle == -90:
            assert len(steps) == 1
            assert len(steps[0].curve.x) == 3
            assert abs(roll_degrees(c.pose(steps[0].at(q, 0.5))[1])) < 0.01
        for s in steps:
            assert s.name == "roll"
            path = [s.at(q, u) for u in np.linspace(0, 1, 501)]
            assert np.max(np.abs(np.diff(path, axis=0))) * 500 / s.seconds <= 0.235
            for sample in path:
                p, R = c.pose(sample)
                assert np.linalg.norm(p - START) < 0.00025
                assert abs(roll_degrees(R)) <= 90.01
            q = s.q
        assert roll_degrees(R) == pytest.approx(angle, abs=0.01)
        assert np.allclose(R[:, 2], [1, 0, 0], atol=1e-4)
        if angle == 90:
            assert np.allclose(R[:, 0], [0, 0, -1], atol=1e-4)


def test_home_from_partial_roll():
    c = Cell()
    start = prepare()[-1].q
    q = route(start, [[0.52, -0.014, 0.225]])[-1].q
    turn = route(q, [], roll=-90)[0]
    cursor = turn.at(q, 0.5)
    steps = route(cursor, [START], home=True)
    assert [s.name for s in steps[-4:]] == ["roll", "back", "turn", "rest"]
    for step in steps[:-4]:
        assert roll_degrees(c.pose(step.q)[1]) == pytest.approx(-45, abs=0.01)
    for step in steps[-5:-3]:
        assert np.allclose(c.pose(step.q)[0], START, atol=0.0002)
    assert abs(roll_degrees(c.pose(steps[-4].q)[1])) < 0.01
    assert np.allclose(steps[-1].q, REST)


def test_invalid_roll_paths():
    q = prepare()[-1].q
    with pytest.raises(ValueError, match="separate"):
        route(q, [START], roll=30)
    with pytest.raises(ValueError, match="Roll limit"):
        route(q, [], roll=-100)


@pytest.mark.parametrize("end", ["asked for home", "quit", "Timed out"])
def test_live_loop(monkeypatch, tmp_path, end):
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
        "move 325 -14 250",
        "close",
        "delta -20 5 -10",
        "roll 110",
        "open",
        "move 900 0 240",
        "move 395 -9 240",
        "move 485 -9 240",
        "move 520 41 202",
        "move 520 41 702",
        "roll 45",
        "move 475 26 220",
        "close",
        "roll 0",
        "delta 0 0 25",
        "move 435 6 260 15 -15 5",
        "delta 0 -4 5 -5 5 -5",
        "delta 0 5 0",
        "home",
    ]
    ids = [uuid.uuid4().hex for _ in commands]
    pending = list(zip(ids, commands))

    class Arm:
        cell = Cell()
        t = 0.0
        resumed_at = 0.0
        hottest = 30.0
        q = REST.copy()
        bus = None

        def drive(self, i, data):
            assert i == motion.gripper.ID
            return feedback()

        def tick(self, q):
            clock[0] += 0.008
            self.t = now()
            self.q = q.copy()
            if (workspace / "ready").exists() and task.seq + len(pending) == len(commands):
                assert (workspace / "next").exists(), "second request slot opened during motion"
            if (
                (workspace / "ready").exists()
                and pending
                and task.seq + len(pending) == len(commands) + 1
            ):
                key, cmd = pending.pop(0)
                msg = dict(view=task.view_id, id=key, cmd=cmd.split(), sent=now())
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
    ready = threading.Event()
    ready.finished = threading.Event()
    if end != "asked for home":
        pending.clear()
    if end == "quit":
        ready.finished.set()
    task.run(prepare(), ready)
    assert end in (tmp_path / "ended.txt").read_text()
    if end != "asked for home":
        assert (clock[0] > 900) == (end == "Timed out")
        assert np.allclose(task.arm.q, REST, atol=0.004) and task.hand is None
        return
    assert ready.is_set()
    results = [json.loads((workspace / (key + ".json")).read_text()) for key in ids]
    assert [i for i, r in enumerate(results) if r["error"]] == [4, 6, 10]
    assert results[6]["error"].startswith("IK failed")
    assert set(results[0]) == {
        "n",
        "action",
        "tip_mm",
        "q_deg",
        "roll_deg",
        "pitch_deg",
        "yaw_deg",
        "jaw_rad",
        "error",
        "image",
    }
    initial = json.loads((workspace / "initial.json").read_text())
    assert initial["joint_limits_deg"] == np.degrees(task.arm.cell.limits).round(2).tolist()
    assert initial["joint_limits_deg"][0] == [-150, 180]
    assert all(r["image"] == key + "-view.jpg" for key, r in zip(ids, results))
    assert all((workspace / r["image"]).read_bytes() == b"frame" for r in results)
    assert results[3]["jaw_rad"] == 0.83
    assert np.allclose(results[3]["tip_mm"], [305, -9, 240], atol=1)
    assert np.allclose(results[9]["tip_mm"], [520, 41, 202], atol=1)
    assert results[10]["error"]
    assert np.allclose(results[10]["tip_mm"], results[9]["tip_mm"], atol=0.1)
    assert np.allclose(results[11]["tip_mm"], results[9]["tip_mm"], atol=0.25)
    assert all(r["roll_deg"] == pytest.approx(45, abs=0.15) for r in results[11:14])
    assert results[14]["roll_deg"] == pytest.approx(0, abs=0.15)
    assert all(r["jaw_rad"] == 0.83 for r in results[13:])
    for i, expected in [(16, [15, -15, 5]), (17, [10, -10, 0]), (18, [10, -10, 0])]:
        assert np.allclose(
            [results[i][k] for k in ("roll_deg", "pitch_deg", "yaw_deg")], expected, atol=0.2
        )
    assert np.allclose(results[18]["tip_mm"], [435, 7, 265], atol=1)
    assert np.allclose(results[15]["tip_mm"], [475, 26, 245], atol=1)
    unwind = json.loads((tmp_path / "roll.json").read_text())
    assert unwind["gripper"] == motion.OPEN
    assert np.allclose(unwind["tip_m"], START, atol=0.001)
    assert abs(roll_degrees(np.array(unwind["tip_R"]))) < 0.15
    assert not (workspace / "ready").exists()
    assert np.allclose(task.arm.q, REST, atol=0.004)
    assert task.hand is None and task.demand == motion.OPEN


def test_return_from_workspace():
    nominal = prepare()[-1].q
    for point in ([0.47, 0.016, 0.205], [0.295, -0.039, 0.395], [0.565, 0.012, 0.34]):
        there = route(nominal, [point])
        home = route(there[-1].q, [START], home=True)
        assert np.allclose(home[-1].q, REST)


def test_reach_of_the_weaving_board():
    # Gripping poses from a teleoperated weave, 30 to 210 s of teleop-20261230-175740.
    q = prepare()[-1].q
    for point in ([0.44, 0, 0.2], [0.53, 0.04, 0.15], [0.585, 0.06, 0.11], [0.599, 0.033, 0.125]):
        q = route(q, [point])[-1].q


def test_ik_limit_is_diagnostic_only():
    q = prepare()[-1].q
    with pytest.raises(ValueError, match="J5 estimated -93.39° vs limit -90.00°"):
        route(q, [np.r_[START, 0, 0, 100]])
    (step,) = route(q, [np.r_[START, 0, 0, 20]])
    assert step.q[4] >= Cell().limits[4, 0]


def test_continuous_cartesian_motion():
    q = prepare()[-1].q
    goal = np.r_[START + [0.020, -0.144, -0.030], 0, -15, 0]
    (step,) = route(q, [goal])
    assert step.wait == 0.5
    assert len(step.curve.x) > 3
    c = Cell()
    samples = [step.at(q, t) for t in np.linspace(0, 1, 2001)]
    xyz = np.array([c.pose(s)[0] for s in samples])
    assert np.allclose(xyz[[0, -1]], [START, goal[:3]], atol=0.00015)
    speeds = np.linalg.norm(np.diff(xyz, axis=0), axis=1) * 2000 / step.seconds
    assert max(speeds) <= 0.032 and min(speeds[500:1500]) > 0.02
    assert max(speeds[0], speeds[-1]) < 1e-5


def test_only_reach_is_refused():
    # Low, tilted, close in and in one long move: all of these used to be refused.
    q = prepare()[-1].q
    c = Cell()
    for pose in ([0.38, -0.084, 0.004, 0, -60, -15], [0.22, 0.2, 0.1, 0, -60, 20]):
        (step,) = route(q, [pose])
        assert np.allclose(c.pose(step.q)[0], pose[:3], atol=0.0002)
        samples = np.array([step.at(q, t) for t in np.linspace(0, 1, 1001)])
        tips = np.array([c.pose(x)[0] for x in samples])
        assert np.max(np.abs(np.diff(samples, axis=0))) * 1000 / step.seconds <= JOINT_PACE
        speed = np.linalg.norm(np.diff(tips, axis=0), axis=1) * 1000 / step.seconds
        assert max(speed) <= TIP_PACE
        q = step.q
    with pytest.raises(ValueError, match="IK failed"):
        route(q, [[0.9, 0, 0.24]])


def test_way_home_always_exists(monkeypatch):
    q = prepare()[-1].q
    assert [s.name for s in way_home(q)] == ["orient", "back", "turn", "rest"]
    monkeypatch.setattr(gateway, "route", Mock(side_effect=ValueError("IK failed")))
    steps = way_home(q + 0.3)
    assert [s.name for s in steps] == ["back", "turn", "rest"]
    assert np.allclose(steps[0].q, VIEW) and np.allclose(steps[-1].q, REST)
