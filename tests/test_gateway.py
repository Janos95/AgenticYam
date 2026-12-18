import json
import threading
import uuid
from types import SimpleNamespace

import numpy as np
import pytest
from scipy.spatial.transform import Rotation

from agentic_yam import gateway, live, motion
from agentic_yam.cell import GMAX, TMAX, Cell
from agentic_yam.gateway import (
    START,
    decode,
    orientation,
    prepare,
    roll_degrees,
    route,
    rpy_degrees,
)
from agentic_yam.path import DOWN, REST, Step, clearance, pose_goal, verify_path


def test_cartesian_limits():
    for cmd in (
        "move nan 74 215",
        "move -480 70 218",  # Outside the single-command step from START.
        "delta 0 0 101",
        "park now",
        "move -320 74 120",
        "open 0",
        "roll",
        "roll 45 10",
        "roll nan",
        "roll inf",
        "roll 90.1",
        "roll -91",
        "move -340 60 220 15 0",
        "move -340 60 220 91 0 0",
        "move -340 60 220 0 -95 0",
        "move -340 60 220 0 0 181",
        "move -340 60 220 0 nan 0",
        "move -340 60 220 0 0 inf",
    ):
        with pytest.raises(ValueError):
            decode(cmd.split(), START)
    assert np.allclose(decode("delta 0 0 100".split(), START), START + [0, 0, 0.1])
    assert np.allclose(decode("move -425 80 225".split(), START), [-0.425, 0.08, 0.225])
    with pytest.raises(ValueError, match="Table"):
        clearance(np.array([-0.32, 0.03, 0.14]), np.eye(3))


def test_forward_workspace():
    p = np.array([-0.51, 0.04, 0.34])
    for cmd in ("move -565 40 340", "delta -55 0 0"):
        target = decode(cmd.split(), p)
        assert np.allclose(target, [-0.565, 0.04, 0.34])
        assert clearance(target, DOWN) > 0.05
    for cmd in ("move -600 40 340", "delta -91 0 0", "move -510 -151 340", "move -510 40 477"):
        with pytest.raises(ValueError, match="Workspace"):
            decode(cmd.split(), p)
    with pytest.raises(ValueError, match="Workspace"):
        clearance(np.array([-0.600, 0.04, 0.34]), DOWN)


def test_tabletop_reach_and_tilt():
    p = np.array([-0.34, -0.06, 0.06])
    target = decode("move -340 -70 8 0 -90 0".split(), p)
    assert np.allclose(target[:3], [-0.34, -0.07, 0.008])
    with pytest.raises(ValueError, match="Workspace"):
        decode("move -340 -70 6".split(), p)
    down = orientation(0, -90, 0)
    assert clearance(target[:3], down, planned=True) >= 0.006
    for unsafe in (DOWN, orientation(0, -40, 0), orientation(35, -30, 0)):
        with pytest.raises(ValueError, match="Table clearance"):
            clearance(target[:3], unsafe, planned=True)
    with pytest.raises(ValueError, match="Table clearance"):
        clearance(np.array([-0.35, 0.04, 0.003]), down)


def test_hand_bounds_cover_actual_mesh_vertices():
    from agentic_yam.path import _BOUNDS

    c = Cell()
    for gap in (0, c.m.jnt_range[6, 1] * 2):
        p, r = c.pose(REST, gap)
        for i in (6, 7, 8):
            mesh = c.m.geom_dataid[i]
            first = c.m.mesh_vertadr[mesh]
            v = c.m.mesh_vert[first : first + c.m.mesh_vertnum[mesh]].astype(float)
            local = np.einsum("ji,ki->kj", r.T @ c.d.geom_xmat[i].reshape(3, 3), v)
            local += r.T @ (c.d.geom_xpos[i] - p)
            bounds = _BOUNDS[4:5] if i == 6 else _BOUNDS[:4]
            inside = abs(local[:, None] - bounds[None, :, :3]) <= bounds[None, :, 3:]
            assert inside.all(axis=2).any(axis=1).all()


def test_low_approach_speed_and_park():
    r = orientation(0, -60, -15)
    pre = pose_goal("low", [-0.38, -0.01, 0.08], 1, R=r)
    steps = route(pre.q, [[-0.38, -0.01, 0.012]])
    speed, low, _ = verify_path(steps, start_q=pre.q, require_rest=False, quiet=True)
    assert speed < 0.010 and low >= 0.006
    home = route(steps[-1].q, [START], rest=True)
    assert np.allclose(home[-1].q, REST)


def test_pose_convention():
    assert np.allclose(orientation(0), DOWN)
    assert np.allclose(orientation(0, -90, 0)[:, 2], [0, 0, -1])
    assert np.allclose(orientation(0, 0, 90)[:, 2], [0, 1, 0])
    assert np.allclose(orientation(90)[:, 0], [0, 0, -1])
    for angles in ((-45, 12, 20), (90, -60, -15), (0, -90, 10)):
        R = orientation(*angles)
        assert np.allclose(orientation(*rpy_degrees(R)), R)
    R = orientation(25, -30, 10)
    goal = decode("delta -15 0 10 -5 10 -20".split(), START, R)
    assert np.allclose(goal, [-0.36, 0.074, 0.257, 20, -20, -10])
    assert np.allclose(decode("move -360 74 257 20 -20 -10".split(), START, R), goal)
    with pytest.raises(ValueError):
        decode("delta 0 0 0 80 0 0".split(), START, R)
    with pytest.raises(ValueError):
        decode("move -455 74 247 20 -20 -10".split(), START, R)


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


def test_vertical_translate_roll_park():
    c = Cell()
    q = pose_goal("pre", [-0.32, 0.01, 0.12], 1, R=orientation(0, -90, 0)).q
    q = route(q, [[-0.32, 0.01, 0.117]])[-1].q
    assert np.allclose(c.pose(q)[1], orientation(0, -90, 0))
    q = route(q, [], roll=20)[-1].q
    assert np.allclose(c.pose(q)[1], orientation(20, -90, 0), atol=1e-5)
    assert np.allclose(route(q, [START], rest=True)[-1].q, REST)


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


def test_pitch_yaw_pivot_and_interrupted_park():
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
    park = route(cursor, [START], rest=True)
    assert np.allclose(c.pose(park[-3].q)[1], DOWN, atol=0.001)
    assert np.allclose(park[-1].q, REST)


def test_session_isolation(tmp_path):
    one = live.new_workspace(tmp_path)
    (one / "current.jpg").touch()
    two = live.new_workspace(tmp_path)
    assert one != two and not list(two.iterdir())


def test_stale_request_replies_without_motion(monkeypatch, tmp_path):
    monkeypatch.setattr(live, "label", lambda *args: None)
    monkeypatch.setattr(live, "time", SimpleNamespace(monotonic=lambda: 10))
    folder = live.new_workspace(tmp_path)
    arm = SimpleNamespace(q=REST, t=10, cell=Cell(), resumed_at=9)
    task = live.Live(arm, SimpleNamespace(latest=b"frame"), tmp_path, None, folder)
    task.move_request = lambda cmd: pytest.fail("stale command reached motion")
    task.report("initial", ["view"])
    old = (folder / "ready").read_text()
    for sent in [8.9, 10, 10.1, 6]:
        key = uuid.uuid4().hex
        view = old if sent == 10 else task.view_id
        msg = dict(view=view, id=key, cmd=["close"], sent=sent)
        task.handle(json.dumps(msg))
        result = json.loads((folder / f"{key}.json").read_text())
        assert result["error"] == "Stale command"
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
        assert np.allclose(R[:, 2], [-1, 0, 0], atol=1e-4)
        if angle == 90:
            assert np.allclose(R[:, 0], [0, 0, -1], atol=1e-4)


def test_park_from_partial_roll():
    c = Cell()
    start = prepare()[-1].q
    q = route(start, [[-0.52, 0.06, 0.225]])[-1].q
    turn = route(q, [], roll=-90)[0]
    cursor = turn.at(q, 0.5)
    steps = route(cursor, [START], rest=True)
    assert [s.name for s in steps[-3:]] == ["roll", "back", "park"]
    for step in steps[:-3]:
        assert roll_degrees(c.pose(step.q)[1]) == pytest.approx(-45, abs=0.01)
    for step in steps[-4:-2]:
        assert np.allclose(c.pose(step.q)[0], START, atol=0.0002)
    assert abs(roll_degrees(c.pose(steps[-3].q)[1])) < 0.01
    assert np.allclose(steps[-1].q, REST)


def test_invalid_roll_paths():
    q = prepare()[-1].q
    with pytest.raises(ValueError, match="separate"):
        route(q, [START], roll=30)
    with pytest.raises(ValueError, match="Roll limit"):
        route(q, [], roll=-100)
    bad = Step("roll", q + [0, 0.01, 0, 0, 0, 0], 1)
    with pytest.raises(ValueError, match="midpoint"):
        verify_path([bad], start_q=q, require_rest=False)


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
        "roll 110",
        "open",
        "delta 0 0 101",
        "move -395 65 240",
        "move -485 65 240",
        "move -520 115 202",
        "move -565 115 202",
        "roll 45",
        "move -475 100 220",
        "close",
        "roll 0",
        "delta 0 0 25",
        "move -435 80 260 15 -15 5",
        "delta 0 -4 5 -5 5 -5",
        "delta 0 5 0",
        "park",
    ]
    ids = [uuid.uuid4().hex for _ in commands]
    pending = list(zip(ids, commands))

    class Arm:
        cell = Cell()
        t = 0.0
        resumed_at = 0.0
        late = False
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
    task.run(prepare(), ready)
    assert ready.is_set()
    results = [json.loads((workspace / (key + ".json")).read_text()) for key in ids]
    assert [i for i, r in enumerate(results) if r["error"]] == [4, 6, 10]
    assert results[6]["error"] == "Step limit 101.0 mm, maximum 100 mm"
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
    assert np.allclose(results[3]["tip_mm"], [-305, 65, 240], atol=1)
    assert np.allclose(results[9]["tip_mm"], [-520, 115, 202], atol=1)
    assert "Gravity compensation J2" in results[10]["error"]
    assert np.allclose(results[10]["tip_mm"], results[9]["tip_mm"], atol=0.1)
    assert np.allclose(results[11]["tip_mm"], results[9]["tip_mm"], atol=0.25)
    assert all(r["roll_deg"] == pytest.approx(45, abs=0.15) for r in results[11:14])
    assert results[14]["roll_deg"] == pytest.approx(0, abs=0.15)
    assert all(r["jaw_rad"] == 0.83 for r in results[13:])
    for i, expected in [(16, [15, -15, 5]), (17, [10, -10, 0]), (18, [10, -10, 0])]:
        assert np.allclose(
            [results[i][k] for k in ("roll_deg", "pitch_deg", "yaw_deg")], expected, atol=0.2
        )
    assert np.allclose(results[18]["tip_mm"], [-435, 81, 265], atol=1)
    assert np.allclose(results[15]["tip_mm"], [-475, 100, 245], atol=1)
    unwind = json.loads((tmp_path / "roll.json").read_text())
    assert unwind["gripper"] == motion.OPEN
    assert np.allclose(unwind["tip_m"], START, atol=0.001)
    assert abs(roll_degrees(np.array(unwind["tip_R"]))) < 0.15
    assert not (workspace / "ready").exists()
    assert np.allclose(task.arm.q, REST, atol=0.004)
    assert task.hand is None and task.demand == motion.OPEN


def test_return_from_workspace():
    nominal = prepare()[-1].q
    for point in ([-0.47, 0.09, 0.205], [-0.295, 0.035, 0.395], [-0.565, 0.012, 0.34]):
        there = route(nominal, [point])
        home = route(there[-1].q, [START], rest=True)
        assert np.allclose(home[-1].q, REST)


def test_shoulder_reserve_before_motion():
    # Reachable by IK, below the live gravity cutoff, but too little control margin.
    point = [-0.535, 0.115, 0.202]
    cell = Cell()
    cell.pose(pose_goal("extended", point, 1).q)
    assert TMAX[1] - 4.0 < abs(cell.gravity()[1]) < GMAX[1]
    with pytest.raises(ValueError, match="Gravity compensation"):
        route(prepare()[-1].q, [point])


def test_ik_limit_is_diagnostic_only():
    q = prepare()[-1].q
    with pytest.raises(ValueError, match="J1 estimated 184.90° vs limit 180.00°"):
        route(q, [[-0.345, -0.016, 0.240, 0, -30, 0]])
    (step,) = route(q, [[-0.345, -0.016, 0.240, 0, -30, -6]])
    assert step.q[0] <= Cell().limits[0, 1]


def test_continuous_cartesian_motion():
    q = prepare()[-1].q
    goal = np.r_[START + [-0.020, -0.070, -0.030], 0, -15, 0]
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
    step.seconds *= 0.65
    with pytest.raises(ValueError, match="Fast"):
        verify_path([step], start_q=q, require_rest=False, quiet=True)


@pytest.mark.parametrize("reverse", [False, True])
def test_table_speed_transition(reverse):
    low, high = ([-0.38, -0.01, z] for z in (0.0591, 0.157))
    start, end = (high, low) if reverse else (low, high)
    cell = Cell()
    q = pose_goal("start", start, 1, R=orientation(0, -40, -20)).q
    (step,) = route(q, [end])
    samples = np.array([step.at(q, t) for t in np.linspace(0, 1, 4001)])
    points = np.array([cell.pose(s)[0] for s in samples])
    dt = step.seconds / (len(samples) - 1)
    slow = np.minimum(points[:-1, 2], points[1:, 2]) < 0.060
    v = np.linalg.norm(np.diff(points, axis=0), axis=1) / dt
    omega = np.abs(np.diff(samples, axis=0)).max(axis=1) / dt
    assert max(v[slow]) <= 0.009 and max(omega[slow]) <= 0.12
    assert 0.02 < max(v[~slow]) <= 0.032 and max(omega[~slow]) <= 0.235
