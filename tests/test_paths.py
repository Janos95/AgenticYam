import time
from queue import Queue
from threading import Event
from types import SimpleNamespace
from unittest.mock import Mock

import can
import numpy as np
import pytest

from agentic_yam import supervised as sup
from agentic_yam.cell import Cell
from agentic_yam.gateway import prepare, way_home
from agentic_yam.interlock import latch, stopped
from agentic_yam.path import REST, supported
from agentic_yam.transport import FRAME, MacBus

# As measured on 2026-12-30: folded, with the base and wrist turned by hand.
FOLDED = np.array([0.1089, 0.0013, 0.0017, -0.0879, -0.0010, 0.7296])


def test_returns_to_the_pose_it_started_in():
    out = prepare(FOLDED)
    back = way_home(out[-1].q, FOLDED)
    assert np.allclose(back[-1].q, FOLDED)
    assert supported(FOLDED, 0.015) and not supported(FOLDED + [0, 0.1, 0, 0, 0, 0], 0.015)


def test_panel(tmp_path):
    assert stopped(tmp_path)
    pulse = tmp_path / "heartbeat"
    pulse.write_text(str(time.monotonic() - 1))
    assert stopped(tmp_path)
    pulse.write_text(str(time.monotonic()))
    assert not stopped(tmp_path)
    latch(tmp_path)
    assert stopped(tmp_path)


def test_stops_while_running(monkeypatch):
    bus = Mock()
    arm = sup.Arm(bus, Cell(), REST)
    monkeypatch.setattr(sup, "stopped", lambda: True)
    arm.freeze = Mock(side_effect=RuntimeError("freeze"))
    with pytest.raises(RuntimeError, match="freeze"):
        arm.tick(REST + 0.01)
    assert arm.latched
    arm.freeze.assert_called_once()
    bus._send.assert_not_called()


def test_deny_wrong_frames():
    bus = Mock()
    for idx, d in [
        (0, bytes(8)),
        (7, bytes(8)),
        (1, b"\xff" * 7 + b"\xfe"),
        (1, b"\xff" * 7 + b"\xfb"),
    ]:
        with pytest.raises(ValueError):
            sup.exchange(bus, idx, d, True)
    bus._send.assert_not_called()


def reply(i, enabled=True):
    # Near-zero position, velocity, torque in the motor's unsigned wire encoding.
    data = [i + 16 * enabled, 128, 0, 128, 8, 0, 25, 25]
    return can.Message(arbitration_id=i + 16, is_extended_id=False, data=data)


def test_late_feedback_is_awaited_without_retransmission(monkeypatch):
    arm = sup.Arm(Mock(), Cell(), REST)
    arm.freeze = Mock()
    monkeypatch.setattr(sup, "stopped", lambda: False)
    arm.bus.recv.side_effect = [None, *map(reply, sup.JOINTS)]
    arm.tick(REST)
    assert [c.args[0].arbitration_id for c in arm.bus._send.call_args_list] == list(sup.JOINTS)
    assert 0 <= arm.bus.recv.call_args_list[1].args[0] <= 0.05
    arm.freeze.assert_not_called()


def test_blocked_hot_arm_keeps_going_with_limited_force(monkeypatch):
    q = np.array([0, 1.3, 1.0, 0, 0, 0])
    arm = sup.Arm(Mock(), Cell(), q)
    arm.freeze = Mock()
    monkeypatch.setattr(sup, "stopped", lambda: False)

    def drive(i, data):
        return SimpleNamespace(
            position=q[i - 1], velocity=0, torque=20, temperature_mos=70, temperature_rotor=80
        )

    arm.drive = drive
    arm.tick(q + [0, 1, 0, 0, 0, 0])
    arm.freeze.assert_not_called()
    assert np.allclose(arm.last_target - q, [0, sup.LEASH[1], 0, 0, 0, 0])
    assert arm.hottest == 80 and len(arm.rows[0]) == len(sup.COLUMNS.split(","))


def test_an_error_holds_then_goes_home(monkeypatch):
    from agentic_yam.recovery import HomeRequested

    arm = SimpleNamespace(q=np.array([0, 1.3, 1.0, 0, 0, 0]))
    arm.freeze = Mock(side_effect=HomeRequested)
    transfer = Mock()
    transfer.run.side_effect = RuntimeError("Camera read failed")
    transfer.go_home.side_effect = [RuntimeError("again"), None]
    sup.carry_out(arm, transfer, [], None)
    assert transfer.run.call_count == 1 and transfer.go_home.call_count == 2
    assert all(c.kwargs == {"resume": False} for c in arm.freeze.call_args_list)
    # Without motor feedback there is nothing left to hold with.
    transfer.run.side_effect = TimeoutError("lost feedback")
    with pytest.raises(TimeoutError):
        sup.carry_out(arm, transfer, [], None)


def test_no_blind_retry():
    arm = sup.Arm(Mock(), Cell(), REST)
    arm.bus.recv.return_value = None
    with pytest.raises(TimeoutError):
        arm.drive(7, sup.gripper.drive_frame(0))
    assert arm.bus.recv.call_count == 2
    arm.bus._send.assert_called_once()
    arm.bus._send.side_effect = TimeoutError("write")
    with pytest.raises(TimeoutError, match="write"):
        arm.drive(7, sup.gripper.drive_frame(0))
    assert arm.bus.recv.call_count == 2


@pytest.mark.parametrize("missing", [False, True])
def test_disable_with_late_motion_replies(missing):
    arm = sup.Arm(Mock(), Cell(), REST)
    arm.hand_on = True
    arm.enabled = list(sup.JOINTS)
    order = list(range(7, 0, -1))
    ack = [None if missing and i == 5 else reply(i, False) for i in order]
    arm.bus.recv.side_effect = [reply(3), reply(7), *ack]
    if missing:
        with pytest.raises(RuntimeError, match=r"Disable unverified for \[5\]"):
            arm.disable()
    else:
        arm.disable()
        assert not arm.enabled and not arm.hand_on
    assert [c.args[0].arbitration_id for c in arm.bus._send.call_args_list] == order


def test_failed_reader_only_allows_disable():
    bus = object.__new__(MacBus)
    bus.failed = RuntimeError("reader stopped")
    bus.stop_event = Event()
    bus.usb, bus.pending, bus.slots = Mock(), {}, Queue()
    bus.slots.put(0)
    bus.usb.write.return_value = FRAME.size
    with pytest.raises(can.CanError):
        sup.exchange(bus, 1, sup.DM_ENABLE, True)
    bus.usb.write.assert_not_called()
    with pytest.raises(can.CanError):
        sup.exchange(bus, 1, sup.DM_DISABLE, False)
    assert FRAME.unpack(bus.usb.write.call_args.args[1])[-1] == sup.DM_DISABLE
    bus.stop_event.set()
    with pytest.raises(can.CanError, match="closed"):
        sup.exchange(bus, 1, sup.DM_DISABLE, False)
    bus.usb.write.assert_called_once()


def test_recheck_resets_on_stale():
    from agentic_yam.recovery import Recheck

    gate = Recheck()
    assert not gate.update(0, True)
    assert not gate.update(1.99, True)
    assert not gate.update(2, False)
    assert not gate.update(3, True)
    assert gate.update(5.1, True)
    assert not gate.update(5.2, False)


@pytest.mark.parametrize("resume", [True, False])
@pytest.mark.parametrize("action, returning", [("RESUME", False), ("HOME", False), ("HOME", True)])
def test_recheck_requires_new_action(monkeypatch, tmp_path, action, returning, resume):
    from types import SimpleNamespace

    from agentic_yam import recovery as rec

    t = [10.0]
    monkeypatch.setattr(rec, "PANEL", tmp_path)
    monkeypatch.setattr(rec, "latch", lambda: latch(tmp_path))
    monkeypatch.setattr(rec, "label", lambda *a: None)
    monkeypatch.setattr(rec, "stopped", lambda: (tmp_path / "STOP").exists())
    monkeypatch.setattr(rec, "time", SimpleNamespace(monotonic=lambda: t[0]))
    arm = sup.Arm(Mock(), Cell(), REST)
    arm.transfer = SimpleNamespace(returning=returning, hand=None, workspace=tmp_path)
    arm.camera = SimpleNamespace(latest=b"test", check=lambda: None)
    if action == "RESUME" and not resume:
        return  # Never offered.
    arm.last_target = REST + 0.05

    def tick(target):
        assert np.allclose(target, REST + 0.05) and arm.latched
        assert (tmp_path / "paused").exists()
        t[0] += 0.02
        assert t[0] < 15
        (tmp_path / "heartbeat").write_text(str(t[0]))
        if (tmp_path / ("CAN_" + action)).exists():
            assert t[0] > 12.0
            assert (tmp_path / "CAN_RESUME").exists() == resume or action == "HOME"
            (tmp_path / "STOP").rename(tmp_path / action)

    arm.tick = tick
    if action == "HOME" and not returning:
        with pytest.raises(rec.HomeRequested):
            rec.hold(arm, "STOP requested", resume)
    else:
        rec.hold(arm, "STOP requested", resume)
    assert not arm.latched and not (tmp_path / "paused").exists()


@pytest.mark.parametrize("fail", [False, True])
def test_session_always_disables(monkeypatch, tmp_path, fail):
    from contextlib import nullcontext
    from types import SimpleNamespace

    events = []
    state = {i: SimpleNamespace(position=p) for i, p in enumerate([*FOLDED, 0.94], 1)}
    cam = SimpleNamespace(latest=b"frame", check=lambda: None)

    class Arm(sup.Arm):
        def enable(self):
            events.append("enable")

        def disable(self):
            events.append("disable")

        def tick(self, target, scale=1.0):
            self.q = target.copy()

    class Live:
        def __init__(self, *args, rest):
            assert np.allclose(rest, FOLDED)

        def run(self, steps, ready):
            events.append("run")
            assert (tmp_path / "session").exists()
            assert [s.name for s in steps] == ["lift", "align", "start"] and ready is None
            if fail:
                raise TimeoutError("lost feedback")

        def save(self):
            events.append("save")

    def pool(**kwargs):
        return SimpleNamespace(submit=lambda fn, q: SimpleNamespace(result=lambda: fn(q)))

    monkeypatch.chdir(tmp_path)
    (tmp_path / "captures").mkdir()
    monkeypatch.setattr("builtins.input", lambda prompt: "AGENT")
    for name, value in dict(
        PANEL=tmp_path,
        sys=SimpleNamespace(stdin=SimpleNamespace(isatty=lambda: True)),
        signal=Mock(),
        ProcessPoolExecutor=pool,
        new_workspace=lambda: tmp_path / "live-test",
        stopped=lambda: False,
        prefer_interactive=lambda: None,
        verify=lambda serial: events.append(serial),
        Camera=lambda: SimpleNamespace(stream=lambda: nullcontext(cam)),
        MacBus=lambda serial: nullcontext(Mock()),
        check_idle=lambda *args: state,
        read_uint=lambda bus, i, reg: {9: 8000, 10: 1}[reg],
        clear_actions=lambda: None,
        label=lambda *args: None,
        Arm=Arm,
        Live=Live,
    ).items():
        monkeypatch.setattr(sup, name, value)
    with pytest.raises(TimeoutError) if fail else nullcontext():
        sup.run(serial="can-1")
    assert events == ["can-1", "enable", "run", "disable", "save"]
    assert (tmp_path / "source").read_text() == "live-test"
    assert not (tmp_path / "session").exists()
