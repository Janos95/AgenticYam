import time
from queue import Queue
from threading import Event
from unittest.mock import Mock

import can
import numpy as np
import pytest

from agentic_yam import supervised as sup
from agentic_yam.cell import Cell
from agentic_yam.interlock import latch, stopped
from agentic_yam.path import REST, Step, survey, verify_path
from agentic_yam.transport import FRAME, MacBus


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


def test_geometry():
    v, h, d = verify_path(survey(), mode="survey")
    assert v < 0.06 and h > 0.08 and d > 0.005
    with pytest.raises(ValueError):
        verify_path([Step("overspeed", REST + 0.2, 0.01)])
    with pytest.raises(ValueError):
        verify_path([Step("outside", REST + np.array([0, 0, 0, 0.4, 0, 0]), 4)], mode="survey")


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


def test_late_feedback_holds_without_retransmission(monkeypatch):
    arm = sup.Arm(Mock(), Cell(), REST)
    arm.freeze = Mock()
    monkeypatch.setattr(sup, "stopped", lambda: False)
    arm.bus.recv.side_effect = [None, *map(reply, sup.JOINTS)]
    arm.tick(REST)
    assert [c.args[0].arbitration_id for c in arm.bus._send.call_args_list] == list(sup.JOINTS)
    assert 0 <= arm.bus.recv.call_args_list[1].args[0] <= 0.05
    arm.freeze.assert_called_once()
    assert arm.freeze.call_args.args[0].startswith("Timing")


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
    bus.stop_event, bus.listen = Event(), False
    bus.usb, bus.pending, bus.slots, bus.sent = Mock(), {}, Queue(), 0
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


@pytest.mark.parametrize("action", ["RESUME", "PARK"])
def test_recheck_requires_new_action(monkeypatch, tmp_path, action):
    from types import SimpleNamespace

    from agentic_yam import recovery as rec

    t = [10.0]
    monkeypatch.setattr(rec, "PANEL", tmp_path)
    monkeypatch.setattr(rec, "latch", lambda: latch(tmp_path))
    monkeypatch.setattr(rec, "label", lambda *a: None)
    monkeypatch.setattr(rec, "stopped", lambda: (tmp_path / "STOP").exists())
    monkeypatch.setattr(rec, "time", SimpleNamespace(monotonic=lambda: t[0]))
    monkeypatch.setattr(rec, "select", SimpleNamespace(select=lambda *a: ([], [], [])))
    arm = sup.Arm(Mock(), Cell(), REST)
    arm.transfer = SimpleNamespace(reversible=True, hand=None)
    arm.camera = SimpleNamespace(latest=b"test", check=lambda: None)
    arm.healthy = True

    def tick(target):
        assert np.allclose(target, REST) and arm.latched
        t[0] += 0.02
        assert t[0] < 15
        (tmp_path / "heartbeat").write_text(str(t[0]))
        if (tmp_path / ("CAN_" + action)).exists():
            assert t[0] > 12.0
            (tmp_path / "STOP").rename(tmp_path / action)

    arm.tick = tick
    if action == "PARK":
        with pytest.raises(rec.ParkRequested):
            rec.hold(arm, "STOP requested", True)
    else:
        rec.hold(arm, "STOP requested", True)
    assert not arm.latched
