"""These tests never open a hardware device."""

from unittest.mock import Mock, patch

import can
import pytest
from i2rt.motor_drivers.utils import DM_CLEAR_ERR, DM_DISABLE, DM_ENABLE, MitFeedback

from agentic_yam import diagnostics as diag
from agentic_yam import gripper as grip
from agentic_yam import transport as usb


def fake_state(position=0.6):
    return MitFeedback(0, position, 0, 0, 23, 24)


def test_only_two_query_forms():
    for idx in range(1, 8):
        assert usb.is_query(diag.request(idx))
        assert usb.is_query(diag.request(idx, 0x33, 8))
        for d in (DM_ENABLE, DM_DISABLE, DM_CLEAR_ERR, grip.drive_frame(0.15)):
            assert not usb.is_query(can.Message(arbitration_id=idx, data=d, is_extended_id=False))
    for arg in [(0,), (8,), (1, 0xCC, 2), (1, 0x55, 3), (1, 0xAA, 9)]:
        assert not usb.is_query(diag.request(*arg))
    msg = diag.request(1)
    msg.data[7] = 1
    assert not usb.is_query(msg)


def test_no_ambiguous_device():
    a, b = Mock(serial_number="a"), Mock(serial_number="b")
    with patch.object(usb.GsUsb, "scan", return_value=[a, b]):
        with pytest.raises(RuntimeError):
            usb.select_adapter()
        assert usb.select_adapter("b") is b


def test_candlelight():
    def packet(echo, addr, flags=0):
        return usb.FRAME.pack(echo, addr, 8, 0, flags, 0, bytes(8))

    parsed = list(usb.frames(packet(5, 0x7FF) + packet(usb.RX, 0x17)))
    assert parsed == [(5, 0x7FF, bytes(8)), (usb.RX, 0x17, bytes(8))]
    for bad in [b"bad", packet(usb.RX, usb.CAN_ERR_FLAG), packet(usb.RX, 1, 1)]:
        with pytest.raises(can.CanError):
            list(usb.frames(bad))


def test_feedback_mismatch():
    b = Mock()
    b.recv.return_value = None
    with pytest.raises(TimeoutError):
        diag.read_state(b, 7)
    for addr, data in [(0x16, [7] * 8), (0x17, [6] * 8), (0x17, [7] * 6)]:
        b.recv.return_value = can.Message(arbitration_id=addr, data=data, is_extended_id=False)
        with pytest.raises(RuntimeError):
            diag.read_state(b, 7)
    b.recv.return_value = can.Message(
        arbitration_id=0x17, data=[7, 0, 0x33, 9, 0, 0, 0, 0], is_extended_id=False
    )
    with pytest.raises(RuntimeError):
        diag.read_uint(b, 7, 8)


def test_gripper_allowlist():
    b = Mock()
    for bad in [DM_CLEAR_ERR, b"\xff" * 7 + b"\xfe", bytes(8), b"", b"\xff" * 8]:
        with pytest.raises(ValueError):
            grip.command(b, bad, True)
    b._send.assert_not_called()
    for val in (-0.31, 0.31, float("nan")):
        with pytest.raises(ValueError):
            grip.drive_frame(val)
    for d in [DM_ENABLE, grip.drive_frame(-0.3), grip.drive_frame(0.3), DM_DISABLE]:
        flag = int(d != DM_DISABLE)
        b.recv.return_value = can.Message(
            arbitration_id=0x17, data=[7 + 16 * flag] + [0] * 7, is_extended_id=False
        )
        grip.command(b, d, flag)
        assert b._send.call_args.args[0].arbitration_id == 7


@pytest.mark.parametrize(
    "bad",
    [
        dict(position=-0.1),
        dict(position=7.1),
        dict(torque=0.9),
        dict(velocity=3.0),
        dict(temperature_mos=55),
    ],
)
def test_guards(bad):
    with pytest.raises(RuntimeError):
        grip.guard(fake_state()._replace(**bad), 0, 1)


def test_attempt_disable_on_lost_camera(monkeypatch):
    bus = Mock()
    cam = Mock()
    cam.check.side_effect = [None, RuntimeError("lost camera")]
    monkeypatch.setattr(grip, "check_idle", lambda *a, **k: {7: fake_state()})
    monkeypatch.setattr(grip, "read_uint", lambda b, i, reg: {9: 8000, 10: 1}[reg])
    monkeypatch.setattr(grip, "read_state", lambda *a: fake_state())
    cmd = Mock()
    monkeypatch.setattr(grip, "command", cmd)
    with pytest.raises(RuntimeError, match="lost camera"):
        grip.sweep(bus, cam, -1, [])
    assert [c.args[1] for c in cmd.call_args_list] == [DM_ENABLE, DM_DISABLE]


def test_no_start_if_watchdog_changed(monkeypatch):
    bus = Mock()
    monkeypatch.setattr(grip, "check_idle", lambda *a, **k: {7: fake_state()})
    monkeypatch.setattr(grip, "read_uint", lambda *a: 0)
    with pytest.raises(RuntimeError, match="watchdog"):
        grip.sweep(bus, Mock(), 1, [])
    bus._send.assert_not_called()
