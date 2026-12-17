import time
from unittest.mock import Mock

import numpy as np
import pytest

from agentic_yam import supervised as sup
from agentic_yam.cell import Cell
from agentic_yam.interlock import latch, stopped
from agentic_yam.path import REST, Step, survey, verify_path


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
