"""ELP exposure logic, without a camera or arm."""

import numpy as np
import pytest

from agentic_yam import exposure
from agentic_yam.exposure import LEVELS, Meter, measure


def test_meter_ignores_window_and_dark_jaws():
    image = np.full((108, 192), 132, np.uint8)
    image[:, :40] = 255
    image[33:65, 75:117] = 0
    image[35:40, 75:117] = 180
    assert measure(image) == (180, 180)


def test_ignore_brief_shadow_and_protect_highlights():
    m = Meter(15)
    assert m.update(35, 62) == m.update(170, 198) == 15
    assert m.update(20, 250) == 15
    assert m.update(20, 251) == 12
    assert m.update(50, 235) == m.update(50, 235) == 12


def test_limits_and_brightening():
    m = Meter(15)
    for _ in range(50):
        assert m.update(50, 70) in LEVELS
    assert m.level == 62
    for _ in range(50):
        assert m.update(255, 255) in LEVELS
    assert m.level == 2


def test_coarse_step_does_not_oscillate():
    m = Meter(30)
    for _ in range(2):
        m.update(135, 162)
    assert m.level == 50
    for _ in range(2):
        m.update(228, 250)
    assert m.level == 30
    for _ in range(12):
        assert m.update(134, 160) == 30
    for _ in range(2):
        m.update(115, 139)
    assert m.level == 50


def test_refuse_unverified_write(monkeypatch):
    monkeypatch.setattr(
        exposure.subprocess, "check_output", lambda *a, **k: "ELP mode 1, exposure 15 x 100 us"
    )
    assert exposure.readback() == (1, 15)
    with pytest.raises(RuntimeError):
        exposure.readback(20)


def test_single_writer(monkeypatch, tmp_path):
    monkeypatch.setattr(exposure, "TOOLS", tmp_path)
    with exposure.writer(), pytest.raises(SystemExit), exposure.writer():
        pytest.fail("multiple exposure writers")


def test_panel_lifetime(monkeypatch, tmp_path):
    monkeypatch.setattr(exposure, "TOOLS", tmp_path)
    monkeypatch.setattr(exposure.time, "monotonic", lambda: 100)
    pulse = tmp_path / "panel" / "heartbeat"
    assert not exposure.panel_present()
    pulse.parent.mkdir()
    pulse.write_text("99.9")
    assert exposure.panel_present()
    pulse.write_text("97")
    assert not exposure.panel_present()
