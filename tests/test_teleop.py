"""The real I2RT driver and controller against two simulated arms on a fake CAN bus."""

import struct
import threading
import time
from types import SimpleNamespace

import can
import mujoco
import numpy as np
import pytest
from i2rt.motor_drivers.utils import DM_DISABLE, DM_ENABLE
from i2rt.robots.get_robot import combine_arm_and_gripper_xml

from agentic_yam import teleop
from agentic_yam.cell import HW
from agentic_yam.diagnostics import CHAIN, SCALES
from agentic_yam.path import REST
from agentic_yam.transport import MacBus

FOLDED = np.r_[REST, -1.02]


class Bench:
    """Joints that go where a stiff command points and stay put otherwise."""

    def __init__(self, handle):
        self.q = FOLDED.copy()
        self.on = np.zeros(7, bool)
        self.load = np.zeros(7)
        self.last = np.zeros((7, 5))
        self.fastest = 0.0
        self.t = np.zeros(7)
        self.handle = handle
        self.trigger, self.buttons = 0, 0
        self.mute = False
        self.wall = np.inf

    def reply(self, i):
        scale, state = SCALES[i], int(self.on[i - 1])
        top = scale.POSITION_MAX
        p = round((self.q[i - 1] + top) / (2 * top) * 65535)
        t = round((self.load[i - 1] + scale.TORQUE_MAX) / (2 * scale.TORQUE_MAX) * 4095)
        v = 2048
        data = [state << 4 | i, p >> 8, p & 255, v >> 4, (v & 15) << 4 | t >> 8, t & 255, 25, 25]
        return can.Message(arbitration_id=i + 0x10, data=data, is_extended_id=False)

    def answer(self, msg):
        data = bytes(msg.data)
        if msg.arbitration_id == 0x50E:
            body = struct.pack("!BhhB", 1, self.trigger, 0, self.buttons)
            return can.Message(arbitration_id=0x50F, data=body, is_extended_id=False)
        i = msg.arbitration_id
        if data == bytes(DM_ENABLE):
            self.on[i - 1] = True
        elif data == bytes(DM_DISABLE):
            self.on[i - 1] = False
        else:
            scale = SCALES[i]
            raw = int.from_bytes(data, "big")
            top, vel, force = scale.POSITION_MAX, scale.VELOCITY_MAX, scale.TORQUE_MAX
            pos = (raw >> 48) / 65535 * 2 * top - top
            kp, kd = (raw >> 24 & 4095) / 4095 * 500, (raw >> 12 & 4095) / 4095 * 5
            tau = (raw & 4095) / 4095 * 2 * force - force
            self.last[i - 1] = pos, vel, kp, kd, tau
            self.load[i - 1] = tau
            if kp > 1:
                self.q[i - 1] = min(pos, self.wall) if i == 1 else pos
        return self.reply(i)


class FakeBus(teleop.DriveBus):
    benches = {}

    def __init__(self, serial):
        self.bench = self.benches[serial]
        self.channel_info = serial
        self.failed = None
        self.stop_event = threading.Event()
        self.replies = []

    def _send(self, msg, timeout):
        assert msg.arbitration_id != 0x7FF  # Register access belongs to the startup check.
        if not self.bench.mute:
            self.replies.append(self.bench.answer(msg))

    def recv(self, timeout=None):
        if self.replies:
            return self.replies.pop(0)
        time.sleep(timeout or 0)
        return None

    def shutdown(self):
        self.stop_event.set()


class Thread(threading.Thread):
    def __init__(self, target, args):
        super().__init__(target=target, args=args, daemon=True)


@pytest.fixture
def bench(monkeypatch):
    lead, arm = Bench(True), Bench(False)
    monkeypatch.setattr(FakeBus, "benches", {"lead": lead, "arm": arm})
    monkeypatch.setattr(teleop, "DriveBus", FakeBus)
    monkeypatch.setattr(teleop.dm_driver, "run_startup_checks", lambda *args, **kwargs: None)
    fake = SimpleNamespace(
        Array=teleop.CTX.Array,
        Event=threading.Event,
        Process=Thread,
        current_process=lambda: SimpleNamespace(name="MainProcess"),
    )
    monkeypatch.setattr(teleop, "CTX", fake)
    monkeypatch.setattr(teleop, "label", lambda *args: None)
    halt = SimpleNamespace(on=False)
    monkeypatch.setattr(teleop, "stopped", lambda: halt.on)
    return lead, arm, halt


def go(session, seconds, until=lambda: False):
    end = time.monotonic() + seconds
    while time.monotonic() < end and not until():
        if not session.step():
            return True
        time.sleep(0.004)
    return False


def press(lead, session, button, seconds=0.15):
    lead.buttons = button
    done = go(session, seconds)
    lead.buttons = 0
    return done or go(session, 0.1)


def test_bus_refuses_registers_zeroing_and_handle_settings():
    bus = object.__new__(teleop.DriveBus)
    bus.failed, bus.stop_event, sent = None, threading.Event(), []
    bus._send = lambda msg, timeout: sent.append(msg)

    def send(i, data):
        bus.send(can.Message(arbitration_id=i, is_extended_id=False, data=data))

    send(1, DM_ENABLE)
    send(7, bytes(8))
    send(0x50E, b"\xff\x02")
    assert len(sent) == 3
    zero, write = b"\xff" * 7 + b"\xfe", b"\x01\x00\x55\x0a\x01\x00\x00\x00"
    for i, data in [(1, zero), (8, bytes(8)), (0x7FF, write), (0x50E, b"\xff\x00")]:
        with pytest.raises(can.CanError):
            send(i, data)
    with pytest.raises(can.CanError):
        MacBus.send(bus, can.Message(arbitration_id=1, is_extended_id=False, data=bytes(8)))


def test_motors_wait_for_a_tap_of_button_2(bench):
    lead = bench[0]
    waiting = threading.Thread(target=teleop.await_button, args=("lead",), daemon=True)
    waiting.start()
    for buttons, ends in [(0, False), (1, False), (2, False), (0, True)]:
        lead.buttons = buttons
        waiting.join(0.2)
        assert waiting.is_alive() != ends
    assert not lead.on.any()


def test_leader_floats_then_switches_off(bench, tmp_path):
    lead = bench[0]
    lead.q[:6] = [0, 1.0, 1.0, 0, 0, 0]
    remote = teleop.Remote("lead", True).wait()
    try:
        session = teleop.Session(remote)
        go(session, 0.3)
        assert lead.on[:6].all() and not lead.on[6]
        pos, _, kp, kd, tau = lead.last[:6].T
        assert not kp.any() and np.all(kd < 0.4)
        # The handle's weight, not the gripper's.
        m = mujoco.MjModel.from_xml_path(combine_arm_and_gripper_xml(teleop.ARM, teleop.HANDLE))
        d = mujoco.MjData(m)
        d.qpos[:6] = lead.q[:6]
        mujoco.mj_forward(m, d)
        weight = d.qfrc_bias[:6] * HW.gravity_comp_factor
        assert np.allclose(tau, weight, atol=0.05) and tau[2] > 5
        assert press(lead, session, 2)
        session.save(tmp_path)
        rows = np.genfromtxt(tmp_path / "teleop.csv", delimiter=",", names=True)
        assert rows["torque_3"][-1] == pytest.approx(tau[2], abs=0.05)
    finally:
        remote.close()
    assert not remote.proc.is_alive() and not lead.on.any()
    assert np.allclose(lead.last[:6, 4], 0, atol=0.05)  # Faded out before switching off.


def test_follow_stop_strain_and_home(bench, tmp_path):
    lead, arm, halt = bench
    lead.q[:6] = REST + [0.3, 0.5, 0.4, 0, 0.1, 0.2]
    remotes = [teleop.Remote("lead", True).wait(), teleop.Remote("arm", False).wait()]
    try:
        route = [REST + 0.05, REST]
        session = teleop.Session(*remotes, route=route)
        go(session, 0.2)
        assert np.allclose(arm.q, FOLDED, atol=0.003)  # Holds, and does not cycle the jaws.
        assert not press(lead, session, 1)
        assert np.max(abs(arm.q[:6] - REST)) < 0.2  # On its way slowly.
        go(session, 4, lambda: session.synced)
        go(session, 0.2)
        assert np.allclose(arm.q[:6], lead.q[:6], atol=0.005)
        lead.q[0] += 0.2
        lead.trigger = -600  # Past full squeeze.
        go(session, 0.6)
        assert np.allclose(arm.q[:6], lead.q[:6], atol=0.005)
        assert arm.q[6] == pytest.approx(0.94, abs=0.05)

        halt.on = True
        go(session, 0.1)
        held = arm.q.copy()
        lead.q[0] -= 0.3
        go(session, 0.3)
        halt.on = False
        go(session, 0.2)
        assert np.allclose(arm.q, held, atol=0.003)  # Clearing the stop does not restart it.
        press(lead, session, 1)
        go(session, 3, lambda: session.synced)
        go(session, 0.1)
        assert np.allclose(arm.q[:6], lead.q[:6], atol=0.005)

        # Against an obstacle the command stays on a leash, and following goes on.
        arm.wall = arm.q[0]
        lead.q[0] += 0.6
        go(session, 1)
        assert session.following and arm.q[0] == pytest.approx(arm.wall, abs=0.003)
        assert arm.last[0, 0] - arm.wall == pytest.approx(teleop.LEASH[0], abs=0.01)
        arm.wall = np.inf
        go(session, 1)
        assert np.allclose(arm.q[:6], lead.q[:6], atol=0.005)

        # A tap stops it where it is. A long press never starts copying, and goes home.
        press(lead, session, 1)
        held = arm.q.copy()
        lead.q[1] += 0.1
        go(session, 0.3)
        assert not session.following and not session.homing
        assert np.allclose(arm.q, held, atol=0.003)
        lead.buttons = 1
        go(session, 0.8)
        assert np.allclose(arm.q, held, atol=0.003)
        press(lead, session, 1, 0.5)
        assert session.homing and not session.following
        go(session, 8, lambda: not session.homing)
        go(session, 0.2)
        assert np.allclose(arm.q, FOLDED, atol=0.02) and lead.on[:6].all()
        press(lead, session, 1)
        go(session, 4, lambda: session.synced)
        assert session.synced

        # A stop on the way home holds until asked again.
        press(lead, session, 1, 1.2)
        assert session.homing
        halt.on = True
        go(session, 0.1)
        halt.on = False
        held = arm.q.copy()
        go(session, 0.3)
        assert np.allclose(arm.q, held, atol=0.003)
        assert press(lead, session, 2) or go(session, 8)
        go(session, 0.05)
        go_home = arm.q.copy()
        assert np.allclose(go_home[:6], REST, atol=0.02)
        session.save(tmp_path)
        rows = np.genfromtxt(tmp_path / "teleop.csv", delimiter=",", names=True)
        speed = abs(np.diff(rows["target_1"])) / np.maximum(np.diff(rows["t"]), 1e-4)
        assert np.max(speed) < teleop.SPEED * 1.05 and len(rows) > 500
    finally:
        for remote in remotes:
            remote.close()
    assert not arm.on.any() and not lead.on.any()


def test_lost_leader_pauses(bench):
    lead, arm, _ = bench
    lead.q[:6] = REST + 0.05
    remotes = [teleop.Remote("lead", True).wait(), teleop.Remote("arm", False).wait()]
    try:
        session = teleop.Session(*remotes, route=[REST])
        go(session, 0.1)
        press(lead, session, 1)
        go(session, 1, lambda: session.synced)
        assert session.following
        lead.mute = True
        go(session, 0.4)
        assert not session.following and "signal lost" in session.shown
        lead.mute = False
    finally:
        for remote in remotes:
            remote.close()


def test_chain_matches_the_simulation():
    assert [i for i, _ in CHAIN] == list(range(1, 8))


def test_white_switches_on_and_off_again(bench, monkeypatch, tmp_path):
    lead, arm, _ = bench
    monkeypatch.chdir(tmp_path)
    (tmp_path / "captures").mkdir()
    monkeypatch.setattr(teleop.signal, "signal", lambda *args: None)
    monkeypatch.setattr(teleop, "MacBus", FakeBus)
    idle = {i: SimpleNamespace(position=q) for i, q in enumerate(FOLDED, 1)}
    monkeypatch.setattr(teleop, "check_idle", lambda *args: idle)
    monkeypatch.setattr(teleop, "prepare", lambda rest: [SimpleNamespace(q=rest + 0.05)])
    result = []
    runner = threading.Thread(target=lambda: result.append(teleop._once("lead", "arm")))
    runner.start()

    def tap(ready):
        end = time.monotonic() + 15
        while not ready():
            assert time.monotonic() < end
            time.sleep(0.05)
        time.sleep(0.5)
        lead.buttons = 2
        time.sleep(0.2)
        lead.buttons = 0

    tap(lambda: True)
    tap(lambda: lead.on[:6].all() and arm.on.all())
    runner.join(20)
    assert result == [True] and not arm.on.any() and not lead.on.any()
    assert np.allclose(arm.q[:6], REST, atol=0.01)
    assert len(list(tmp_path.glob("captures/teleop-*/teleop.csv"))) == 1
