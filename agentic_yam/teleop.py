"""I2RT teleoperation over the Mac's CANables: their driver, gravity compensation and gains."""

import multiprocessing as mp
import os
import signal
import struct
import time
from contextlib import contextmanager
from pathlib import Path
from unittest.mock import patch

import can
import numpy as np
from i2rt.motor_config_tool import utils as raw
from i2rt.motor_drivers import can_interface, dm_driver
from i2rt.motor_drivers.utils import DM_CLEAR_ERR, DM_DISABLE, DM_ENABLE
from i2rt.robots.get_robot import get_yam_robot
from i2rt.robots.utils import GripperType
from i2rt.utils.encoder_manager import PassiveJointEncoder

from .cell import LEASH
from .diagnostics import ARM, HAND, check_idle
from .gateway import prepare
from .interlock import label, stopped
from .path import supported
from .transport import MOTORS, MacBus

CTX = mp.get_context("spawn")
HANDLE = GripperType.YAM_TEACHING_HANDLE_V1
JAWS = np.array([0.94, -1.02])  # Closed and open. Known, so I2RT need not cycle them at startup.
SYNC = 0.4  # rad/s towards the leader's pose, and home
SPEED = 1.0  # rad/s once following
STALE = 0.15
HOLD = 1.0  # s of yellow to go home
TRIGGER = (0x50E, b"\xff\x02")


class DriveBus(MacBus):
    """Motor commands and handle reads. Never registers, zero positions or handle settings."""

    def send(self, msg, timeout=None):
        data = bytes(msg.data)
        drive = msg.arbitration_id in MOTORS and len(data) == 8
        if data[:7] == b"\xff" * 7:
            drive = drive and data in map(bytes, (DM_ENABLE, DM_DISABLE, DM_CLEAR_ERR))
        if drive or (msg.arbitration_id, data) == TRIGGER:
            self._send(msg, timeout)
        else:
            super().send(msg, timeout)


@contextmanager
def mac_can():
    """The parts of I2RT that assume Linux. Startup checks read registers but repair nothing."""

    def connect(channel, *args, **kwargs):
        return DriveBus(channel.removeprefix("can"))

    checks = dm_driver.run_startup_checks

    def read_only(*args, **kwargs):
        checks(*args, **{**kwargs, "repair": False})

    with (
        patch.object(can_interface, "open_can_bus", connect),
        patch.object(raw, "open_can_bus", connect),
        patch.object(dm_driver, "run_startup_checks", read_only),
        # Opens the adapter a second time and may write settings.
        patch.object(PassiveJointEncoder, "validate_encoders", lambda *args: {}),
    ):
        yield


def release(robot):
    """Fade out the weight compensation against damping, so an arm in the air sinks slowly."""
    n = robot.num_dofs()
    factor = robot.gravity_comp_factor.copy()
    kd = robot.get_robot_info()["kd"]
    for scale in np.r_[np.linspace(1, 0, 100), np.zeros(60)]:
        robot.gravity_comp_factor = factor * scale
        hold = dict(pos=robot.get_joint_pos().copy(), vel=np.zeros(n), kp=np.zeros(n), kd=kd)
        robot.command_joint_state(hold)
        time.sleep(0.02)


def shut_down(robot):
    """I2RT's close only stops talking and leaves the motors to time out. Switch them off first."""
    chain = robot.motor_chain
    robot._stop_event.set()
    robot._server_thread.join()
    chain.running = False
    chain._control_thread.join()
    failed = []
    for i, _ in reversed(chain.motor_list):
        try:
            chain.motor_interface.motor_off(i)
        except AssertionError:
            failed.append(i)
    robot.close()
    if failed:
        print(f"CUT POWER. Disable unverified for {failed}", flush=True)


def _serve(serial, leads, state, command, stop):
    """Own one arm. state: time, six joints, jaws, six torques, two buttons."""
    if CTX.current_process().name != "MainProcess":
        signal.signal(signal.SIGINT, signal.SIG_IGN)  # The parent brings the arm home first.
    parent = os.getppid()
    with mac_can():
        robot = get_yam_robot(
            channel=f"can{serial}",
            arm_type=ARM,
            gripper_type=HANDLE if leads else HAND,
            zero_gravity_mode=leads,
            gripper_limits_override=None if leads else JAWS,
        )
    try:
        while not stop.is_set() and os.getppid() == parent:
            if not robot.motor_chain.running:
                raise RuntimeError("Motor loop stopped")
            buttons = [0, 0]
            if leads:
                handle = robot.motor_chain.get_same_bus_device_states()
                if not handle:
                    time.sleep(0.01)
                    continue
                buttons = handle[0].io_inputs
            obs = robot.get_observations()
            # The driver's own feedback time. A stalled motor loop must look stale here.
            age = time.time() - robot._joint_state.timestamp
            row = [*obs["joint_pos"], obs["gripper_pos"][0], *obs["joint_eff"], *buttons]
            with state.get_lock():
                state[:] = [time.monotonic() - age, *row]
            with command.get_lock():
                target = np.array(command[:])
            if not leads and np.isfinite(target[0]):
                robot.command_joint_pos(target)
            time.sleep(0.004)
        if robot.motor_chain.running:
            release(robot)
    finally:
        shut_down(robot)


def await_button(serial):
    """Wait, with all motors off, until the white button is pressed and let go."""
    ask = can.Message(arbitration_id=TRIGGER[0], data=TRIGGER[1], is_extended_id=False)
    pressed, misses = False, 0
    with DriveBus(serial) as bus:
        while True:
            bus.send(ask)
            msg = bus.recv(0.05)
            if msg is None or msg.arbitration_id != 0x50F or len(msg.data) != 6:
                misses += 1
                if misses > 20:
                    raise RuntimeError("The leader's handle does not answer")
                continue
            misses = 0
            down = bool(struct.unpack("!BhhB", msg.data)[3] & 2)
            if pressed and not down:
                return
            pressed = down
            time.sleep(0.01)


class Remote:
    """One arm in its own process, as in I2RT's script."""

    def __init__(self, serial, leads):
        self.name = "Leader" if leads else "Arm"
        self.state = CTX.Array("d", 16)
        self.command = CTX.Array("d", [np.nan] * 7)
        self.stop = CTX.Event()
        args = (serial, leads, self.state, self.command, self.stop)
        self.proc = CTX.Process(target=_serve, args=args)
        self.proc.start()

    def wait(self):
        until = time.monotonic() + 20
        while self.state[0] == 0:
            if not self.proc.is_alive() or time.monotonic() > until:
                raise RuntimeError(f"{self.name} did not start. Check its power and cable.")
            time.sleep(0.05)
        return self

    def read(self):
        with self.state.get_lock():
            row = np.array(self.state[:])
        return time.monotonic() - row[0] < STALE, row[1:8], row[8:14], row[14:] > 0.5

    def send(self, target):
        with self.command.get_lock():
            self.command[:] = target

    def close(self):
        self.stop.set()
        self.proc.join(15)


def toward(now, goal, reach):
    """Straight joint-space step of at most reach radians in any joint. The jaws go directly."""
    diff = goal[:6] - now[:6]
    far = np.max(abs(diff))
    return np.r_[now[:6] + diff * min(1.0, reach / max(far, 1e-9)), goal[6]], far <= reach


class Session:
    def __init__(self, leader, arm=None, route=()):
        self.leader, self.arm, self.route = leader, arm, list(route)
        self.rows = []
        self.target = arm.read()[1] if arm else None
        self.following = self.synced = self.leaving = self.ending = False
        self.homing = []
        self.pressed_at, self.starts = None, False
        self.before = np.array([True, True])
        self.shown = None
        self.last = self.told = time.monotonic()

    def say(self, message):
        if message != self.shown:
            self.shown = message
            label(message)
            print(message, flush=True)

    def pause(self, message):
        self.following = self.leaving = self.ending = False
        self.homing = []
        self.say(message)

    def yellow(self, now, pressed, down):
        """Pressing stops at once. A tap from standstill starts copying, a long press goes home."""
        if pressed:
            self.pressed_at, self.starts = now, not (self.following or self.homing)
            if not self.starts:
                self.pause("Paused. Yellow follows, hold yellow for home, white switches off")
        elif self.pressed_at and down and now - self.pressed_at > HOLD:
            self.pressed_at, self.homing = None, list(self.route)
        elif self.pressed_at and not down:
            self.following, self.synced = self.starts, False
            self.pressed_at = None

    def step(self):
        """One cycle. False once the arm is home, or the white button ended a leader-only session."""
        now = time.monotonic()
        dt, self.last = min(0.02, now - self.last), now
        fresh, lead, push, buttons = self.leader.read()
        pressed = buttons & ~self.before if fresh else np.array([False, False])
        self.before = buttons if fresh else self.before
        self.leaving |= bool(pressed[1])
        if self.arm is None:
            if not fresh:
                raise RuntimeError("Leader stopped answering")
            self.say("Leader floating. White switches off")
            self.rows.append([now, *lead, *push])
            if now - self.told > 1:
                self.told = now
                angles, torque = np.degrees(lead[:6]).round(), push.round(1)
                print(f"degrees {angles.astype(int)}  motors push Nm {torque}", flush=True)
            return not self.leaving
        alive, q, torque, _ = self.arm.read()
        if not alive:
            raise RuntimeError("Arm stopped answering")
        if self.leaving and not self.ending:
            self.ending, self.following, self.homing = True, False, list(self.route)
        done = False
        if not self.ending:
            self.yellow(now, pressed[0], fresh and buttons[0])
        if stopped():
            self.pause("STOPPED. Clear the stop, then yellow follows or white switches off")
        elif self.homing:
            self.say("Going home")
            goal = np.r_[self.homing[0], 1.0]
            self.target, there = toward(self.target, goal, SYNC * dt)
            if there:
                self.homing.pop(0)
                done = self.ending and not self.homing
                self.say(
                    "Home. Yellow follows, white switches off" if not self.homing else self.shown
                )
        elif self.following and not fresh:
            self.pause("Leader signal lost. Yellow follows, white switches off")
        elif self.following:
            speed = SPEED if self.synced else SYNC
            self.target, there = toward(self.target, lead, speed * dt)
            self.synced |= there
            self.say("Following" if self.synced else "Moving to the leader's pose")
        elif self.shown is None:
            self.say("Ready. Yellow follows, white switches off")
        self.target[:6] = np.clip(self.target[:6], q[:6] - LEASH, q[:6] + LEASH)
        self.arm.send(self.target)
        self.rows.append([now, *lead, *self.target, *q, *torque, self.following])
        return not done

    def save(self, folder):
        names = [f"{who}_{j}" for who in ("leader", "target", "arm") for j in (*range(1, 7), "jaw")]
        names = ["t", *names, *(f"torque_{j}" for j in range(1, 7)), "following"]
        if self.arm is None:
            names = ["t", *names[1:8], *names[22:28]]
        header = ",".join(names)
        np.savetxt(folder / "teleop.csv", self.rows, "%.5f", ",", header=header, comments="")


def run(leader, serial=None, confirmed=False):
    """White switches both arms on and off, yellow starts and ends copying. Ctrl-C quits."""
    if leader == serial:
        raise SystemExit("Leader and arm need different adapters")
    question = "teleop • Leader held, cell clear and at switch? Type AGENT: "
    if not confirmed and input(question) != "AGENT":
        return
    while _once(leader, serial):
        pass


def _once(leader, serial):
    """From one tap of the white button to the next. False on Ctrl-C."""
    if serial and stopped():
        raise SystemExit("Open the panel and clear the stop first")
    route = []
    if serial:
        with MacBus(serial) as bus:
            state = check_idle(bus, True)
        rest = np.array([state[i].position for i in range(1, 7)])
        if not supported(rest, 0.015):
            raise SystemExit(f"Fold the arm fully onto its stops first. Joints {rest.round(3)}")
        route = [step.q for step in prepare(rest)][::-1] + [rest]
    label("Teleop • Motors off")
    print("Ready, motors off. Hold the leader and tap white to switch on", flush=True)
    signal.signal(signal.SIGINT, signal.default_int_handler)
    try:
        await_button(leader)
    except KeyboardInterrupt:
        return False
    if serial and stopped():
        raise SystemExit("Stopped before switching on")
    print("Switching on", flush=True)
    remotes = []
    session = None
    again = True

    def leave(*args):
        nonlocal again
        again = False
        if session:
            session.leaving = True

    signal.signal(signal.SIGINT, leave)
    signal.signal(signal.SIGTERM, leave)
    try:
        remotes.append(Remote(leader, True).wait())
        if serial:
            remotes.append(Remote(serial, False).wait())
        session = Session(*remotes, route=route)
        session.leaving = not again
        while session.step():
            time.sleep(0.004)
        if serial:
            time.sleep(1)
            remotes.pop().close()
        session.say("Hold the leader, its support fades out")
    finally:
        for remote in reversed(remotes):
            remote.close()
        if session and session.rows:
            folder = Path("captures") / time.strftime("teleop-%Y%m%d-%H%M%S")
            folder.mkdir()
            session.save(folder)
            print(folder, flush=True)
        label("Idle • Drives disabled")
        print("Motors off", flush=True)
    return again
