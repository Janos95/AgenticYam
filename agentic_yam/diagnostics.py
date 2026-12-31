"""Read-only YAM follower checks. No call to the powered robot constructor."""

import time
from contextlib import contextmanager
from unittest.mock import patch

import can
from i2rt.motor_config_tool import utils as raw
from i2rt.motor_drivers.motor_check import run_startup_checks
from i2rt.motor_drivers.utils import MotorErrorCode, MotorType, unpack_mit_feedback
from i2rt.robots.get_robot import (
    ArmType,
    ControlMode,
    GripperType,
    _load_arm_config,
    _yam_motor_list,
)

from .transport import MOTORS, RATE, MacBus

ARM = ArmType.YAM
HAND = GripperType.LINEAR_4310
CHAIN = _yam_motor_list(ARM, HAND)
SCALES = {idx: MotorType.get_motor_constants(kind) for idx, kind in CHAIN}
CHANNEL = "yamcan0"


class FeedbackTimeout(TimeoutError):
    """The command was sent but its feedback is still outstanding."""


def request(i, opcode=0xCC, register=0):
    return can.Message(
        arbitration_id=0x7FF, is_extended_id=False, data=[i, 0, opcode, register, 0, 0, 0, 0]
    )


def response(bus, i, timeout=0.020, *, disabling=False, late=False):
    deadline = time.monotonic() + timeout
    while (reply := bus.recv(timeout)) is not None:
        if (
            reply.arbitration_id == i + 0x10
            and not reply.is_extended_id
            and len(reply.data) == 8
            and reply.data[0] & 15 == i
            and (not disabling or reply.data[0] == i)
        ):
            return reply.data
        # In motion and shutdown, skip the late answer to a command that was resent.
        # Never extend the deadline.
        timeout = deadline - time.monotonic()
        if late and timeout <= 0:
            break
        if not late or not 0x11 <= reply.arbitration_id <= 0x17:
            raise RuntimeError(f"Unexpected reply to motor {i}: {reply}")
    raise FeedbackTimeout(f"No reply from motor {i}")


def drive_state(bus, i, enabled, timeout=0.020):
    data = response(bus, i, timeout, disabling=not enabled, late=True)
    state = unpack_mit_feedback(data, SCALES[i])
    if state.error != int(enabled):
        raise RuntimeError(f"Motor {i} responded with state {state.error}, expected {int(enabled)}")
    return state


def read_state(bus, i):
    bus.send(request(i))
    return unpack_mit_feedback(response(bus, i), SCALES[i])


def read_uint(bus, i, reg):
    msg = request(i, 0x33, reg)
    bus.send(msg)
    data = response(bus, i)
    if data[:4] != msg.data[:4]:
        raise RuntimeError(f"Register echo mismatch on motor {i}")
    return int.from_bytes(data[4:], "little")


def snapshot(bus, quiet=False):
    if bus.recv(0) is not None:
        raise RuntimeError("Unexpected traffic. Stop any other controller first.")
    states = {}
    for i, kind in CHAIN:
        state = read_state(bus, i)
        states[i] = state
        if not quiet:
            print(
                f"{i} {kind} {MotorErrorCode.get_error_message(state.error):10s} "
                f"{state.position:8.4f} rad {state.velocity:7.3f} rad/s "
                f"MOS {state.temperature_mos:2.0f} C rotor {state.temperature_rotor:2.0f} C"
            )
    return states


def check_idle(bus, quiet=False):
    states = snapshot(bus, quiet)
    for i, s in states.items():
        if s.error != MotorErrorCode.disabled or abs(s.velocity) > 0.10:
            raise RuntimeError(f"Motor {i} is not disabled and stationary: {s}")
        if read_uint(bus, i, 8) != i or read_uint(bus, i, 7) != 0x10 + i:
            raise RuntimeError(f"Unexpected motor or feedback ID on {i}")
    return states


@contextmanager
def sdk_bus(serial):
    # The I2RT register tools import open_can_bus by value. Scope the override to
    # this one module during the synchronous check, never patch python-can globally.
    def connect(channel, bustype, bitrate):
        if (channel, bustype, bitrate) != (CHANNEL, "socketcan", RATE):
            raise ValueError("Unsupported bus settings")
        return MacBus(serial)

    with patch.object(raw, "open_can_bus", connect):
        yield


def verify(serial=None):
    with MacBus(serial) as bus:
        serial = bus.adapter.serial_number
        if not serial or list(SCALES) != list(MOTORS):
            raise RuntimeError("Unexpected adapter or YAM model")
        print(f"{bus.channel_info}, {bus.clock / 1e6:g} MHz, {RATE} bit/s")
        check_idle(bus)
        timeouts = [read_uint(bus, i, 9) for i in MOTORS]
        print(f"TIMEOUT registers: {timeouts}")
    with sdk_bus(serial):
        run_startup_checks(
            CHANNEL,
            CHAIN,
            check_motor_types=True,
            check_motor_config=True,
            control_mode=ControlMode.MIT,
            repair=False,
            expected_registers=_load_arm_config(ARM).motor_registers,
        )
    print("I2RT YAM / linear_4310 configuration OK (read-only)", flush=True)
    return serial
