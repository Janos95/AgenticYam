"""Candlelight on macOS, 1 Mbit/s classic CAN. Diagnostic sessions only request status or read registers."""

from __future__ import annotations

import contextlib
import ctypes
import queue
import struct
import sys
import threading
import time

import can
import usb.core
import usb.util
from gs_usb.constants import CAN_ERR_FLAG, GS_CAN_MODE_LISTEN_ONLY
from gs_usb.gs_usb import GsUsb
from i2rt.motor_drivers.utils import DM_DISABLE

# Classic frames, hardware timestamps off. Each RX frame has an all-ones echo ID.
FRAME = struct.Struct("<IIBBBB8s")
RX = 0xFFFFFFFF
RATE = 1_000_000
MOTORS = tuple(range(1, 8))


def prefer_interactive():
    """Hint to Darwin for this thread only. This does not guarantee a deadline."""
    if sys.platform == "darwin":
        # QOS_CLASS_USER_INTERACTIVE, from sys/qos.h
        return ctypes.CDLL(None).pthread_set_qos_class_self_np(0x21, 0) == 0
    return False


def select_adapter(serial=None):
    adapters = [a for a in GsUsb.scan() if not serial or a.serial_number == serial]
    if len(adapters) != 1:
        raise RuntimeError(
            f"Found {len(adapters)} matching USB-CAN adapters. Choose exactly one by serial."
        )
    return adapters[0]


def is_query(msg):
    data = msg.data
    return (
        msg.arbitration_id == 0x7FF
        and not msg.is_extended_id
        and not msg.is_remote_frame
        and not msg.is_error_frame
        and not msg.is_fd
        and msg.dlc == len(data) == 8
        and data[0] in MOTORS
        and data[1] == 0
        and data[4:] == bytes(4)
        and (data[2] == 0x33 or data[2:4] == b"\xcc\x00")
    )


def frames(raw):
    if not raw or len(raw) % FRAME.size:
        raise can.CanOperationError(f"Unexpected Candlelight packet size {len(raw)}")
    for echo, addr, size, channel, flags, _, data in FRAME.iter_unpack(raw):
        if addr & CAN_ERR_FLAG:
            raise can.CanOperationError(f"CAN error {addr:#x} data={data.hex()}")
        if size > 8 or channel or flags:
            raise can.CanOperationError("Unexpected non-classic CAN frame")
        yield echo, addr, data[:size]


class MacBus(can.BusABC):
    """One exclusive USB interface. No device reset, firmware flashing or OS driver changes."""

    def __init__(self, serial=None, *, listen=False):
        self.adapter = select_adapter(serial)
        self.usb = self.adapter.gs_usb
        self.channel_info = self.usb.product
        self.usb.default_timeout = 100
        self.listen = listen
        self.failed = None
        self.stop_event = threading.Event()
        self.inbox = queue.Queue(maxsize=2048)
        self.slots = queue.Queue(maxsize=10)
        self.pending = {}
        for i in range(10):
            self.slots.put(i)
        self.sent = self.replies = self.echoes = 0
        self.reader = threading.Thread(target=self._pump, name="candlelight-rx", daemon=True)
        # Claim first, before even stopping the CAN controller. Never interrupt another owner.
        usb.util.claim_interface(self.usb, 0)
        try:
            capability = self.adapter.device_capability
            self.clock = capability.fclk_can
            timing = can.BitTiming.from_sample_point(
                f_clock=self.clock, bitrate=RATE, sample_point=87.5
            )
            mode = GS_CAN_MODE_LISTEN_ONLY if listen else 0
            if mode & ~capability.feature or timing.bitrate != RATE:
                raise RuntimeError("Requested CAN mode or bit timing unsupported")
            self._mode(0)
            self.adapter.set_timing(1, timing.tseg1 - 1, timing.tseg2, timing.sjw, timing.brp)
            self._mode(1, mode)
            super().__init__(channel="yam")
            self.reader.start()
            time.sleep(0.05)
            self._check()
        except BaseException:
            self.shutdown()
            raise

    def _mode(self, state, flags=0):
        self.usb.ctrl_transfer(0x41, 2, 0, 0, struct.pack("<II", state, flags))

    def _pump(self):
        # Short synchronous USB read timeouts can drop packets on macOS.
        try:
            prefer_interactive()
            while not self.stop_event.is_set():
                try:
                    raw = self.usb.read(0x81, 64, timeout=40)
                except usb.core.USBTimeoutError:
                    continue
                for echo, addr, data in frames(raw):
                    if echo != RX:
                        if self.pending.pop(echo, None) is not None:
                            self.slots.put_nowait(echo)
                            self.echoes += 1
                    elif addr <= 0x7FF:
                        self.replies += 1
                        self.inbox.put_nowait(
                            can.Message(
                                timestamp=time.time(),
                                arbitration_id=addr,
                                is_extended_id=False,
                                is_rx=True,
                                data=data,
                            )
                        )
        except Exception as exc:
            self.failed = exc
            with contextlib.suppress(queue.Full):
                self.inbox.put_nowait(None)

    def _check(self, msg=None):
        if self.stop_event.is_set():
            raise can.CanOperationError("CAN bus closed")
        # A failed reader can never confirm a disable, but still attempt the write.
        if self.failed is not None and not (
            msg is not None
            and msg.arbitration_id in MOTORS
            and msg.dlc == 8
            and msg.data == DM_DISABLE
        ):
            raise can.CanOperationError(f"CAN failed: {self.failed}") from self.failed

    def _recv_internal(self, timeout):
        self._check()
        try:
            msg = self.inbox.get(timeout=timeout)
        except queue.Empty:
            msg = None
        self._check()
        return msg, False

    def send(self, msg, timeout=None):
        self._check()
        if self.listen or not is_query(msg):
            raise can.CanOperationError(
                "Diagnostic channel permits only YAM register reads or status queries"
            )
        self._send(msg, timeout)

    def _send(self, msg, timeout):
        self._check(msg)
        if self.listen:
            raise can.CanOperationError("Listen-only session")
        wait = 0.05 if timeout is None else max(0.0, min(timeout, 0.1))
        try:
            slot = self.slots.get(timeout=wait)
        except queue.Empty as exc:
            raise can.CanOperationError("CAN transmit acknowledgements stopped") from exc
        self._check(msg)
        self.pending[slot] = True
        packet = FRAME.pack(slot, msg.arbitration_id, msg.dlc, 0, 0, 0, bytes(msg.data))
        try:
            if self.usb.write(0x02, packet, timeout=max(1, int(wait * 1000))) != len(packet):
                self.failed = can.CanOperationError("Short CAN write")
                raise self.failed
            self.sent += 1
        except usb.core.USBError as exc:
            self.failed = exc
            raise can.CanOperationError(f"USB write failed: {exc}") from exc

    def shutdown(self):
        if self.stop_event.is_set():
            return
        self.stop_event.set()
        if self.reader.is_alive():
            self.reader.join(timeout=0.3)
        with contextlib.suppress(queue.Full):
            self.inbox.put_nowait(None)
        try:
            self._mode(0)
        finally:
            usb.util.dispose_resources(self.usb)
            super().shutdown()
