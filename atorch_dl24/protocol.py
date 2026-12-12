"""ATORCH DL24M wire protocol.

Frame layout (all messages)::

    0    1    2          3              4 ...             last
    0xFF 0x55 type       device-type    payload           checksum

    type 0x01  report   (36 bytes)  <- notifications on FFE1, 1 Hz
    type 0x02  reply    ( 8 bytes)  <- only some firmwares (DL24M: never seen)
    type 0x11  command  (10 bytes)  -> writes to FFE2 (or FFE1)

Checksum = (sum of bytes from offset 2 up to but excluding the checksum
byte) XOR 0x44.  The DL24M fills the report checksum with junk, so reports
from that model must be accepted without validating it (see syssi issue #59).

Command payload is ``command (1 byte) + value (u32 big endian)``.

The important limitation of this protocol: there is **no register that
reports or sets the load setpoint**.  The only way to change it is the four
front-panel buttons, so the setpoint has to be tracked by the host and
re-anchored against telemetry.
"""

from __future__ import annotations

import dataclasses
import struct
from enum import IntEnum
from typing import Iterator

MAGIC = b"\xff\x55"

MSG_REPORT = 0x01
MSG_REPLY = 0x02
MSG_COMMAND = 0x11

DEVICE_AC = 0x01
DEVICE_DC = 0x02
DEVICE_USB = 0x03

REPORT_LEN = 36
REPLY_LEN = 8
COMMAND_LEN = 10


class Button(IntEnum):
    """Front-panel buttons, as seen by the protocol (flaviutamas' decompile)."""

    SET = 0x31
    OK = 0x32
    UP = 0x33
    DOWN = 0x34


class Command(IntEnum):
    """Non-button commands."""

    RESET_ENERGY = 0x01  # W·h
    RESET_CAPACITY = 0x02  # A·h
    RESET_RUNTIME = 0x03
    RESET_ALL = 0x05
    BACKLIGHT = 0x21  # value 0..60 s
    PRICE = 0x22  # value 1..999999
    PLUS = 0x11  # AC/DC "[+]" register form
    MINUS = 0x12


def checksum(data: bytes) -> int:
    """Checksum over ``data[2:]`` (magic excluded)."""
    return (sum(data[2:]) & 0xFF) ^ 0x44


def encode_command(command: int, value: int = 0, device_type: int = DEVICE_DC) -> bytes:
    """Build a 10-byte command frame."""
    if not 0 <= value <= 0xFFFFFFFF:
        raise ValueError("value out of range")
    frame = bytearray(COMMAND_LEN)
    frame[0] = 0xFF
    frame[1] = 0x55
    frame[2] = MSG_COMMAND
    frame[3] = device_type
    frame[4] = command
    struct.pack_into(">I", frame, 5, value)
    frame[9] = checksum(frame)
    return bytes(frame)


def encode_button(button: int, count: int = 1, device_type: int = DEVICE_DC) -> bytes:
    return encode_command(button, 0, device_type)


@dataclasses.dataclass(frozen=True)
class Report:
    """Decoded measurement report."""

    device_type: int
    voltage: float          # V
    current: float          # A
    power: float            # W  (V * I)
    capacity_ah: float
    energy_wh: float
    temperature_c: float
    runtime_s: int
    backlight_s: int
    seconds: int            # runtime seconds field, used as a liveness tick
    checksum_ok: bool
    raw: bytes

    @property
    def is_ac(self) -> bool:
        return self.device_type == DEVICE_AC

    @property
    def is_usb(self) -> bool:
        return self.device_type == DEVICE_USB

    def as_dict(self) -> dict:
        return {
            "device_type": self.device_type,
            "voltage_v": round(self.voltage, 3),
            "current_a": round(self.current, 4),
            "power_w": round(self.power, 3),
            "capacity_ah": round(self.capacity_ah, 3),
            "energy_wh": round(self.energy_wh, 1),
            "temperature_c": self.temperature_c,
            "runtime_s": self.runtime_s,
            "backlight_s": self.backlight_s,
            "checksum_ok": self.checksum_ok,
        }


def _u16(data: bytes, i: int) -> int:
    return (data[i] << 8) | data[i + 1]


def _u24(data: bytes, i: int) -> int:
    return (data[i] << 16) | (data[i + 1] << 8) | data[i + 2]


def _u32(data: bytes, i: int) -> int:
    return (data[i] << 24) | (data[i + 1] << 16) | (data[i + 2] << 8) | data[i + 3]


def decode_report(frame: bytes, verify_checksum: bool = False) -> Report:
    """Decode a 36-byte report frame."""
    if len(frame) != REPORT_LEN:
        raise ValueError(f"report must be {REPORT_LEN} bytes, got {len(frame)}")
    if frame[0:2] != MAGIC or frame[2] != MSG_REPORT:
        raise ValueError("not a report frame")

    device_type = frame[3]
    if device_type == DEVICE_USB:
        voltage = _u24(frame, 4) / 100.0
        current = _u24(frame, 7) / 100.0
        capacity = _u24(frame, 10) / 1000.0
        energy = _u32(frame, 13) / 100.0
        temperature = float(_u16(frame, 21))
        runtime = _u16(frame, 23) * 3600 + frame[25] * 60 + frame[26]
        seconds = frame[26]
        backlight = frame[27]
    else:
        # AC and DC meter share the same layout for the fields we use.
        voltage = _u24(frame, 4) / 10.0
        current = _u24(frame, 7) / 1000.0
        capacity = _u24(frame, 10) / 100.0
        energy = _u32(frame, 13) * 10.0
        temperature = float(_u16(frame, 24))
        runtime = _u16(frame, 26) * 3600 + frame[28] * 60 + frame[29]
        seconds = frame[29]
        backlight = frame[30]

    return Report(
        device_type=device_type,
        voltage=voltage,
        current=current,
        power=voltage * current,
        capacity_ah=capacity,
        energy_wh=energy,
        temperature_c=temperature,
        runtime_s=runtime,
        backlight_s=backlight,
        seconds=seconds,
        checksum_ok=(checksum(frame[: REPORT_LEN - 1]) == frame[REPORT_LEN - 1]),
        raw=bytes(frame),
    )


@dataclasses.dataclass(frozen=True)
class Reply:
    device_type: int
    state: int

    OK = 0x01
    FAILED = 0x02
    UNSUPPORTED = 0x03

    @property
    def status(self) -> str:
        return {
            self.OK: "ok",
            self.FAILED: "failed",
            self.UNSUPPORTED: "unsupported",
        }.get(self.state, f"unknown(0x{self.state:02x})")


def decode_reply(frame: bytes) -> Reply:
    if len(frame) != REPLY_LEN:
        raise ValueError(f"reply must be {REPLY_LEN} bytes, got {len(frame)}")
    if frame[0:2] != MAGIC or frame[2] != MSG_REPLY:
        raise ValueError("not a reply frame")
    return Reply(device_type=frame[3], state=frame[4])


def expected_length(message_type: int) -> int | None:
    return {MSG_REPORT: REPORT_LEN, MSG_REPLY: REPLY_LEN}.get(message_type)


class FrameAssembler:
    """Re-assemble frames from a byte stream.

    BLE notifications are not guaranteed to carry one whole frame: a 36-byte
    report can arrive split in two, or two replies can arrive glued
    together.  This buffers and yields only complete, magic-aligned frames.
    """

    def __init__(self, max_buffer: int = 4096) -> None:
        self._buf = bytearray()
        self._max = max_buffer
        self.dropped_bytes = 0

    def feed(self, chunk: bytes) -> Iterator[bytes]:
        if not chunk:
            return
        self._buf.extend(chunk)
        while True:
            start = self._buf.find(MAGIC)
            if start < 0:
                # keep a trailing 0xFF, it may be the first half of the magic
                keep = 1 if self._buf.endswith(b"\xff") else 0
                self.dropped_bytes += len(self._buf) - keep
                del self._buf[: len(self._buf) - keep]
                return
            if start:
                self.dropped_bytes += start
                del self._buf[:start]
            if len(self._buf) < 3:
                return
            length = expected_length(self._buf[2])
            if length is None:
                # unknown message type: resynchronise on the next magic
                self.dropped_bytes += 1
                del self._buf[:1]
                continue
            if len(self._buf) < length:
                if len(self._buf) > self._max:
                    self.dropped_bytes += len(self._buf)
                    self._buf.clear()
                return
            frame = bytes(self._buf[:length])
            del self._buf[:length]
            yield frame

    def reset(self) -> None:
        self._buf.clear()
