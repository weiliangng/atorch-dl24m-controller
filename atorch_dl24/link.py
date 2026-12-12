"""BLE transport for the DL24M (bleak, Windows/macOS/Linux)."""

from __future__ import annotations

import asyncio
import logging
import time
from typing import Callable, Iterable

from bleak import BleakClient, BleakScanner
from bleak.exc import BleakError

from .protocol import (
    FrameAssembler,
    Report,
    decode_report,
    decode_reply,
    encode_command,
    MSG_REPLY,
    Reply,
)

LOG = logging.getLogger(__name__)

REPORT_CHAR = "0000ffe1-0000-1000-8000-00805f9b34fb"
COMMAND_CHAR = "0000ffe2-0000-1000-8000-00805f9b34fb"

DEFAULT_NAME = "DL24M_BLE"
DEFAULT_ADDRESS = "11:A1:E9:A4:8D:DE"


class LinkError(RuntimeError):
    pass


class BleLink:
    """Connects to the load, subscribes to reports and writes button presses.

    The DL24M exposes two vendor characteristics:

    * ``FFE1`` - the 1 Hz report stream (and, on this firmware, also accepts
      commands).
    * ``FFE2`` - command channel.  Present on DL24/DT24 hardware as well and
      used by the ESPHome component, so writes go there by default with a
      fallback to FFE1.
    """

    def __init__(
        self,
        address: str | None = None,
        name: str | None = DEFAULT_NAME,
        command_char: str | None = None,
        scan_timeout: float = 12.0,
        log: logging.Logger | None = None,
    ) -> None:
        self.address = address
        self.name = name
        self.scan_timeout = scan_timeout
        self.log = log or LOG
        self.client: BleakClient | None = None
        self.report_char: str | None = None
        self.command_char: str | None = None
        self.device_type = 0x02

        self.assembler = FrameAssembler()
        self.last_report: Report | None = None
        self.last_report_at = 0.0
        self.report_count = 0
        self.reply_count = 0
        self.presses = 0
        self.last_press_at = 0.0
        self.bad_frames = 0
        self._report_event = asyncio.Event()
        self._press_lock = asyncio.Lock()
        self._report_callbacks: list[Callable[[Report], None]] = []
        self._reply_callbacks: list[Callable[[Reply], None]] = []

    # ------------------------------------------------------------------ setup

    @property
    def connected(self) -> bool:
        return bool(self.client and self.client.is_connected)

    def on_report(self, callback: Callable[[Report], None]) -> None:
        self._report_callbacks.append(callback)

    def on_reply(self, callback: Callable[[Reply], None]) -> None:
        self._reply_callbacks.append(callback)

    async def find(self) -> str:
        """Locate the load by name (or return the configured address)."""
        if self.address:
            return self.address
        wanted = (self.name or DEFAULT_NAME).upper()
        self.log.info("scanning for %s ...", wanted)
        found = await BleakScanner.discover(timeout=self.scan_timeout, return_adv=True)
        candidates = []
        for address, (device, adv) in found.items():
            label = (device.name or adv.local_name or "").upper()
            if wanted in label:
                candidates.append((adv.rssi, address, label))
        if not candidates:
            known = ", ".join(
                f"{(d.name or a)!r}" for a, (d, _) in found.items()
            ) or "<none>"
            raise LinkError(f"no device matching {wanted!r} found (saw: {known})")
        candidates.sort(reverse=True)
        _, address, label = candidates[0]
        self.log.info("found %s (%s) rssi=%s", label, address, candidates[0][0])
        self.address = address
        return address

    async def connect(self, retries: int = 2, timeout: float = 20.0) -> None:
        last_error: Exception | None = None
        for attempt in range(1, retries + 1):
            address = self.address
            try:
                if not address:
                    address = await self.find()
                await self._connect_once(address, timeout)
                return
            except Exception as exc:  # noqa: BLE001 - bleak raises many types
                last_error = exc
                self.log.warning(
                    "connect attempt %d/%d to %s failed: %s",
                    attempt,
                    retries,
                    address or "(scan)",
                    exc,
                )
                await self.disconnect()
                if address:
                    # the cached address may be stale; fall back to a scan
                    self.log.info("cached address failed - rescanning")
                    self.address = None
                if attempt < retries:
                    await asyncio.sleep(1.0)
        raise LinkError(f"could not connect to the load: {last_error}")

    async def _connect_once(self, address: str, timeout: float) -> None:
        client = BleakClient(address, timeout=timeout)
        await client.connect()
        self.client = client
        self._discover_characteristics()
        if not self.report_char:
            raise LinkError("no notifiable characteristic found")
        self.assembler.reset()
        await client.start_notify(self.report_char, self._handle_notify)
        self.log.info(
            "connected %s (report=%s command=%s)",
            address,
            self.report_char[4:8],
            (self.command_char or "-")[4:8],
        )

    def _discover_characteristics(self) -> None:
        assert self.client is not None
        chars = {}
        for service in self.client.services:
            for char in service.characteristics:
                chars[char.uuid.lower()] = char
        report = chars.get(REPORT_CHAR)
        if report is None:
            # be tolerant about non-standard UUIDs: take the first notifier
            for char in chars.values():
                if "notify" in char.properties:
                    report = char
                    break
        if report is None:
            raise LinkError("no notify characteristic - wrong device?")
        self.report_char = report.uuid.lower()
        command = chars.get(COMMAND_CHAR)
        if command is None or not any(
            p in command.properties for p in ("write", "write-without-response")
        ):
            command = report
        self.command_char = command.uuid.lower()

    async def disconnect(self) -> None:
        client, self.client = self.client, None
        if client is not None:
            try:
                if client.is_connected:
                    await client.stop_notify(self.report_char or REPORT_CHAR)
            except Exception:  # noqa: BLE001
                pass
            try:
                await client.disconnect()
            except Exception:  # noqa: BLE001
                pass

    # ------------------------------------------------------------ report stream

    def _handle_notify(self, _handle: int, data: bytearray) -> None:
        for frame in self.assembler.feed(bytes(data)):
            try:
                if frame[2] == MSG_REPLY:
                    self.reply_count += 1
                    reply = decode_reply(frame)
                    for callback in self._reply_callbacks:
                        callback(reply)
                    continue
                report = decode_report(frame, verify_checksum=False)
            except ValueError as exc:
                self.bad_frames += 1
                self.log.debug("bad frame %s: %s", frame.hex(), exc)
                continue
            self.last_report = report
            self.last_report_at = time.monotonic()
            self.report_count += 1
            self.device_type = report.device_type
            self._report_event.set()
            for callback in self._report_callbacks:
                try:
                    callback(report)
                except Exception:  # noqa: BLE001 - callbacks must never kill the link
                    self.log.exception("report callback failed")

    async def wait_reports(self, count: int = 1, timeout: float = 5.0) -> Report:
        """Block until ``count`` *new* reports have arrived; return the last."""
        target = self.report_count + count
        loop = asyncio.get_running_loop()
        deadline = loop.time() + timeout
        while self.report_count < target:
            remaining = deadline - loop.time()
            if remaining <= 0:
                raise asyncio.TimeoutError(
                    f"only {self.report_count}/{target} reports in {timeout:.1f}s"
                )
            self._report_event.clear()
            if self.report_count >= target:
                break
            try:
                await asyncio.wait_for(self._report_event.wait(), remaining)
            except asyncio.TimeoutError:
                pass
        assert self.last_report is not None
        return self.last_report

    @property
    def report_age(self) -> float:
        """Seconds since the last report (``inf`` before the first one)."""
        if not self.last_report_at:
            return float("inf")
        return time.monotonic() - self.last_report_at

    # ------------------------------------------------------------------ presses

    async def press(
        self,
        button: int,
        count: int = 1,
        gap: float = 0.02,
        response: bool = True,
    ) -> None:
        """Send ``count`` presses of ``button``.

        ``response=True`` uses an ATT write-with-response: the peripheral
        acknowledges every frame, which is the only delivery guarantee the
        protocol offers (the DL24M never sends type-0x02 replies).
        """
        if not self.connected or self.client is None or self.command_char is None:
            raise LinkError("not connected")
        async with self._press_lock:
            for index in range(count):
                await self._write(button, response=response)
                self.presses += 1
                self.last_press_at = time.monotonic()
                if gap and index + 1 < count:
                    await asyncio.sleep(gap)

    async def write_command(
        self, command: int, value: int = 0, response: bool = True
    ) -> None:
        if not self.connected or self.client is None or self.command_char is None:
            raise LinkError("not connected")
        async with self._press_lock:
            await self._write(command, response=response, value=value)

    async def _write(self, command: int, response: bool, value: int = 0) -> None:
        assert self.client is not None and self.command_char is not None
        frame = encode_command(command, value, self.device_type)
        last_error: Exception | None = None
        for attempt in range(2):
            try:
                await self.client.write_gatt_char(
                    self.command_char, frame, response=response
                )
                return
            except BleakError as exc:  # includes 'not connected' races
                last_error = exc
                if not self.client.is_connected:
                    raise LinkError(f"link lost while writing: {exc}") from exc
                await asyncio.sleep(0.05)
            except Exception as exc:  # noqa: BLE001
                last_error = exc
                await asyncio.sleep(0.05)
        raise LinkError(f"write failed: {last_error}")

    # --------------------------------------------------------------------- info

    def stats(self) -> dict:
        return {
            "address": self.address,
            "connected": self.connected,
            "report_char": self.report_char,
            "command_char": self.command_char,
            "reports": self.report_count,
            "replies": self.reply_count,
            "presses": self.presses,
            "bad_frames": self.bad_frames,
            "dropped_bytes": self.assembler.dropped_bytes,
        }
