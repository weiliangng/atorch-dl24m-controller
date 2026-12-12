"""High level DL24M controller.

Why this is not a register interface
------------------------------------
The DL24M speaks the legacy Atorch protocol (FF 55 ...).  Its report frames
carry measurements only - no setpoint, no load state - and the command set
offers nothing but the four front panel buttons plus a handful of counter
resets.  Verified on firmware 2.1: pressing ``SET``/``+`` while the load is
conducting changes the target on the LCD but not a single byte of the
report, so the target has to be tracked by the host and re-anchored by
measurement.

The front panel model is:

* ``SET``   cycles the edit cursor through five digits (0.1 / 1 / 10 / 100 /
  1000 W per click).  The visit order differs per firmware, so it is
  measured, not assumed.
* ``+ -``   add or subtract one click on the selected digit (carries and
  borrows propagate, ``-`` clamps at zero).
* ``OK``    toggles the load on/off.

Two pieces of state survive: the calibrated map cursor -> watts/click and
the setpoint.  Both are persisted, so re-learning the device is only needed
after a power cycle of the load or a lost host session.
"""

from __future__ import annotations

import asyncio
import dataclasses
import json
import logging
import math
import os
import tempfile
import time
from pathlib import Path

from .link import BleLink
from .protocol import Button, Command, Report

LOG = logging.getLogger(__name__)

DIGIT_STEPS = (0.1, 1.0, 10.0, 100.0, 1000.0)
# anchored to the package, so the state file does not depend on the cwd
DEFAULT_STATE_FILE = Path(__file__).resolve().parent.parent / "dl24m_state.json"
STATE_VERSION = 2


class DeviceError(RuntimeError):
    pass


class CalibrationError(DeviceError):
    pass


@dataclasses.dataclass
class Config:
    address: str | None = None
    name: str | None = "DL24M_BLE"
    max_w: float = 350.0  # never program a setpoint above this
    trip_w: float = 380.0  # measured power that forces the load off
    probe_limit_w: float = 150.0  # a cursor probe above this is a "big" digit
    probe_frames: int = 3
    verify_frames: int = 3
    classify_frames: int = 4
    i_on_a: float = 0.015  # current that counts as "something is flowing"
    idle_w: float = 1.5  # measured power below which the load is idle
    on_fraction: float = 0.3  # "running" = measured power above this fraction of the setpoint
    min_conducting_w: float = 3.0  # below this the DL24M does not conduct at all
    press_gap: float = 0.05
    cursor_gap: float = 0.12
    burst_settle: float = 0.3  # pause after a burst so the device can drain
    settle_timeout: float = 6.0
    fresh_delay: float = 0.2  # pause before sampling, so a frame cannot be stale
    state_path: Path | str = DEFAULT_STATE_FILE
    autorecover: bool = True
    save_state: bool = True


@dataclasses.dataclass
class State:
    steps: dict[int, float] = dataclasses.field(default_factory=dict)
    cursor: int = 0
    setpoint_w: float = 0.0
    load: str = "unknown"  # 'on' | 'off' | 'unknown'
    address: str = ""
    calibrated_at: float = 0.0
    saved_at: float = 0.0

    @property
    def calibrated(self) -> bool:
        return len(self.steps) == 5 and self.cursor in self.steps

    @property
    def cursor_step(self) -> float:
        return self.steps.get(self.cursor, 0.0)

    def as_dict(self) -> dict:
        return {
            "version": STATE_VERSION,
            "address": self.address,
            "steps": {str(k): v for k, v in sorted(self.steps.items())},
            "cursor": self.cursor,
            "setpoint_w": self.setpoint_w,
            "load": self.load,
            "calibrated_at": self.calibrated_at,
            "saved_at": self.saved_at,
        }

    @classmethod
    def from_dict(cls, data: dict) -> "State":
        return cls(
            steps={int(k): float(v) for k, v in data.get("steps", {}).items()},
            cursor=int(data.get("cursor", 0)) % 5,
            setpoint_w=float(data.get("setpoint_w", 0.0)),
            load=str(data.get("load", "unknown")),
            address=str(data.get("address", "")),
            calibrated_at=float(data.get("calibrated_at", 0.0)),
            saved_at=float(data.get("saved_at", 0.0)),
        )


def _nearest_step(watts: float) -> float:
    """Snap a measured click size onto the DL24M digit grid."""
    if watts < 0.3:
        return 0.1
    return min(DIGIT_STEPS, key=lambda step: abs(math.log10(watts / step)))


_BUTTONS = {
    "set": Button.SET,
    "ok": Button.OK,
    "on": Button.OK,
    "up": Button.UP,
    "plus": Button.UP,
    "+": Button.UP,
    "down": Button.DOWN,
    "minus": Button.DOWN,
    "-": Button.DOWN,
}


class DL24M:
    def __init__(
        self,
        config: Config | None = None,
        link: BleLink | None = None,
        log: logging.Logger | None = None,
    ) -> None:
        self.cfg = config or Config()
        self.log = log or LOG
        self.link = link or BleLink(self.cfg.address, self.cfg.name, log=self.log)
        self.state = self._load_state()
        self.lock = asyncio.Lock()
        self.trip_count = 0
        self.last_trip: dict | None = None
        self.notes: list[str] = []
        self._trip_task: asyncio.Task | None = None
        self._hold_ok_until = 0.0  # OK presses blocked right after a trip
        self._trip_override: float | None = None  # tighter limit during a blip
        self._probe_peak_w = 0.0
        self._probe_capture = False
        self.link.on_report(self._on_report)

    # ------------------------------------------------------------- state file

    def _load_state(self) -> State:
        path = Path(self.cfg.state_path)
        try:
            data = json.loads(path.read_text(encoding="utf-8"))
        except FileNotFoundError:
            return State()
        except (OSError, ValueError) as exc:
            LOG.warning("ignoring unreadable state file %s: %s", path, exc)
            return State()
        if data.get("version") != STATE_VERSION:
            LOG.info("state file version changed, starting fresh")
            return State()
        return State.from_dict(data)

    def save_state(self) -> None:
        if not self.cfg.save_state:
            return
        self.state.saved_at = time.time()
        path = Path(self.cfg.state_path)
        try:
            path.parent.mkdir(parents=True, exist_ok=True)
            fd, tmp = tempfile.mkstemp(dir=str(path.parent), prefix=".dl24m-", suffix=".tmp")
            with os.fdopen(fd, "w", encoding="utf-8") as handle:
                json.dump(self.state.as_dict(), handle, indent=2)
                handle.write("\n")
            os.replace(tmp, path)
        except OSError as exc:
            self.log.warning("could not save state to %s: %s", path, exc)

    # --------------------------------------------------------------- lifecycle

    async def connect(self, verify: bool = False) -> dict:
        """Connect and (optionally) check the persisted setpoint.

        ``verify=True`` draws power for a few seconds, so it is opt-in: a
        read-only command like ``status`` must never energise the load.  Every
        ``set`` verifies itself anyway, which is what actually catches a stale
        setpoint.
        """
        if self.cfg.address:
            self.link.address = self.cfg.address
        elif self.state.address:
            self.link.address = self.state.address
        await self.link.connect()
        self.state.address = self.link.address or ""
        await self.link.wait_reports(1, timeout=8.0)
        result: dict = {"checked": False}
        if verify:
            result = await self.resync()
            if not result.get("ok", True) and self.cfg.autorecover:
                self.log.warning("state check failed (%s) - recalibrating", result.get("reason"))
                result["recalibrated"] = await self.calibrate()
        else:
            # passive only: telemetry can prove the load is running, but a
            # decaying switch-off tail must not be mistaken for it
            if self.conducting:
                self.state.load = "on"
        self.save_state()
        return result

    async def close(self) -> None:
        try:
            if self.link.connected:
                await self.ensure_idle()
        except Exception as exc:  # noqa: BLE001
            self.log.warning("could not guarantee idle on close: %s", exc)
        await self.link.disconnect()
        self.save_state()

    # ------------------------------------------------------------------ reports

    @property
    def report(self) -> Report:
        report = self.link.last_report
        if report is None:
            raise DeviceError("no telemetry yet")
        return report

    def _on_report(self, report: Report) -> None:
        """Safety watchdog, called for every telemetry frame."""
        if self._probe_capture and report.power > self._probe_peak_w:
            self._probe_peak_w = report.power
        limit = self._trip_override if self._trip_override is not None else self.cfg.trip_w
        if report.current >= self.cfg.i_on_a and report.power > limit:
            already_handling = self._trip_task is not None and not self._trip_task.done()
            if not already_handling:
                self.trip_count += 1
                self.last_trip = {
                    "at": time.time(),
                    "power_w": round(report.power, 1),
                    "current_a": round(report.current, 3),
                    "limit_w": limit,
                }
                self.log.error(
                    "TRIP: %.1f W > %.1f W - switching the load off",
                    report.power,
                    limit,
                )
                self._trip_task = asyncio.get_running_loop().create_task(
                    self._emergency_off()
                )

    async def _emergency_off(self) -> None:
        try:
            self._hold_ok_until = time.monotonic() + 3.0
            await self.link.press(Button.OK, response=True)
            self.state.load = "off"
            await self.link.wait_reports(2, timeout=4.0)
        except Exception as exc:  # noqa: BLE001
            self.log.error("emergency off failed: %s", exc)
        finally:
            # the emergency press has landed (or failed); nothing else needs
            # to be held back any more
            self._hold_ok_until = 0.0

    async def wait(self, count: int = 1, timeout: float | None = None) -> Report:
        return await self.link.wait_reports(
            count, timeout if timeout is not None else self.cfg.settle_timeout
        )

    async def collect(self, count: int, timeout: float | None = None) -> list[Report]:
        await self.wait(1, timeout)
        reports = [self.report]
        for _ in range(count - 1):
            reports.append(await self.wait(1, timeout))
        return reports

    @property
    def conducting(self) -> bool:
        """True when the load is believed to be drawing its setpoint."""
        report = self.link.last_report
        if report is None:
            return False
        return report.power >= self._expect_power(self.state.setpoint_w)

    def _expect_power(self, setpoint_w: float) -> float:
        """Measured power that proves the load is running at ``setpoint_w``."""
        return max(self.cfg.idle_w, self.cfg.on_fraction * max(setpoint_w, 0.0))

    # ----------------------------------------------------------- load on / off

    async def _press(self, button: Button, count: int = 1) -> None:
        gap = self.cfg.cursor_gap if button is Button.SET else self.cfg.press_gap
        report = self.link.last_report
        self.log.debug(
            "press %s x%d (V=%.1f I=%.3f P=%.2f)",
            button.name,
            count,
            report.voltage if report else 0.0,
            report.current if report else 0.0,
            report.power if report else 0.0,
        )
        await self.link.press(button, count=count, gap=gap, response=True)
        if count >= 4 or button is Button.SET:
            # the DL24M bridges BLE to a slow serial link; a burst that is
            # followed immediately by another press can land out of order
            await asyncio.sleep(self.cfg.burst_settle)

    async def _wait_hold(self) -> None:
        """Wait until an in-flight emergency OFF has had time to land."""
        wait = self._hold_ok_until - time.monotonic()
        if wait > 0:
            await asyncio.sleep(wait)

    async def _classify(self, frames: int | None = None) -> dict:
        """Watch ``frames`` reports and classify the load.

        The DL24M's reported current does not stop when the MOSFET opens: it
        decays for 10-30 s (8 W at +1 s, 1.9 W at +12 s after switching a
        100 W load off).  A level threshold therefore cannot tell "off and
        decaying" from "running at a few watts" - the trend can: a power load
        holds its setpoint, so a steady reading is a running load and a
        falling one is a switch-off transient.

        Returns ``{"state": idle|decaying|steady, "report": ..., "samples": [...]}``.
        """
        frames = frames or self.cfg.classify_frames
        samples = await self.collect(max(frames, 2))
        powers = [s.power for s in samples]
        last = samples[-1]
        if last.power < self.cfg.idle_w:
            state = "idle"
        elif powers[-1] <= 0.7 * max(powers[0], 1e-9):
            # a power load holds its setpoint, so a 30 % fall within a few
            # frames is the switch-off transient, never a running load
            state = "decaying"
        else:
            state = "steady"
        return {"state": state, "report": last, "samples": samples, "powers": powers}

    async def _fresh(self, delay: float | None = None) -> Report:
        """Wait for a report composed *after* now.

        The stream is 1 Hz, so a frame can already be in flight when a press
        goes out.  A short pause guarantees the next frame reflects the press
        rather than the state before it - which is what makes one sample
        enough to see a transition, instead of timing several frames.
        """
        if delay is None:
            delay = self.cfg.fresh_delay
        if delay:
            await asyncio.sleep(delay)
        return await self.wait(1)

    def _idle_threshold(self) -> float:
        """Power below which nothing meaningful can be flowing."""
        return max(self.cfg.idle_w, 0.5 * self._expect_power(self.state.setpoint_w))

    async def ensure_idle(self, max_toggles: int = 3, fast: bool = True) -> Report:
        """Make sure no current is flowing (the MOSFET may still be armed)."""
        report = self.link.last_report
        if not (fast and report is not None and self.link.report_age < 1.5):
            report = await self._fresh(0.0)
        trips_at_entry = self.trip_count
        for attempt in range(max_toggles + 1):
            if report.power <= self._idle_threshold():
                # idle, or the tail of a switch-off: nothing significant flows
                self.state.load = "off"
                return report
            if attempt == max_toggles:
                break
            await self._wait_hold()
            if self._trip_task is not None and not self._trip_task.done():
                # an emergency stop is in flight: let it land, then look again
                await self._trip_task
                report = await self._fresh()
                continue
            if self.trip_count > trips_at_entry:
                continue  # the safety trip already switched the load off
            self.log.info(
                "load drawing %.2f W - pressing OK to stop (attempt %d)",
                report.power,
                attempt + 1,
            )
            await self._press(Button.OK)
            report = await self._fresh()
        raise DeviceError(
            f"load still drawing {report.power:.2f} W after {max_toggles} OK presses"
        )

    async def _ensure_conducting(self, max_toggles: int = 2) -> Report:
        """Switch the load on and prove it with telemetry."""
        if self.state.setpoint_w < self.cfg.min_conducting_w:
            raise DeviceError(
                f"cannot verify conduction at {self.state.setpoint_w:.1f} W "
                f"(the DL24M does not conduct below ~{self.cfg.min_conducting_w:.0f} W)"
            )
        expect = self._expect_power(self.state.setpoint_w)
        trips_at_entry = self.trip_count
        recent = self.link.last_report
        if recent is not None and self.link.report_age < 1.5 and recent.power >= expect:
            # a power load holds its setpoint, so one fresh frame is enough
            self.state.load = "on"
            return recent
        report = await self._fresh(0.0) if recent is None else recent
        for attempt in range(max_toggles + 1):
            if report.power >= expect:
                self.state.load = "on"
                return report
            if attempt == max_toggles:
                break
            await self._wait_hold()
            if self.trip_count > trips_at_entry:
                continue
            self.log.info(
                "no power at a %.1f W setpoint - pressing OK to start",
                self.state.setpoint_w,
            )
            await self._press(Button.OK)
            report = await self._fresh()
        raise DeviceError(
            f"load did not reach its {self.state.setpoint_w:.1f} W setpoint"
        )

    async def load_on(self) -> dict:
        async with self.lock:
            report = await self._ensure_conducting(max_toggles=2)
            self.save_state()
            data = self._snapshot()
            data["power_w"] = round(report.power, 2)
            return data

    async def load_off(self) -> dict:
        async with self.lock:
            await self.ensure_idle()
            self.save_state()
            return self._snapshot()

    # ---------------------------------------------------------------- setpoint

    async def zero_counter(self) -> None:
        """Drive the setpoint to 0 using only DOWN presses (always safe).

        DOWN is monotone and clamps at zero, so 12 clicks on each of the five
        cursor positions zero every digit - 65 presses instead of the 732
        press sweep of the old implementation.
        """
        self.log.info("zeroing the setpoint counter")
        for _ in range(5):
            await self._press(Button.SET)
            self.state.cursor = (self.state.cursor + 1) % 5
            await self._press(Button.DOWN, 12)
        self.state.setpoint_w = 0.0
        self.save_state()

    async def _probe_clicks(self, clicks: int) -> tuple[float, dict]:
        """Click UP ``clicks`` times on the current digit and measure the jump."""
        trips_before = self.trip_count
        self._probe_peak_w = 0.0
        self._probe_capture = True
        self._trip_override = self.cfg.probe_limit_w
        details: dict = {"clicks": clicks}
        try:
            await self._press(Button.UP, clicks)
            details["started"] = await self._conducting_loose(trips_before)
            await self.collect(self.cfg.probe_frames)
        finally:
            self._probe_capture = False
            peak = self._probe_peak_w
            await self.ensure_idle()
            self._trip_override = None
            # zero the whole digit: the probe may have carried upwards
            await self._press(Button.DOWN, clicks + 12)
        aborted = peak > self.cfg.probe_limit_w or self.trip_count > trips_before
        step = 1000.0 if aborted else _nearest_step(peak / clicks)
        details.update(power_w=round(peak, 2), aborted=aborted, step_w=step)
        return step, details

    async def _probe_current_digit(self) -> tuple[float, dict]:
        """Return (watts per click, details) for the currently selected digit.

        A single click is the least intrusive probe, but it cannot tell the
        0.1 W digit apart from a click that simply did not land.  When the
        reading is too small to judge, the digit is probed again with ten
        clicks, which lifts even the 0.1 W digit to a measurable watt.
        """
        step, details = await self._probe_clicks(1)
        if details["power_w"] >= 0.3 or details["aborted"]:
            return step, details
        step, details = await self._probe_clicks(10)
        details["retried"] = True
        return step, details

    async def _conducting_loose(self, trips_before: int | None = None) -> bool:
        """Make the load conduct without knowing its current switch position.

        Pressing OK twice always restores the original switch position, so
        this is safe even when the state is unknown; the only case where no
        power appears is the 0.1 W digit, which is exactly the case the
        caller treats as "no reading".
        """
        if trips_before is None:
            trips_before = self.trip_count
        verdict = await self._classify()
        if verdict["state"] == "steady":
            return True
        await self._wait_hold()
        trips0 = self.trip_count
        if trips0 > trips_before:
            # a trip already switched the load off; pressing OK again would
            # switch it straight back on
            return False
        await self._press(Button.OK)
        verdict = await self._classify()
        if verdict["state"] == "steady" and verdict["report"].power >= self.cfg.idle_w:
            return True
        if self.trip_count > trips0:
            return False
        await self._press(Button.OK)
        await self._classify()
        return False

    async def _measure(self, frames: int = 2, leave_on: bool = False) -> list[Report]:
        """Switch the load on, sample ``frames`` reports, switch it off.

        If the load refuses to conduct (a stale setpoint, or a setpoint below
        what the source can drive) the reports are returned anyway - the
        caller compares measured power against the expected value, which is
        exactly how a wrong setpoint is detected.

        ``leave_on`` skips the final switch-off, which is what "set and run"
        wants: the verification blip doubles as the switch-on.
        """
        # a blip must never be allowed to run away: if the setpoint is not
        # what we think it is, cut it at the first frame above this
        self._trip_override = min(
            self.cfg.trip_w, max(25.0, 3.0 * self.state.setpoint_w)
        )
        started = True
        try:
            await self._ensure_conducting()
        except DeviceError as exc:
            started = False
            self.log.warning("measurement blip could not start the load: %s", exc)
        try:
            reports = await self.collect(frames)
        finally:
            if not (leave_on and started):
                await self.ensure_idle()
            self._trip_override = None
        return reports

    async def _calibrate_locked(self) -> dict:
        # Zero first: at a zero setpoint nothing can conduct, so this is safe
        # even when the tracked state is completely wrong.  The switch parity
        # is then handled by each probe.
        await self.zero_counter()
        self.state.load = "unknown"
        self.state.steps = {}
        probes: list[dict] = []
        start = self.state.cursor
        for _ in range(5):
            step, details = await self._probe_current_digit()
            details["cursor"] = self.state.cursor
            probes.append(details)
            self.state.steps[self.state.cursor] = step
            self.log.info(
                "cursor %d: %.1f W per click (measured %.2f W)",
                self.state.cursor,
                step,
                details["power_w"],
            )
            await self._press(Button.SET)
            self.state.cursor = (self.state.cursor + 1) % 5
        assert self.state.cursor == start

        found = sorted(self.state.steps.values())
        if found != sorted(DIGIT_STEPS):
            raise CalibrationError(
                f"unexpected digit map {found} (expected {list(DIGIT_STEPS)}); "
                f"probe data: {probes}"
            )
        self.state.setpoint_w = 0.0
        self.state.calibrated_at = time.time()
        self.state.load = "unknown"
        self.save_state()
        self.log.info("calibration complete: %s", self.state.steps)
        return {
            "ok": True,
            "steps": {str(k): v for k, v in sorted(self.state.steps.items())},
            "cursor": self.state.cursor,
            "probes": probes,
        }

    async def calibrate(self) -> dict:
        async with self.lock:
            return await self._calibrate_locked()

    async def recover(self) -> dict:
        """Force a full re-learn (zero the counter, then calibrate)."""
        async with self.lock:
            await self.zero_counter()
            return await self._calibrate_locked()

    async def align(self) -> dict:
        """Re-anchor the cursor map by measuring the digit under the cursor.

        A lost press is unavoidable over BLE, and a single lost ``SET``
        shifts the whole cursor map by one position - which makes a "30 W"
        placement land on the 1000 W digit.  Measuring the digit under the
        cursor reveals that shift for the cost of one protected blip, so the
        stored map can be rotated instead of re-learning everything.
        """
        async with self.lock:
            return await self._align_locked()

    async def _align_locked(self) -> dict:
        if not self.state.calibrated:
            return await self._calibrate_locked()
        await self.zero_counter()
        self.state.load = "unknown"
        await self.ensure_idle()
        step, details = await self._probe_current_digit()
        matches = [i for i, value in self.state.steps.items() if abs(value - step) < 1e-6]
        if not matches:
            raise CalibrationError(
                f"measured a {step} W digit which is not in the stored map "
                f"{self.state.steps} - a full calibration is needed"
            )
        shift = (self.state.cursor - matches[0]) % 5
        if shift:
            old = dict(self.state.steps)
            self.state.steps = {i: old[(i - shift) % 5] for i in range(5)}
            self.log.warning(
                "cursor map was %d position(s) out of step - rotated to %s",
                shift,
                self.state.steps,
            )
        self.state.setpoint_w = 0.0
        self.save_state()
        return {
            "shift": shift,
            "measured_step_w": step,
            "cursor": self.state.cursor,
            "steps": {str(k): v for k, v in sorted(self.state.steps.items())},
            "probe": details,
        }

    def _position_for_step(self, step: float) -> int:
        for index, value in self.state.steps.items():
            if abs(value - step) < 1e-6:
                return index
        raise CalibrationError(f"no cursor position with {step} W per click")

    async def _move_cursor_to(self, step: float) -> None:
        target = self._position_for_step(step)
        presses = (target - self.state.cursor) % 5
        if presses:
            await self._press(Button.SET, presses)
            self.state.cursor = target

    async def _place_locked(self, target_w: float, precision_w: float = 1.0) -> dict:
        if not self.state.calibrated:
            raise CalibrationError("cursor map unknown - run calibrate() first")
        target_w = max(0.0, min(float(target_w), self.cfg.max_w))
        before = self.state.setpoint_w
        moves: list[dict] = []

        quantum = max(precision_w, 0.1)
        coarse = 10.0 if quantum < 10.0 else 100.0
        await self._move_cursor_to(coarse)
        clicks = int(round((target_w - self.state.setpoint_w) / coarse))
        if clicks:
            await self._press(Button.UP if clicks > 0 else Button.DOWN, abs(clicks))
            self.state.setpoint_w += clicks * coarse
            moves.append({"step_w": coarse, "clicks": clicks})

        if quantum < coarse:
            await self._move_cursor_to(quantum if quantum >= 1.0 else 0.1)
            clicks = int(round((target_w - self.state.setpoint_w) / quantum))
            if clicks:
                await self._press(Button.UP if clicks > 0 else Button.DOWN, abs(clicks))
                self.state.setpoint_w += clicks * quantum
                moves.append({"step_w": quantum, "clicks": clicks})

        self.state.setpoint_w = round(max(0.0, self.state.setpoint_w), 3)
        self.save_state()
        return {
            "setpoint_w": self.state.setpoint_w,
            "requested_w": target_w,
            "was_w": round(before, 2),
            "moves": moves,
            "cursor_step_w": self.state.cursor_step,
        }

    async def _trim_locked(
        self, residual_w: float, target_w: float, quantum: float = 1.0
    ) -> dict | None:
        """Correct a small setpoint error using the measured power.

        The tracked setpoint can drift from the device's by a few watts (a
        lost click, more often than not), which a percentage tolerance would
        let through.  Because the load is a power load, the measured residual
        *is* the error, so it can be clicked away directly instead of
        re-learning the whole cursor map.

        Afterwards the tracked setpoint is set to the *target*: the clicks were
        computed from the measurement, so the device now sits at the target and
        keeping the old (wrong) bookkeeping would reintroduce the error on the
        next set.
        """
        clicks = int(round(residual_w / quantum))
        if clicks == 0 or abs(clicks) > 20:
            return None
        await self._move_cursor_to(quantum)
        await self._press(Button.DOWN if clicks > 0 else Button.UP, abs(clicks))
        self.state.setpoint_w = round(target_w, 3)
        self.save_state()
        self.log.info(
            "trimmed %+d click(s) of %.1f W; setpoint is now tracked as %.1f W",
            -clicks,
            quantum,
            self.state.setpoint_w,
        )
        return {"clicks": -clicks, "step_w": quantum, "setpoint_w": self.state.setpoint_w}

    async def _verify_locked(
        self, target_w: float | None = None, leave_on: bool = False
    ) -> dict:
        """Blip the load on and compare measured power with the target.

        ``target_w`` is what the caller asked for; the tracked setpoint may
        legitimately differ from it by the amount the trim removed.  Without
        a target the tracked setpoint is used.
        """
        setpoint = self.state.setpoint_w
        expected = setpoint if target_w is None else target_w
        trips_before = self.trip_count
        reports = await self._measure(frames=self.cfg.verify_frames, leave_on=leave_on)
        power = sum(r.power for r in reports) / max(len(reports), 1)
        peak = max((r.power for r in reports), default=0.0)
        tolerance = max(1.5, 0.06 * expected)
        tripped = self.trip_count > trips_before
        return {
            "setpoint_w": setpoint,
            "expected_w": expected,
            "measured_w": round(power, 2),
            "peak_w": round(peak, 2),
            "residual_w": round(power - expected, 2),
            "match": (not tripped) and abs(power - expected) <= tolerance,
            "tripped": tripped,
            "voltage_v": round(self.report.voltage, 2),
            "frames": len(reports),
        }

    async def set_watts(
        self,
        target_w: float,
        verify: bool | None = None,
        run: bool = False,
        precision_w: float = 1.0,
    ) -> dict:
        """Program the setpoint, optionally verify it and leave the load on."""
        async with self.lock:
            target_w = max(0.0, min(float(target_w), self.cfg.max_w))
            if not self.state.calibrated:
                calibrate = await self._calibrate_locked()
            else:
                calibrate = None
            await self.ensure_idle()
            placed = await self._place_locked(target_w, precision_w)
            if calibrate:
                placed["calibrated"] = True

            do_verify = bool(self.cfg.verify_frames) if verify is None else verify
            if do_verify and self.state.setpoint_w >= self.cfg.min_conducting_w:
                # "set and run" keeps the load on after the verification blip
                leave_on = bool(run) and self.state.setpoint_w >= self.cfg.min_conducting_w
                measurement = await self._verify_locked(target_w, leave_on=leave_on)
                placed["measurement"] = measurement
                if (
                    not measurement["match"]
                    and measurement["measured_w"] < 0.5
                    and self.state.setpoint_w < 10.0
                ):
                    # nothing at all flowed: this unit does not conduct at a
                    # setpoint this small, no amount of recalibration helps
                    placed["note"] = (
                        "no current drawn - below this load's conduction floor; "
                        "raise the setpoint"
                    )
                elif not measurement["match"] and self.cfg.autorecover:
                    if leave_on:
                        await self.ensure_idle()
                    trimmed = await self._trim_locked(
                        measurement["residual_w"], target_w, precision_w
                    )
                    if trimmed:
                        placed.update(trimmed=trimmed)
                        placed["measurement"] = await self._verify_locked(target_w)
                    if not placed["measurement"]["match"]:
                        self.log.warning(
                            "setpoint check failed (residual %+.1f W) - re-anchoring the cursor",
                            placed["measurement"]["residual_w"],
                        )
                        recovery = {"aligned": await self._align_locked()}
                        placed = await self._place_locked(target_w, precision_w)
                        placed.update(recovery)
                        if self.state.setpoint_w >= self.cfg.min_conducting_w:
                            placed["measurement"] = await self._verify_locked(target_w)
                        if not placed["measurement"]["match"]:
                            self.log.warning("re-anchoring did not help - full calibration")
                            recovery["calibrated"] = await self._calibrate_locked()
                            placed = await self._place_locked(target_w, precision_w)
                            placed.update(recovery)
                            if self.state.setpoint_w >= self.cfg.min_conducting_w:
                                placed["measurement"] = await self._verify_locked(target_w)

            if run and self.state.setpoint_w >= self.cfg.min_conducting_w:
                if placed.get("measurement", {}).get("tripped"):
                    placed["note"] = "not switched on: the verification tripped the safety limit"
                elif not self.conducting:
                    await self._ensure_conducting()
            elif run:
                self.notes.append(
                    "run requested below the conduction threshold - the load was armed "
                    "but cannot draw current"
                )
                await self._press(Button.OK)
                self.state.load = "unknown"
            self.save_state()
            return placed

    async def verify(self) -> dict:
        async with self.lock:
            return await self._verify_locked()

    async def measure(self, frames: int = 3) -> dict:
        """Blip the load on and report the measured power (no comparison)."""
        async with self.lock:
            await self.ensure_idle()
            reports = await self._measure(frames=frames)
            powers = [r.power for r in reports]
            return {
                "setpoint_w": self.state.setpoint_w,
                "measured_w": round(sum(powers) / max(len(powers), 1), 2),
                "peak_w": round(max(powers, default=0.0), 2),
                "voltage_v": round(reports[-1].voltage, 2),
                "current_a": round(reports[-1].current, 4),
                "frames": len(reports),
            }

    async def wait_current_below(self, amps: float, frames: int = 12) -> Report:
        """Wait for a switch-off transient to fall below ``amps``.

        Only used by the compatibility shell, which has to speak the old
        ``I < 0.25 A`` convention that ``cap_load_guard.ps1`` was built on.
        """
        report = await self.wait(1)
        for _ in range(frames):
            if report.current < amps:
                return report
            report = await self.wait(1)
        return report

    async def resync(self) -> dict:
        """Check the persisted tracking against the device."""
        async with self.lock:
            if not self.state.calibrated:
                return {"ok": False, "reason": "not calibrated"}
            await self.ensure_idle()
            if self.state.setpoint_w < self.cfg.min_conducting_w:
                # we believe the setpoint is zero; if power still flows the
                # tracking is stale, and zeroing the counter is the one
                # recovery that needs no measurement
                verdict = await self._classify()
                if (
                    verdict["state"] == "steady"
                    and verdict["report"].power > self.cfg.idle_w
                ):
                    self.log.warning(
                        "tracked setpoint is zero but the load draws %.1f W - re-zeroing",
                        verdict["report"].power,
                    )
                    await self.ensure_idle()
                    await self.zero_counter()
                    return {
                        "ok": True,
                        "verified": True,
                        "reason": "tracking was stale, the counter has been re-zeroed",
                        "measured_w": round(verdict["report"].power, 2),
                    }
                return {
                    "ok": True,
                    "verified": False,
                    "reason": "setpoint is zero - nothing to compare against",
                }
            measurement = await self._verify_locked()
            return {
                "ok": measurement["match"],
                "verified": True,
                "reason": "measured power matches the tracked setpoint"
                if measurement["match"]
                else "measured power does not match the tracked setpoint",
                "measurement": measurement,
            }

    # ------------------------------------------------------------------ status

    def _snapshot(self) -> dict:
        report = self.link.last_report
        data = {
            "connected": self.link.connected,
            "load": self.state.load,
            "conducting": self.conducting,
            "setpoint_w": round(self.state.setpoint_w, 2),
            "calibrated": self.state.calibrated,
            "cursor": self.state.cursor,
            "cursor_step_w": self.state.cursor_step,
            "steps": {str(k): v for k, v in sorted(self.state.steps.items())},
            "max_w": self.cfg.max_w,
            "trip_w": self.cfg.trip_w,
            "trip_count": self.trip_count,
            "last_trip": self.last_trip,
            "notes": self.notes[-5:],
            "link": self.link.stats(),
        }
        if report is not None:
            data["telemetry"] = report.as_dict()
            data["telemetry_age_s"] = round(self.link.report_age, 2)
        else:
            data["telemetry"] = None
        return data

    def status(self) -> dict:
        return self._snapshot()

    # ----------------------------------------------------------------- helpers

    async def press_button(self, name: str, count: int = 1) -> dict:
        button = _BUTTONS.get(name.lower())
        if button is None:
            raise ValueError(f"unknown button {name!r} (use set/ok/up/down)")
        async with self.lock:
            await self._press(button, count)
            if button is Button.SET:
                self.state.cursor = (self.state.cursor + count) % 5
            elif button is Button.OK:
                self.state.load = "unknown"
            self.save_state()
            await self.wait(1)
            return {"button": button.name, "count": count, **self._snapshot()}

    async def reset_counters(self, which: str = "all") -> dict:
        commands = {
            "energy": Command.RESET_ENERGY,
            "capacity": Command.RESET_CAPACITY,
            "runtime": Command.RESET_RUNTIME,
            "all": Command.RESET_ALL,
        }
        if which not in commands:
            raise DeviceError(f"which must be one of {sorted(commands)}")
        async with self.lock:
            await self.link.write_command(commands[which])
            return {"reset": which}

    async def raw_command(self, command: int, value: int = 0) -> dict:
        async with self.lock:
            await self.link.write_command(command, value)
            return {"command": command, "value": value, "replies": self.link.reply_count}
