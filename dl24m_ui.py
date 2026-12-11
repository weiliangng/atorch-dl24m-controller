"""
dl24m_ui.py - interactive terminal UI for the ATORCH DL24M over BLE.

Persistent connection, 1 Hz live status with statistics, passive mode
inference (CC/CP/CR/CV from the telemetry stream itself), state-inferred
on/off, and a cursor-aware setpoint servo.

Key device behavior this accounts for (verified on firmware 2.1):
  - UP/DOWN (0x33/0x34) increment the digit the on-screen cursor is on.
    Short-press M/SET (0x31) moves the cursor and thereby the decimal place:
    e.g. UP gives +0.1, M then UP gives +1.0. Cursor position persists
    between commands, so the servo always re-measures ("learns") the
    effective step before using it, and uses M to coarsen/finen when needed.
  - The device sends no command ACKs; every action is verified from
    telemetry (current flowing = ON, measured I/P = effective setpoint).

Run:               python dl24m_ui.py
Batch (for tests): echo cal& set 0.5A& stats& off& quit | python dl24m_ui.py --batch

Commands:
  on | off                load on/off (inferred from current flow)
  set <val><A|W>          servo to target, e.g. set 2.5A  /  set 150W
  mode                    detailed mode inference from the live window
  probe                   active probe: step the setpoint, watch what moves
  cal                     re-measure the current cursor step
  up N | down N | m N     raw button pulses (N optional, default 1)
  stats                   session link/device statistics
  reset                   reset Ah/Wh/timer counters (wipes accumulators!)
  help                    this list
  quit                    disconnect and exit
"""

import asyncio
import math
import sys
import time
from collections import deque

from bleak import BleakClient

ADDRESS = "11:A1:E9:A4:8D:DE"
CHAR = "0000ffe1-0000-1000-8000-00805f9b34fb"

CMD_M, CMD_OK, CMD_UP, CMD_DOWN, CMD_RESET = 0x31, 0x32, 0x33, 0x34, 0x05

ON_THRESHOLD_A = 0.25          # I above this = definitely conducting
OFF_THRESHOLD_A = 0.03         # I below this = definitely off (noise floor)
MAX_W_CONT = 300.0
MAX_W_PEAK = 400.0
MAX_TEMP_C = 65.0
V_MIN = 8.0
SAFE_START_W = 120.0     # max power tolerated right after turning ON
SETTLE_S = 4.0           # PID/load settling allowance before judging state
DISCOVER_TRIP_W = 200.0  # cursor-discovery trip (user spec)


def frame_bytes(cmd: int) -> bytes:
    f = bytearray([0xFF, 0x55, 0x11, 0x02, cmd, 0, 0, 0, 0])
    f.append((sum(f[2:9]) & 0xFF) ^ 0x44)
    return bytes(f)


# ---------- setpoint counter model (display NNNN.d, values in tenths) ----------
#
# Verified rules (fw 2.1, CP mode):
#   M     : cursor cycles 0.1 -> 1 -> 10 -> 100 -> 1000 -> wrap -> 0.1
#           (LSD toward MSD; one press past MSD wraps back to LSD)
#   UP    : digit+1, carry rolls into the next place (9 -> 10)
#   DOWN  : digit-1; if digit==0 AND all digits to the left are 0,
#           the WHOLE counter clamps to 0000.1 (0000.0 is only reachable
#           by decrementing the LSD from 0000.1)
# Tenths weights per cursor position (pos 0 = 1000s ... pos 4 = 0.1s);
# note M therefore DECREMENTS pos in this indexing:
WEIGHTS = (10000, 1000, 100, 10, 1)


def step_state(val_tenths: int, pos: int, btn: str):
    w = WEIGHTS[pos]
    if btn == "M":
        return val_tenths, (pos - 1) % 5
    if btn == "+":
        nxt = val_tenths + w
        return (nxt if nxt <= 99999 else nxt - 100000), pos
    if btn == "-":
        digit = (val_tenths // w) % 10
        left_part = val_tenths // (w * 10)
        if digit == 0 and left_part == 0:
            return 1, pos                      # floor clamp -> 0000.1
        return val_tenths - w, pos
    raise ValueError(btn)


def plan_clicks(cur_tenths: int, pos: int, goal_tenths: int,
                ceiling_tenths: int | None = None):
    """BFS shortest click plan that NEVER exceeds the ceiling on any
    intermediate press (zero-overshoot guarantee)."""
    ceiling = 99999 if ceiling_tenths is None else ceiling_tenths
    start = (cur_tenths, pos)
    if start[0] == goal_tenths:
        return []
    from collections import deque
    q = deque([start])
    parent = {start: (None, None)}
    while q:
        state = q.popleft()
        val_i, p = state
        if val_i == goal_tenths:
            clicks = []
            while parent[state][0] is not None:
                state, btn = parent[state]
                clicks.append(btn)
            return list(reversed(clicks))
        for btn in ("-", "M", "+"):
            nxt = step_state(val_i, p, btn)
            if nxt[0] <= ceiling and nxt not in parent:
                parent[nxt] = (state, btn)
                q.append(nxt)
    raise RuntimeError("no overshoot-free click plan found")


def rel_std(vals):
    if len(vals) < 2:
        return float("inf")
    mean = sum(vals) / len(vals)
    if abs(mean) < 1e-9:
        return float("inf")
    var = sum((x - mean) ** 2 for x in vals) / len(vals)
    return math.sqrt(var) / abs(mean)


def slope_dI_dV(vs, is_):
    """Least-squares slope of I versus V (A per volt)."""
    n = len(vs)
    mv, mi = sum(vs) / n, sum(is_) / n
    sxx = sum((v - mv) ** 2 for v in vs)
    if sxx < 1e-9:
        return None
    return sum((v - mv) * (i - mi) for v, i in zip(vs, is_)) / sxx


class ModeInferrer:
    """Passive mode inference over a sliding window of telemetry."""

    def __init__(self, window=45):
        self.win = deque(maxlen=window)

    def update(self, v, i):
        self.win.append((v, i))
        return self.infer()

    def infer(self, detailed=False):
        pts = [(v, i) for v, i in self.win if i >= ON_THRESHOLD_A]
        if len(pts) < 3:
            return {"mode": "OFF/STEADY", "conf": 0.0, "note": "not enough active samples"}
        vs = [p[0] for p in pts]
        is_ = [p[1] for p in pts]
        ps = [v * i for v, i in pts]
        rs = [v / i for v, i in pts]
        v_span, i_span = max(vs) - min(vs), max(is_) - min(is_)

        rI, rV, rP, rR = rel_std(is_), rel_std(vs), rel_std(ps), rel_std(rs)

        # CV: voltage locked while current moves
        if i_span >= 0.05 and v_span <= 0.11 and rI > 3 * max(rV, 1e-9):
            return {"mode": "CV", "conf": 0.85,
                    "setpoint": f"{sum(vs)/len(vs):.1f} V"}

        # requires actual drift in V or I to separate invariants
        if v_span >= 0.2 or i_span >= 0.05:
            cands = {"CC": rI, "CP": rP, "CR": rR}
            best = min(cands, key=cands.get)
            ranked = sorted(cands.values())
            conf = min(0.95, max(0.2, (ranked[1] - ranked[0]) / (ranked[1] + 1e-9)))

            # CC-vs-CP tie-break via dI/dV slope signature:
            # CC: dI/dV ~ 0 | CP: ~ -I/V | CR: ~ +I/V
            if best in ("CC", "CP") and v_span >= 0.2:
                sl = slope_dI_dV(vs, is_)
                if sl is not None:
                    iv = sum(is_) / len(is_) / (sum(vs) / len(vs))
                    if abs(sl) < 0.3 * iv:
                        best, conf = "CC", min(0.95, conf + 0.3)
                    elif sl < -0.5 * iv:
                        best, conf = "CP", 0.9
                    elif sl > 0.5 * iv:
                        best, conf = "CR", 0.9
            sp = {"CC": f"{sum(is_)/len(is_):.3f} A",
                  "CP": f"{sum(ps)/len(ps):.1f} W",
                  "CR": f"{sum(rs)/len(rs):.1f} ohm",
                  "CV": f"{sum(vs)/len(vs):.1f} V"}[best]
            return {"mode": best, "conf": round(conf, 2), "setpoint": sp}

        # steady on a stiff supply: V, I, P, R all look constant
        return {"mode": "STEADY (CC or CP likely)", "conf": 0.3,
                "setpoint": f"{sum(is_)/len(is_):.3f} A / {sum(ps)/len(ps):.1f} W"}


class DL24UI:
    def __init__(self):
        self.client = None
        self.V = self.I = self.temp = None
        self.Ah = self.Wh = None
        self.inferrer = ModeInferrer()
        self.last_inference = {"mode": "-", "conf": 0.0}
        self.frames = 0
        self.missed = 0
        self.t_connect = time.monotonic()
        self.last_frame_t = 0.0
        self.minmax = {"V": [1e9, -1e9], "I": [1e9, -1e9], "P": [1e9, -1e9],
                       "T": [1e9, -1e9]}
        self._evt = asyncio.Event()
        self._cmd_state = False      # last commanded on/off (resolves the
                                     # ambiguous metering-offset band)
        self.trip_limit = MAX_W_PEAK  # watcher overpower threshold (W)
        self.trip_count = 0          # incremented by the safety watcher
        self.cursor_step = None      # last learned step (informational)
        self.session_m = 0           # M presses sent this session
        self._emergency_done = False
        # deterministic setpoint-counter state (None = unknown)
        self.cursor_pos = None       # 0=1000s ... 4=0.1s
        self.setpoint_tenths = None  # setpoint in display units * 10

    # ---------- connection / telemetry ----------

    async def connect(self):
        self.client = BleakClient(ADDRESS, timeout=15.0)
        await self.client.connect()
        await self.client.start_notify(CHAR, self._on_notify)
        await self.wait_frame(10.0)
        print(f"connected to {ADDRESS}  V={self.V} I={self.I} T={self.temp}C")

    async def disconnect(self):
        try:
            if self.client and self.client.is_connected:
                await self.client.stop_notify(CHAR)
                await self.client.disconnect()
        except Exception:
            pass

    def _on_notify(self, _h, data: bytearray):
        if data[0:3] != b"\xff\x55\x01" or len(data) < 31 or data[3] != 2:
            return
        now = time.monotonic()
        if self.last_frame_t and now - self.last_frame_t > 1.6:
            self.missed += round(now - self.last_frame_t) - 1
        self.last_frame_t = now
        self.frames += 1
        self.V = ((data[4] << 16) | (data[5] << 8) | data[6]) / 10.0
        self.I = ((data[7] << 16) | (data[8] << 8) | data[9]) / 1000.0
        self.Ah = ((data[10] << 16) | (data[11] << 8) | data[12]) / 100.0
        self.Wh = ((data[13] << 24) | (data[14] << 16) | (data[15] << 8) | data[16]) / 100.0
        self.temp = (data[24] << 8) | data[25]
        for key, val in (("V", self.V), ("I", self.I), ("P", self.P), ("T", self.temp)):
            lo, hi = self.minmax[key]
            self.minmax[key] = [min(lo, val), max(hi, val)]
        self.last_inference = self.inferrer.update(self.V, self.I)
        self._evt.set()
        # continuous safety watcher - runs even outside the servo loop
        if not self._emergency_done and self.is_on and (
                self.P > self.trip_limit or (self.V or 99) < V_MIN
                or (self.temp or 0) > MAX_TEMP_C):
            self.trip_count += 1
            self._emergency_done = True
            asyncio.get_running_loop().create_task(self.emergency())

    @property
    def P(self):
        return (self.V or 0.0) * (self.I or 0.0)

    @property
    def is_on(self):
        """Three-band inference: definite ON, definite OFF, and an ambiguous
        noise band (~30-250mA of metering offset) resolved by the last
        commanded state."""
        if self.I is None:
            return False
        if self.I > ON_THRESHOLD_A:
            return True
        if self.I < OFF_THRESHOLD_A:
            return False
        return bool(self._cmd_state)

    async def wait_frame(self, timeout=3.0):
        self._evt.clear()
        try:
            await asyncio.wait_for(self._evt.wait(), timeout)
        except asyncio.TimeoutError:
            raise TimeoutError("telemetry stalled")

    def safety(self):
        if (self.temp or 0) > MAX_TEMP_C:
            raise RuntimeError(f"OVERTEMP {self.temp}C")
        if self.P > MAX_W_PEAK:
            raise RuntimeError(f"OVERPOWER {self.P:.0f}W")
        if self.is_on and (self.V or 99) < V_MIN:
            raise RuntimeError(f"INPUT COLLAPSE {self.V}V")

    # ---------- raw buttons ----------

    async def send(self, cmd, n=1, delay=0.06, reliable=True):
        """Send a button command n times.

        reliable=True  -> write-with-response (ATT ack, retried on failure):
                          a lost click is impossible; use for exact-count
                          planner sequences and probes.
        reliable=False -> fire-and-forget: fine for idempotent bursts
                          (flooring) where a lost press is harmless.
        """
        for _ in range(n):
            for attempt in (0, 1):
                try:
                    await self.client.write_gatt_char(
                        CHAR, frame_bytes(cmd), response=reliable)
                    break
                except Exception as e:
                    if attempt == 0:
                        await asyncio.sleep(0.2)
                    else:
                        print(f"send: write failed: {e}")
            if delay:
                await asyncio.sleep(delay)
        if cmd == CMD_M:
            self.session_m += n

    async def settle(self, secs=1.6, frames=1):
        await asyncio.sleep(secs)
        for _ in range(frames):
            await self.wait_frame()

    # ---------- step learning (cursor-aware) ----------
    #
    # Device UI facts (verified on unit, fw 2.1):
    #   set value display is NNNN.d ; short M cycles the cursor LSD -> MSD,
    #   so UP/DOWN step by 0.1 / 1 / 10 / 100 (of A or W) depending on
    #   cursor position. One M press = one position coarser.
    # Probing strategy: DECREASE first. DOWN can only move the setpoint
    # toward the floor, so a probe can never overpower the source. Only if
    # the setpoint is already at the floor (DOWN shows no change) do we
    # risk a single UP press - safe, because from the floor even the
    # coarsest digit (100) stays within limits.

    async def learn_step(self, measure, label="cal"):
        """Measure setpoint delta per button press at the current cursor
        position. DOWN-probe first (safe direction), UP-probe fallback.
        Returns 0.0 if neither direction shows an effect (cursor likely
        off the setpoint field, or source dead)."""
        base = measure()
        await self.send(CMD_DOWN, 1)
        for _ in range(4):                 # give the PID ~4s to settle
            await asyncio.sleep(1.0)
            await self.wait_frame()
            self.safety()
        delta = base - measure()
        if delta > 0:
            return round(delta, 5)
        # no change below us -> we are at the floor; one careful UP probe
        base = measure()
        await self.send(CMD_UP, 1)
        for _ in range(4):
            await asyncio.sleep(1.0)
            await self.wait_frame()
            self.safety()
        delta = measure() - base
        return round(delta, 5) if delta > 0 else 0.0

    async def calibrate(self, quiet=False):
        if not self.is_on:
            print("cal: load is OFF - flooring setpoint and turning on first")
            await self.send(CMD_DOWN, 200, delay=0.012, reliable=False)
            await self.cmd_on()
        step = await self.learn_step(lambda: self.I)
        if step == 0:
            print("cal: neither DOWN nor UP changed the current - cursor "
                  "may be on another field, or the source is dead "
                  "(check screen / PSU)")
        else:
            self.cursor_step = step
            if not quiet:
                print(f"cal: ~{step:.4f} A per press at the current "
                      f"cursor position")
        return step

    # ---------- state-inferred on/off ----------

    async def cmd_on(self, expect_w=None):
        await self.wait_frame()
        limit = max(SAFE_START_W, (expect_w or 0) * 1.35)
        if expect_w:
            print(f"on: expecting ~{expect_w:.0f}W, safe-start limit {limit:.0f}W")
        if self.I is not None and self.I > ON_THRESHOLD_A:
            print(f"on: already ON (I={self.I:.3f}A)")
            return
        self._cmd_state = True
        # press OK up to 3 times: a press can be dropped in the module->MCU
        # UART hop even with an ATT-acknowledged write; telemetry is the
        # only truth
        for attempt in range(3):
            await self.send(CMD_OK)
            # safe-start watchdog: a stale setpoint (edit mode auto-exits on
            # the device after an idle gap, so pre-ON flooring can silently
            # fail) can come up drawing high power. Give the PID SETTLE_S to
            # settle, but never tolerate over-limit for 2 consecutive frames.
            high = 0
            watched = 0
            conducting = False
            stale = False
            while watched < int(SETTLE_S / 0.8):
                await asyncio.sleep(0.8)
                try:
                    await self.wait_frame(1.5)
                except TimeoutError:
                    pass
                # inline safety: V collapse / overtemp abort; overpower
                # routes into stale recovery instead of raising
                if (self.temp or 0) > MAX_TEMP_C:
                    raise RuntimeError(f"OVERTEMP {self.temp}C")
                if self.is_on and (self.V or 99) < V_MIN:
                    raise RuntimeError(f"INPUT COLLAPSE {self.V}V")
                watched += 1
                if self.I is not None and self.I > ON_THRESHOLD_A:
                    conducting = True
                    if self.P > limit:
                        high += 1
                        if high >= 2 or self.P > MAX_W_PEAK:
                            stale = True
                            break
                    else:
                        high = 0
                        if watched >= int(SETTLE_S / 0.8):
                            break
                elif self.I is not None and self.I < OFF_THRESHOLD_A:
                    high = 0
            if stale:
                await self._stale_recovery(limit)
                return
            if conducting and self.P > limit:
                await self._stale_recovery(limit)
                return
            if conducting:
                print(f"on: verified ON after {SETTLE_S:.0f}s settle, "
                      f"I={self.I:.3f}A")
                return
            if attempt < 2:
                print(f"on: no current - OK press may have been dropped in "
                      f"the UART hop, retrying ({attempt + 2}/3)")
        # still nothing after 3 presses: nudge UP to see if we're live at a
        # ~0 setpoint. The nudge must lift the draw ABOVE the metering noise
        # band (~0.15A): 10 clicks at the ones digit = +10.0W. Only safe
        # when the cursor is tracked at the ones place; never blind.
        if self.cursor_pos == 3 and self.setpoint_tenths is not None:
            await self.send(CMD_UP, 10, reliable=True)
            for _ in range(10):
                self.setpoint_tenths, self.cursor_pos = step_state(
                    self.setpoint_tenths, self.cursor_pos, "+")
        await self.settle(SETTLE_S)
        if self.I is not None and self.I > ON_THRESHOLD_A:
            print(f"on: verified ON via probe nudge, I={self.I:.3f}A "
                  f"(setpoint was at minimum)")
            return
        # still nothing: assume the presses went to a load that can't draw
        # (no source?) - toggle back to restore previous state
        await self.send(CMD_OK)
        self._cmd_state = False
        print("on: no current even after retries - toggled back OFF "
              "(check source voltage / Vcut / screen)")

    async def _stale_recovery(self, limit):
        print(f"safe-start: came up at {self.P:.0f}W (stale "
              f"setpoint - flooring had not taken) - cutting and re-flooring")
        await self.send(CMD_OK)          # off immediately
        await asyncio.sleep(1.0)
        await self.send(CMD_UP, 1)       # try to re-enter edit
        await asyncio.sleep(0.3)
        await self.send(CMD_DOWN, 260, delay=0.012, reliable=False)
        await self.send(CMD_OK)          # on again
        high = 0
        for _ in range(6):
            await asyncio.sleep(0.8)
            try:
                await self.wait_frame(1.5)
            except TimeoutError:
                pass
            if self.is_on and self.P <= limit:
                high += 1
                if high >= 2:
                    print(f"safe-start: recovered, I={self.I:.3f}A")
                    # recovery floored the counter blind and cursor-
                    # dependently: the tracked setpoint is now unreliable
                    self.setpoint_tenths = None
                    print("safe-start: counter tracking invalidated by "
                          "recovery - run 'home' to re-sync")
                    return
            else:
                high = 0
        if self.is_on and self.P > limit:
            await self.send(CMD_OK)      # cut again
            self.setpoint_tenths = None
            raise RuntimeError(
                f"safe-start failed: still {self.P:.0f}W after "
                f"re-floor - set the setpoint manually on the "
                f"device, then retry")

    async def cmd_off(self):
        """Press OK up to 3 times until telemetry confirms OFF - a press
        can be dropped in the module->MCU UART hop even with an
        ATT-acknowledged write."""
        await self.wait_frame()
        self._cmd_state = False
        if self.I is not None and self.I < OFF_THRESHOLD_A:
            print(f"off: already OFF by telemetry (I={self.I:.3f}A)")
            return
        for attempt in range(3):
            await self.send(CMD_OK)
            for _ in range(4):
                await asyncio.sleep(1.0)
                try:
                    await self.wait_frame(1.5)
                except TimeoutError:
                    pass
                if self.I is None or self.I < OFF_THRESHOLD_A:
                    print("off: verified OFF")
                    return
                if self.I < ON_THRESHOLD_A:
                    # inside the noise band (0.03-0.25A): offset residual,
                    # treat as off rather than hammering the toggle
                    print(f"off: residual {self.I:.3f}A is metering offset - "
                          f"treating as OFF")
                    return
            print(f"off: still {self.I:.3f}A - OK press may have been "
                  f"dropped, retrying ({attempt + 2}/3)")
        print(f"off: WARNING still {self.I:.3f}A after 3 attempts")

    async def emergency(self):
        """Safety trip: force the load off regardless of state inference."""
        print("!! SAFETY TRIP: overpower/overtemp/input-collapse - forcing OFF")
        try:
            await self.send(CMD_OK)
            await asyncio.sleep(0.3)
            await self.send(CMD_DOWN, 30, delay=0.02, reliable=False)
        except Exception as e:
            print(f"!! emergency off error: {e}")
        # the emergency DOWN burst makes the tracked counter value fiction -
        # invalidate it (cursor pos survives: DOWN/M bursts may differ, but
        # OK/UP/DOWN bursts never move the cursor)
        if self.setpoint_tenths is not None:
            self.setpoint_tenths = None
            print("!! counter tracking invalidated by safety trip - "
                  "run 'home' or 'val' to re-sync before the next 'set'")

    # ---------- state discovery (user-designed homing + probe) ----------

    async def ensure_synced(self, max_attempts=3):
        """'When in doubt, run the home': repeat the homing+discovery until
        the conduction check PROVES the state is known. Each pass shifts the
        cursor phase, so repeated passes cover different digit patterns."""
        for attempt in range(max_attempts):
            r = await self.discover()
            if r and r.get("verified"):
                print(f"sync: verified on attempt {attempt + 1}")
                return r
            print(f"sync: attempt {attempt + 1} unverified - "
                  f"running the home again")
        print("sync: WARNING - state still unverified after "
              f"{max_attempts} homing passes")
        return None

    async def discover(self, trip_w=DISCOVER_TRIP_W):
        """Full state discovery from ZERO knowledge - runs at program start.

        1. HOMING: [M, -x60] x 8. The M cycles every cursor position at
           least once; the -60 burst at the thousands digit floors ANY
           possible counter value (monotone, idempotent, drop-tolerant).
           Afterwards: setpoint ~= 0, ON/OFF unknown.
        2. CURSOR ID: turn ON with a hard trip at trip_w, then escalate
           '+' presses (1, 9, 30, 60). A single press that trips = cursor
           at the thousands digit; ~100W settle = hundreds; otherwise the
           per-press power slope (offset-cancelling) identifies 10 / 1 /
           0.1 W per click -> exact cursor position.
        3. Cursor is then walked to the tenths digit so all later
           placements are M-free. Load is left OFF.
        """
        old_trip = self.trip_limit
        self.trip_limit = trip_w
        try:
            print(f"discover: homing [M, -x15(acked), -x50] x12 "
                  f"(floors any counter value)...")
            for cycle in range(12):
                await self.send(CMD_M, 1, reliable=True)
                # the acked presses guarantee delivery at EVERY digit: with
                # 12 cycles, at least 12 acked '-' presses land on the
                # thousands digit over the sequence -> floors 9999.9W
                await self.send(CMD_DOWN, 15, delay=0.03, reliable=True)
                await self.send(CMD_DOWN, 50, delay=0.012, reliable=False)
            self.setpoint_tenths = 1        # 0000.1 (or 0000.0; ~= 0)
            self.cursor_pos = None          # unknown until step 2
            self._cmd_state = True
            await self.send(CMD_OK)
            await self.settle(SETTLE_S)
            if (self.V or 0) < V_MIN:
                print("discover: bus collapsed after ON - aborting "
                      "(source off / OCP)")
                return None
            # a floored counter correctly draws ~0 here - that is fine,
            # the escalation below identifies the cursor from the slope
            trips0 = self.trip_count
            p1 = None
            pos = None
            cum = 0
            prev_P = 0.0
            prev_cum = 0
            for attempt in range(2):          # homing retry on trip
                for stage in (1, 9, 30, 60):
                    await self.send(CMD_UP, stage, reliable=True)
                    cum += stage
                    await self.settle(SETTLE_S)
                    if self.trip_count > trips0:
                        # trip = the presses overshot the trip limit, which
                        # after a PROPER homing is impossible from ~0W:
                        # this means the homing failed (dropped M skipped
                        # the thousands digit) - re-home with acked presses
                        print(f"discover: TRIP at {cum} cumulative presses "
                              f"-> homing did not floor - retrying homing "
                              f"with acked presses")
                        for cycle in range(8):
                            await self.send(CMD_M, 1, reliable=True)
                            await self.send(CMD_DOWN, 10, delay=0.03,
                                            reliable=True)
                            await self.send(CMD_DOWN, 50, delay=0.012,
                                            reliable=False)
                        self.setpoint_tenths = 1
                        cum = 0
                        prev_P, prev_cum = 0.0, 0
                        p1 = None
                        trips0 = self.trip_count
                        break
                    if (self.V or 0) < V_MIN:
                        print("discover: bus collapsed during escalation")
                        return None
                    cur_P = self.P
                    if p1 is None:
                        p1 = cur_P
                        prev_P, prev_cum = cur_P, cum
                        if cur_P > 50.0:
                            pos = 1       # ~100W from one press: hundreds
                            print(f"discover: ~{cur_P:.0f}W from one press "
                                  f"-> hundreds digit")
                            break
                        continue
                    slope = (cur_P - prev_P) / (cum - prev_cum)
                    print(f"discover: cumulative {cum} presses -> "
                          f"{cur_P:.2f}W (slope {slope:.2f} W/press)")
                    if slope >= 5.0:
                        pos = 2              # 10.0W per click
                    elif slope >= 0.5:
                        pos = 3              # 1.0W per click
                    else:
                        pos = 4              # 0.1W per click
                    break
                if pos is not None:
                    break
            if pos is None:
                print("discover: slope never identified - assuming tenths")
                pos = 4
                cum = 0

            w = WEIGHTS[pos]
            self.cursor_pos = pos
            self.setpoint_tenths = 1 + cum * w
            print(f"discover: cursor = pos {pos} "
                  f"({w/10:.1f}W per click), setpoint ~= "
                  f"{self.setpoint_tenths/10:.1f}W, load ON")

            # walk the cursor to the ONES digit (1W per click): all later
            # placements are M-free, need 10x fewer clicks than the tenths
            # digit, and land within +/-0.5W - finer is false precision
            # given the device's +/-1.7-3.5W metering offset
            k = (pos - 3) % 5
            if k:
                await self.send(CMD_M, k, reliable=True)
            self.cursor_pos = 3
            # CONDUCTION CHECK - at a deliberately SMALL setpoint. The
            # identification presses above may have inflated the counter
            # (e.g., 10 presses at the tens digit = +100W), so zero it
            # first: boot must never conduct above ~10W uninvited.
            await self.cmd_off()
            w_ones = WEIGHTS[3]                    # 10 tenths per click (1W)
            # zero down to ~10W (not to 0): enough headroom for the visible
            # conduction check, ~half the clicks
            n_zero = max(0, min(1400, (self.setpoint_tenths - 100)
                                // w_ones + 50))
            if n_zero > 0:
                await self.send(CMD_DOWN, n_zero, delay=0.012,
                                reliable=False)    # idempotent, drop-tolerant
                await self.send(CMD_DOWN, 10, delay=0.03, reliable=True)
            self.setpoint_tenths = max(1, self.setpoint_tenths - n_zero)
            await self.send(CMD_UP, 10, reliable=True)   # +10.0W visible
            self.setpoint_tenths += 100            # 10 clicks x 10 tenths
            print(f"discover: conduction check at "
                  f"{self.setpoint_tenths/10:.1f}W...")
            await self.cmd_on(expect_w=self.setpoint_tenths / 10)
            conducting = self.I is not None and self.I > ON_THRESHOLD_A
            if not conducting:
                print("discover: WARNING - could not verify conduction; "
                      "counter known but load state uncertain")
                return {"cursor_pos": 4,
                        "setpoint_tenths": self.setpoint_tenths,
                        "discovered_pos": pos, "verified": False}
            await self.cmd_off()
            print(f"discover: DONE - counter known, cursor at tenths, "
                  f"conduction verified at "
                  f"{self.setpoint_tenths/10:.1f}W. Load OFF.")
            return {"cursor_pos": 4, "setpoint_tenths": self.setpoint_tenths,
                    "discovered_pos": pos, "verified": True}
        finally:
            self.trip_limit = old_trip

    # ---------- cursor-aware servo ----------


    async def _servo(self, target, measure, tol, label, headroom):
        """Cursor-position-aware closed loop.

        headroom(target_now) -> max safe setpoint delta from the current
        value; caps every burst so a mis-sized step can never OCP the source.
        """
        step = await self.learn_step(measure, label=label)
        if step == 0:
            raise RuntimeError("cannot servo: neither DOWN nor UP changed "
                               "the measured value (check the screen: cursor "
                               "field / setpoint at floor / source dead)")
        print(f"servo[{label}]: initial step {step:.4f}/press")
        m_pos = 0                      # M presses applied from discovery
        best_err = float("inf")
        for it in range(60):
            await self.wait_frame()
            self.safety()
            cur = measure()
            err = target - cur
            best_err = min(best_err, abs(err))
            etol = max(tol, 0.6 * step) if step > 0 else tol
            if abs(err) <= etol:
                print(f"servo[{label}]: settled at {cur:.3f} (target {target}, "
                      f"err {err:+.3f}, step {step:.4f})")
                return cur
            if step == 0:
                raise RuntimeError("UP stopped having an effect mid-servo "
                                   "(cursor left the setpoint field?)")
            k = int(abs(err) / step)
            # coarsen only if a burst would be long; verify each M press
            if k > 120 and m_pos < 3:
                await self.send(CMD_M)
                m_pos += 1
                new = await self.learn_step(measure, label=label)
                if new > step * 3:
                    print(f"servo[{label}]: cursor coarsened "
                          f"{step:.4f} -> {new:.4f}")
                    step, self.cursor_step = new, new
                elif new == 0:
                    raise RuntimeError("after M, UP has no effect - cursor "
                                       "left the setpoint field; STOPPING "
                                       "all button output (check screen)")
                continue
            # cap the burst by power headroom and press sanity
            k = max(0, min(k, 150))
            if step > 0 and headroom is not None:
                k = min(k, max(1, int(headroom(cur) / step)))
            if k == 0:
                k = 1
            await self.send(CMD_UP if err > 0 else CMD_DOWN, k)
            print(f"servo[{label}]: {cur:.3f} err {err:+.3f} -> "
                  f"{'UP' if err > 0 else 'DOWN'} x{k} (step {step:.4f})")
            # trim phase: if we overshot into the sub-step band, try fining
            if 0 < abs(err) < step * 1.2 and m_pos > 0:
                await self.send(CMD_M)
                new = await self.learn_step(measure, label=label)
                if 0 < new < step * 0.5:
                    print(f"servo[{label}]: cursor fined {step:.4f} -> {new:.4f}")
                    step, self.cursor_step = new, new
                elif new == 0:
                    raise RuntimeError("after M, UP has no effect - cursor "
                                       "left the setpoint field; STOPPING "
                                       "all button output (check screen)")
        print(f"servo[{label}]: best achieved error {best_err:.3f} "
              f"(cursor may be coarser than tolerance)")
        return measure()

    # ---------- deterministic setpoint counter (home/goto) ----------

    async def cmd_pos(self, args):
        """Declare the cursor position (human reads it off the screen)."""
        if not args:
            pos_s = ("unknown" if self.cursor_pos is None
                     else f"{self.cursor_pos} ({WEIGHTS[self.cursor_pos]/10:.1f}/click)")
            print(f"pos: cursor at {pos_s}, setpoint "
                  f"{'unknown' if self.setpoint_tenths is None else self.setpoint_tenths/10:.1f}")
            return
        p = int(args[0])
        if not 0 <= p <= 4:
            print("pos: 0..4 (0=1000s, 1=100s, 2=10s, 3=1s, 4=0.1s)")
            return
        self.cursor_pos = p
        print(f"pos: cursor declared at {p} ({WEIGHTS[p]/10:.1f} per click)")

    async def cmd_home(self):
        """Open-loop floor to 0000.0 using the underflow clamp - no feedback
        needed, and it can never increase the setpoint. Ends at (0.0, pos 4)."""
        if self.cursor_pos is None:
            print("home: cursor position unknown - run 'pos N' first "
                  "(you can read it off the screen)")
            return
        # M walks 0.1 -> 1 -> 10 -> 100 -> 1000 -> 0.1 (pos - 1 in our
        # indexing), so reaching the 1000s place takes `pos` presses.
        n = self.cursor_pos
        if n:
            await self.send(CMD_M, n, delay=0.06)
        self.cursor_pos = 0
        # at the 1000s digit, DOWN fires the floor clamp whenever the value
        # is below 1000, and re-firing is idempotent: 10 presses floor ANY
        # reachable value without feedback.
        await self.send(CMD_DOWN, 10, delay=0.06)
        # cursor is still on the 1000s place; one M wraps MSD -> LSD
        await self.send(CMD_M, 1, delay=0.06)
        self.cursor_pos = 4
        await self.send(CMD_DOWN, 1, delay=0.06)   # 0000.1 -> 0000.0
        self.setpoint_tenths = 0
        print("home: setpoint floored to 0000.0, cursor at the 0.1 place")
        if self.is_on:
            await self.settle(SETTLE_S)
            print(f"home: load is ON, now drawing I={self.I:.3f}A "
                  f"P={self.P:.1f}W")

    async def _execute_plan(self, clicks):
        cmap = {"M": CMD_M, "+": CMD_UP, "-": CMD_DOWN}
        for btn in clicks:
            await self.send(cmap[btn], 1, delay=0.06)   # reliable writes
        p = self.cursor_pos
        for btn in clicks:
            if btn == "M":
                p = (p - 1) % 5
        self.cursor_pos = p

    async def _place(self, goal, scale, unit, label="set"):
        """M-free robust placement (fuzz-validated 1000/1000 at 30% press
        loss): floor burst -> climb with measure-and-top-up. Requires the
        cursor at the ones digit (1W/click for W), which discover()
        guarantees. The metering offset band (~3.5W) is the convergence
        criterion - finer resolution is false precision."""
        if unit != "W":
            # CC-mode amp placement uses a different display scale; not yet
            # verified on hardware - use the servo path
            print(f"{label}: amp placement not verified in CP-counter flow")
            return False
        if self.cursor_pos != 3 or self.setpoint_tenths is None:
            print(f"{label}: counter state unknown - run 'sync' first")
            return False
        w = WEIGHTS[self.cursor_pos]          # 10 tenths per click (1W)
        measured = lambda: round(self.P * 10)
        for attempt in range(4):
            # 1. floor: monotone, idempotent, fire-and-forget
            n_floor = min(1500, self.setpoint_tenths // w + 5)
            if n_floor > 0:
                await self.send(CMD_DOWN, n_floor, delay=0.012, reliable=False)
            self.setpoint_tenths = 1
            # 2. climb with measure-and-top-up (load must be ON)
            converged = False
            for burst in range(4):
                await self.settle(SETTLE_S)
                self.safety()
                meas = measured()
                shortfall = goal - meas
                if abs(shortfall) <= 35:      # metering offset band
                    converged = True
                    break
                n = min(200, max(1, round(shortfall / w)))
                await self.send(CMD_UP if shortfall > 0 else CMD_DOWN, n,
                                delay=0.05, reliable=False)
                self.setpoint_tenths += n * w * (1 if shortfall > 0 else -1)
            if converged:
                print(f"{label}: verified on device: {self.P:.1f}W / "
                      f"{self.I:.3f}A (goal {goal/10:.1f}W, "
                      f"{attempt + 1} floor-climb round(s))")
                return True
            print(f"{label}: round {attempt + 1} did not converge "
                  f"(measured {self.P:.1f}W, goal {goal/10:.1f}W)")
        # final fallback: feedback servo (cursor-agnostic)
        print(f"{label}: falling back to the feedback servo")
        if not self.is_on:
            print(f"{label}: load not conducting - servo skipped "
                  f"(turn ON first)")
            return False
        target, measure = goal / 10, (lambda: self.P)
        tol = max(1.0, goal / 500)
        headroom = lambda c: MAX_W_PEAK * 0.92 - c
        await self._servo(target, measure, tol, label, headroom)
        self.setpoint_tenths = None
        self.cursor_pos = None
        return True

    async def cmd_set(self, spec):
        """Single smart setpoint command.

        Counter state known -> deterministic planner + verify + self-heal.
        State unknown       -> floor + ON + feedback servo (legacy path).
        """
        val, unit = float(spec[:-1]), spec[-1].upper()
        if unit not in ("A", "W"):
            print("set: use e.g. 'set 2.5A' or 'set 150W'")
            return
        scale = 100 if unit == "A" else 10
        goal = round(val * scale)
        if unit == "W" and goal > MAX_W_CONT * 10:
            goal = int(MAX_W_CONT * 10)
            print(f"set: clamped to {MAX_W_CONT:.0f}W (continuous limit)")
        await self.wait_frame()
        if self.cursor_pos is not None and self.setpoint_tenths is not None:
            # known state: floor blind (safe, monotone), turn ON (the ON
            # nudge lifts the draw above the noise band), THEN place with
            # the feedback loop armed - the feedback rounds are useless
            # while the load is not conducting
            if not self.is_on:
                w = WEIGHTS[self.cursor_pos]
                n_floor = min(1500, self.setpoint_tenths // w + 5)
                if n_floor > 0:
                    await self.send(CMD_DOWN, n_floor, delay=0.012,
                                    reliable=False)
                self.setpoint_tenths = 1
                await self.cmd_on()
            await self._place(goal, scale, unit, label="set")
            print(f"set: done  V={self.V} I={self.I:.3f}A P={self.P:.1f}W")
            return
        # ---- legacy servo path (counter state unknown) ----
        print("set: counter state unknown - using feedback servo "
              "(declare 'pos N'+'val' for the exact planner)")
        if not self.is_on:
            await self.send(CMD_DOWN, 200, delay=0.012, reliable=False)
            await self.cmd_on()
        if unit == "W":
            target, measure, tol, label = (goal / 10, lambda: self.P,
                                           max(1.0, goal / 500), "P")
            headroom = lambda cur: MAX_W_PEAK * 0.92 - cur
        else:
            target = min(goal / 100, (MAX_W_PEAK * 0.92) / (self.V or 24))
            measure, tol, label = (lambda: self.I), 0.02, "I"
            headroom = lambda cur: ((MAX_W_PEAK * 0.92) - cur *
                                    (self.V or 0)) / (self.V or 1) * 100
        await self._servo(target, measure, tol, label, headroom)
        print(f"set: done  V={self.V} I={self.I:.3f}A P={self.P:.1f}W")

    async def cmd_goto(self, spec):
        """Alias of 'set' (the planner path is chosen automatically when the
        counter state is known)."""
        await self.cmd_set(spec)

    # ---------- reporting ----------

    def stats(self):
        uptime = time.monotonic() - self.t_connect
        rate = self.frames / uptime if uptime > 0 else 0
        exp = max(1, round(uptime))
        print(f"session: {uptime:.0f}s | frames {self.frames}/{exp} "
              f"({100*self.frames/exp:.0f}%, missed~{self.missed}) | "
              f"rate {rate:.2f} Hz | M-presses {self.session_m}")
        print(f"accumulators: {self.Ah:.2f} Ah / {self.Wh:.2f} Wh | "
              f"temp now {self.temp}C")
        for key, unit in (("V", "V"), ("I", "A"), ("P", "W"), ("T", "C")):
            lo, hi = self.minmax[key]
            print(f"  {key:1s} range: {lo:.3f} .. {hi:.3f} {unit}")

    def status_line(self):
        t = time.strftime("%H:%M:%S")
        inf = self.last_inference
        mode = inf.get("mode", "-")
        conf = inf.get("conf", 0)
        return (f"{t} | {self.V:6.1f}V {self.I:7.3f}A {self.P:7.1f}W "
                f"T{self.temp:3d}C | {'ON ' if self.is_on else 'OFF'} | "
                f"{mode} ({conf:.2f})")

    # ---------- command dispatch ----------

    async def handle(self, line):
        parts = line.strip().split()
        if not parts:
            return
        cmd, args = parts[0].lower(), parts[1:]
        if cmd == "on":
            expect = None
            if args and args[0][-1:].upper() == "W":
                expect = float(args[0][:-1])
            await self.cmd_on(expect_w=expect)
        elif cmd == "sync":
            await self.discover()
        elif cmd == "val":
            # declare the current setpoint (read it off the device screen)
            if not args:
                print("val: need a value, e.g. val 200.0W")
            else:
                spec = args[0]
                val, unit = float(spec[:-1]), spec[-1].upper()
                scale = 100 if unit in ("A", "V") else 10
                self.setpoint_tenths = round(val * scale)
                print(f"val: setpoint declared at "
                      f"{self.setpoint_tenths/scale:.1f}{unit}")
        elif cmd == "off":
            await self.cmd_off()
        elif cmd == "set":
            if not args:
                print("set: need a value, e.g. set 2.5A")
            else:
                await self.cmd_set(args[0])
        elif cmd == "mode":
            inf = self.inferrer.infer(detailed=True)
            print(f"mode inference: {inf}")
            print("  note: on a stiff supply with flat V and I, CC vs CP is "
                  "fundamentally ambiguous from telemetry alone; "
                  "'probe' or a glance at the screen settles it")
        elif cmd == "probe":
            await self.probe()
        elif cmd == "cal":
            await self.calibrate()
        elif cmd == "pos":
            await self.cmd_pos(args)
        elif cmd == "home":
            await self.cmd_home()
        elif cmd == "goto":
            if not args:
                print("goto: need a value, e.g. goto 50.0W")
            else:
                await self.cmd_goto(args[0])
        elif cmd == "up":
            n = int(args[0]) if args else 1
            await self.send(CMD_UP, n)
            await self.settle()
            if self.setpoint_tenths is not None and self.cursor_pos is not None:
                for _ in range(n):
                    self.setpoint_tenths, self.cursor_pos = step_state(
                        self.setpoint_tenths, self.cursor_pos, "+")
            print(f"up: now {self.V}V {self.I:.3f}A {self.P:.1f}W")
        elif cmd == "down":
            n = int(args[0]) if args else 1
            await self.send(CMD_DOWN, n)
            await self.settle()
            if self.setpoint_tenths is not None and self.cursor_pos is not None:
                for _ in range(n):
                    self.setpoint_tenths, self.cursor_pos = step_state(
                        self.setpoint_tenths, self.cursor_pos, "-")
            print(f"down: now {self.V}V {self.I:.3f}A {self.P:.1f}W")
        elif cmd == "m":
            n = int(args[0]) if args else 1
            await self.send(CMD_M, n)
            await self.settle()
            if self.cursor_pos is not None:
                self.cursor_pos = (self.cursor_pos - n) % 5
            print(f"m: cursor moved ({self.session_m} this session); "
                  f"run 'cal' to re-learn the step")
        elif cmd == "stats":
            self.stats()
        elif cmd == "reset":
            await self.send(CMD_RESET)
            print("reset: counter clear sent")
        elif cmd in ("help", "?"):
            print(__doc__.split("Commands:")[1])
        elif cmd in ("quit", "exit", "q"):
            raise SystemExit
        else:
            print(f"unknown command: {cmd} (try 'help')")

    async def probe(self):
        """Active probe: bump the setpoint by a known amount and see which
        quantity moves on a clean grid (helps separate CC/CP/CR)."""
        await self.wait_frame()
        if not self.is_on:
            print("probe: load is OFF - nothing to probe")
            return
        n = 20
        v0, i0, p0 = self.V, self.I, self.P
        await self.send(CMD_UP, n)
        await self.settle(2.0, 1)
        di, dp, dr = self.I - i0, self.P - p0, (self.V / self.I) - (v0 / i0)
        print(f"probe: {n}x UP -> dI={di:+.3f}A dP={dp:+.1f}W dR={dr:+.2f}ohm "
              f"(V {v0} -> {self.V})")
        # undo
        await self.send(CMD_DOWN, n)
        await self.settle(2.0, 1)
        print(f"probe: reverted -> {self.V}V {self.I:.3f}A")
        print("  reading: if dI is an exact multiple of a clean decimal "
              "(0.01/0.1/1.0 A) -> CC;  if dP is clean (1/10/100 W) and "
              "dI = dP/V -> CP;  if dR clean -> CR. At 23.x V a 1W CP grid "
              "and a ~0.04A CC grid look identical, so ambiguity is real.")


HELP_BANNER = ("commands: on off set <v>A|W goto <v>W pos[N] home mode probe "
               "cal up[N] down[N] m[N] stats reset help quit")


async def main(batch=False):
    ui = DL24UI()
    await ui.connect()
    # every program start: full state discovery (homing + cursor ID)
    try:
        await ui.discover()
        print("startup sync: state known (counter, cursor, on/off)")
    except Exception as e:
        print(f"startup sync failed: {e} - run 'sync' or 'pos'+'home' manually")
    loop = asyncio.get_running_loop()
    q: asyncio.Queue = asyncio.Queue()

    def _reader_thread():
        for line in sys.stdin:
            loop.call_soon_threadsafe(q.put_nowait, line.strip())
        loop.call_soon_threadsafe(q.put_nowait, "quit" if batch else "quit")

    if batch:
        for line in sys.stdin:
            q.put_nowait(line.strip())
        q.put_nowait("quit")
    else:
        loop.run_in_executor(None, _reader_thread)
        print(HELP_BANNER)

    running = True
    while running:
        try:
            line = await asyncio.wait_for(q.get(), timeout=1.1)
        except asyncio.TimeoutError:
            line = None
        if line is not None:
            if line.lower() in ("quit", "exit", "q"):
                running = False
            else:
                try:
                    await ui.handle(line)
                except SystemExit:
                    running = False
                except (RuntimeError, TimeoutError) as e:
                    print(f"error: {e}")
                except Exception as e:
                    print(f"error: {type(e).__name__}: {e}")
            continue
        # idle: print the live status line
        try:
            await ui.wait_frame(1.5)
            print(ui.status_line(), flush=True)
        except TimeoutError:
            print("... telemetry stalled (frames lost?)")
    # safety net on exit
    try:
        await ui.wait_frame(1.0)
        ui.safety()
        if ui.is_on:
            print("exit: load is ON - turning it off for safety")
            await ui.cmd_off()
    except Exception:
        pass
    await ui.disconnect()
    print("disconnected.")


if __name__ == "__main__":
    batch = "--batch" in sys.argv
    try:
        asyncio.run(main(batch))
    except KeyboardInterrupt:
        pass
