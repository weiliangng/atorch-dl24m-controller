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

ON_THRESHOLD_A = 0.005
MAX_W_CONT = 300.0
MAX_W_PEAK = 400.0
MAX_TEMP_C = 65.0
V_MIN = 8.0
SAFE_START_W = 120.0     # max power tolerated right after turning ON
SETTLE_S = 4.0           # PID/load settling allowance before judging state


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
                self.P > MAX_W_PEAK or (self.V or 99) < V_MIN
                or (self.temp or 0) > MAX_TEMP_C):
            self._emergency_done = True
            asyncio.get_running_loop().create_task(self.emergency())

    @property
    def P(self):
        return (self.V or 0.0) * (self.I or 0.0)

    @property
    def is_on(self):
        return (self.I or 0.0) > ON_THRESHOLD_A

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

    async def send(self, cmd, n=1, delay=0.05):
        for _ in range(n):
            await self.client.write_gatt_char(CHAR, frame_bytes(cmd), response=False)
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
            await self.send(CMD_DOWN, 200, delay=0.012)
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
        if self.is_on:
            print(f"on: already ON (I={self.I:.3f}A)")
            return
        limit = max(SAFE_START_W, (expect_w or 0) * 1.35)
        if expect_w:
            print(f"on: expecting ~{expect_w:.0f}W, safe-start limit {limit:.0f}W")
        await self.send(CMD_OK)
        # safe-start watchdog: a stale setpoint (edit mode auto-exits on the
        # device after an idle gap, so pre-ON flooring can silently fail)
        # can come up drawing high power. Give the PID SETTLE_S to settle,
        # but never tolerate SAFE_START_W for 2 consecutive frames.
        high = 0
        watched = 0
        while watched < int(SETTLE_S / 0.8):
            await asyncio.sleep(0.8)
            try:
                await self.wait_frame(1.5)
            except TimeoutError:
                pass
            self.safety()
            watched += 1
            if self.is_on:
                if self.P > limit:
                    high += 1
                    if high >= 2:
                        break
                else:
                    high = 0
                    if watched >= int(SETTLE_S / 0.8):
                        break
        if self.is_on:
            if self.P > limit:
                print(f"safe-start: came up at {self.P:.0f}W (stale "
                      f"setpoint - flooring had not taken) - cutting and "
                      f"re-flooring")
                await self.send(CMD_OK)          # off immediately
                await asyncio.sleep(1.0)
                await self.send(CMD_UP, 1)       # try to re-enter edit
                await asyncio.sleep(0.3)
                await self.send(CMD_DOWN, 260, delay=0.012)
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
                            return
                    else:
                        high = 0
                if self.is_on and self.P > limit:
                    await self.send(CMD_OK)      # cut again
                    raise RuntimeError(
                        f"safe-start failed: still {self.P:.0f}W after "
                        f"re-floor - set the setpoint manually on the "
                        f"device, then retry")
                return
            print(f"on: verified ON after {SETTLE_S:.0f}s settle, "
                  f"I={self.I:.3f}A")
            return
        # still nothing after the full settle window: nudge UP to see if
        # we're live at a ~0 setpoint
        await self.send(CMD_UP, 3)
        await self.settle(SETTLE_S)
        if self.is_on:
            print(f"on: verified ON via probe nudge, I={self.I:.3f}A "
                  f"(setpoint was at minimum)")
            return
        # still nothing: assume the toggle went to a load that can't draw
        # (no source?) - toggle back to restore previous state
        await self.send(CMD_OK)
        print("on: no current even after nudge - toggled back OFF "
              "(check source voltage / Vcut / screen)")

    async def cmd_off(self):
        await self.wait_frame()
        if not self.is_on:
            print(f"off: already OFF by telemetry (I={self.I:.3f}A)")
            return
        await self.send(CMD_OK)
        for _ in range(8):
            await asyncio.sleep(1.2)
            await self.wait_frame()
            if not self.is_on:
                print("off: verified OFF")
                return
        print(f"off: WARNING still {self.I:.3f}A after 8s")

    async def emergency(self):
        """Safety trip: force the load off regardless of state inference."""
        print("!! SAFETY TRIP: overpower/overtemp/input-collapse - forcing OFF")
        try:
            await self.send(CMD_OK)
            await asyncio.sleep(0.3)
            await self.send(CMD_DOWN, 30, delay=0.02)
        except Exception as e:
            print(f"!! emergency off error: {e}")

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

    # ---------- cursor-aware servo ----------

    async def cmd_set(self, spec):
        val, unit = float(spec[:-1]), spec[-1].upper()
        if unit == "A":
            target, measure, tol, label = val, (lambda: self.I), 0.02, "I"
            if self.V and self.V * val > MAX_W_CONT:
                target = MAX_W_CONT / self.V
                print(f"set: clamped to {target:.3f}A for {MAX_W_CONT:.0f}W limit")
            headroom = lambda cur: MAX_W_PEAK * 0.92 - cur * (self.V or 0)
        elif unit == "W":
            target = min(val, MAX_W_CONT)
            measure, tol, label = (lambda: self.P), max(1.0, target * 0.02), "P"
            headroom = lambda cur: MAX_W_PEAK * 0.92 - cur
        else:
            print("set: use e.g. 'set 2.5A' or 'set 150W'")
            return
        await self.wait_frame()
        if not self.is_on:
            print("set: load OFF -> flooring setpoint and turning on")
            await self.send(CMD_DOWN, 200, delay=0.012)
            await self.cmd_on()
        t0 = time.monotonic()
        await self._servo(target, measure, tol, label, headroom)
        print(f"set: done in {time.monotonic()-t0:.1f}s  "
              f"V={self.V} I={self.I:.3f} P={self.P:.1f}W")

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

    async def cmd_goto(self, spec):
        """Exactly place the setpoint with the BFS minimum-click plan,
        guaranteed never to exceed the target on any intermediate press."""
        if self.cursor_pos is None or self.setpoint_tenths is None:
            print("goto: run 'pos N' + 'home' (or a previous 'goto') first "
                  "- the counter state must be known")
            return
        val, unit = float(spec[:-1]), spec[-1].upper()
        scale = 100 if unit in ("A", "V") else 10   # 00.00 vs 0000.0 display
        goal = round(val * scale)
        if goal <= 0:
            print("goto: target must be > 0")
            return
        # zero-overshoot semantics: climbing never exceeds the target,
        # descending never rises above the current value
        ceiling = max(self.setpoint_tenths, goal)
        try:
            clicks = plan_clicks(self.setpoint_tenths, self.cursor_pos,
                                 goal, ceiling_tenths=ceiling)
        except RuntimeError as e:
            print(f"goto: {e}")
            return
        if not clicks:
            print("goto: already at target")
            return
        print(f"goto: plan, {len(clicks)} clicks, zero overshoot "
              f"(ceiling {goal/scale:.1f}{unit}): {' '.join(clicks)}")
        cmap = {"M": CMD_M, "+": CMD_UP, "-": CMD_DOWN}
        for btn in clicks:
            await self.send(cmap[btn], 1, delay=0.06)
        self.setpoint_tenths = goal
        p = self.cursor_pos
        for btn in clicks:
            if btn == "M":
                p = (p - 1) % 5
        self.cursor_pos = p
        print(f"goto: setpoint now {goal/scale:.1f}{unit}, "
              f"cursor at pos {self.cursor_pos}")
        if self.is_on:
            await self.settle(SETTLE_S)
            print(f"goto: load ON - measured V={self.V} I={self.I:.3f}A "
                  f"P={self.P:.1f}W (expected ~{val if unit=='W' else val*(self.V or 0):.1f}"
                  f"{'W' if unit=='W' else 'W'})")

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
