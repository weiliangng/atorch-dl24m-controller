"""
ATORCH DL24M BLE control - minimal rebuild.

Scope (deliberately small):
  1. BLE connection + the device's command set (button emulation, counter
     model, telemetry) with a flight-recorder debug log
  2. HOMING (hand-specified): [M, -x10 acked, -x50] x 12 - every cursor
     position gets a monotone floor burst, so the counter ends at ~0000.0
     regardless of start value or cursor position
  3. Digit identification (slope method): after homing, ON + escalating '+'
     bursts; the per-press power slope identifies the cursor digit, with a
     hard trip (default 200W) catching the thousands digit

Runs homing + digit-ID at every program start. After that the state
(cursor, setpoint, on/off) is fully known.

CLI:  python dl24m.py
      on | off | home | stats | up N | down N | m N | raw OK/SET | quit
"""

import asyncio
import json
import sys
import time

from bleak import BleakClient, BleakScanner

ADDRESS = "11:A1:E9:A4:8D:DE"
CHAR = "0000ffe1-0000-1000-8000-00805f9b34fb"

CMD_M, CMD_OK, CMD_UP, CMD_DOWN, CMD_RESET = 0x31, 0x32, 0x33, 0x34, 0x05

# safety
TRIP_W = 200.0            # discovery / watcher overpower trip
MAX_W_PEAK = 400.0
MAX_TEMP_C = 65.0
V_MIN = 8.0
ON_A = 0.25               # I above this = conducting
OFF_A = 0.03              # I below this = off (below: metering noise band)
SETTLE_S = 4.0

HOMING_CYCLES = 12        # each cycle: M, -x10 (acked), -x50 (fast)
HOMING_ACKED = 10
HOMING_FAST = 50


def frame(cmd: int) -> bytes:
    f = bytearray([0xFF, 0x55, 0x11, 0x02, cmd & 0xFF, 0, 0, 0, 0])
    f.append((sum(f[2:9]) & 0xFF) ^ 0x44)
    return bytes(f)


class DL24M:
    """BLE connection + command set + telemetry + safety watcher."""

    def __init__(self, address=ADDRESS):
        self.address = address
        self.client = None
        self.V = self.I = self.temp = None
        self.frames = 0
        self.trip_count = 0
        self.trip_limit = TRIP_W
        self._cmd_state = False
        self._evt = asyncio.Event()
        self.debug_path = "dl24m_debug.log"

    # ---------- flight recorder ----------

    def dlog(self, msg):
        with open(self.debug_path, "a", encoding="utf-8") as f:
            f.write(f"{time.strftime('%H:%M:%S')} {msg}  "
                    f"[V={self.V} I={self.I} P={(self.V or 0)*(self.I or 0):.1f}W]\n")

    # ---------- connection / telemetry ----------

    async def connect(self, timeout=15.0):
        self.client = BleakClient(self.address, timeout=timeout)
        await self.client.connect()
        await self.client.start_notify(CHAR, self._on_notify)
        await self.wait_frame()
        self.dlog("connected")
        print(f"connected: V={self.V} I={self.I:.3f}A T={self.temp}C")

    async def disconnect(self):
        try:
            if self.client and self.client.is_connected:
                await self.client.stop_notify(CHAR)
                await self.client.disconnect()
        except Exception:
            pass
        self.dlog("disconnected")

    async def wait_frame(self, timeout=3.0):
        self._evt.clear()
        try:
            await asyncio.wait_for(self._evt.wait(), timeout)
        except asyncio.TimeoutError:
            raise TimeoutError("no telemetry frame")

    def _on_notify(self, _h, data: bytearray):
        if data[0:3] != b"\xff\x55\x01" or len(data) < 26 or data[3] != 2:
            return
        self.V = ((data[4] << 16) | (data[5] << 8) | data[6]) / 10.0
        self.I = ((data[7] << 16) | (data[8] << 8) | data[9]) / 1000.0
        self.temp = (data[24] << 8) | data[25]
        self.frames += 1
        self._evt.set()
        # safety watcher: trips are logged with full context
        if self.is_on and (
                (self.V or 99) * (self.I or 0) > self.trip_limit
                or (self.V or 99) < V_MIN
                or (self.temp or 0) > MAX_TEMP_C):
            self.trip_count += 1
            self.dlog(f"TRIP #{self.trip_count}: P="
                      f"{(self.V or 0)*(self.I or 0):.1f}W V={self.V} "
                      f"I={self.I} T={self.temp} -> emergency OFF")
            asyncio.get_running_loop().create_task(self.emergency())

    @property
    def P(self):
        return (self.V or 0.0) * (self.I or 0.0)

    @property
    def is_on(self):
        """Three-band: >0.25A conducting, <0.03A off, between = last command."""
        if self.I is None:
            return False
        if self.I > ON_A:
            return True
        if self.I < OFF_A:
            return False
        return self._cmd_state

    # ---------- commands ----------

    async def send(self, cmd: int, n=1, delay=0.06, reliable=True):
        """reliable=True: ATT-acked write, retried once on failure.
        reliable=False: fire-and-forget, for idempotent bursts only."""
        for _ in range(n):
            for attempt in (0, 1):
                try:
                    await self.client.write_gatt_char(
                        CHAR, frame(cmd), response=reliable)
                    break
                except Exception as e:
                    if attempt == 0:
                        await asyncio.sleep(0.2)
                    else:
                        self.dlog(f"send 0x{cmd:02x} FAILED: {e}")
            if delay:
                await asyncio.sleep(delay)
        self.dlog(f"send 0x{cmd:02x} x{n} ({'acked' if reliable else 'fast'})")

    async def emergency(self):
        self.dlog("emergency: OK + DOWN x30")
        try:
            await self.send(CMD_OK, 1, delay=0.0, reliable=True)
            await asyncio.sleep(0.3)
            await self.send(CMD_DOWN, 30, delay=0.02, reliable=False)
        except Exception as e:
            self.dlog(f"emergency error: {e}")

    # ---------- on/off (verified, retry-hardened) ----------

    async def on(self):
        await self.wait_frame()
        if self.I > ON_A:
            print(f"on: already ON (I={self.I:.3f}A)")
            return
        self._cmd_state = True
        for attempt in range(3):
            await self.send(CMD_OK)
            for _ in range(5):
                await asyncio.sleep(0.8)
                try:
                    await self.wait_frame(1.5)
                except TimeoutError:
                    pass
                if self.I > ON_A:
                    self.dlog(f"ON verified, I={self.I:.3f}A "
                              f"(attempt {attempt + 1})")
                    print(f"on: verified ON (I={self.I:.3f}A)")
                    return
            self.dlog(f"on: attempt {attempt + 1} drew nothing")
            if attempt < 2:
                print(f"on: no current, retrying ({attempt + 2}/3)")
        await self.send(CMD_OK)
        self._cmd_state = False
        print("on: no current after 3 attempts - toggled back off")

    async def off(self):
        await self.wait_frame()
        self._cmd_state = False
        if self.I < OFF_A:
            print(f"off: already OFF (I={self.I:.3f}A)")
            return
        for attempt in range(3):
            await self.send(CMD_OK)
            for _ in range(4):
                await asyncio.sleep(1.0)
                try:
                    await self.wait_frame(1.5)
                except TimeoutError:
                    pass
                if self.I < OFF_A:
                    self.dlog("OFF verified")
                    print("off: verified OFF")
                    return
                if self.I < ON_A:
                    self.dlog(f"residual {self.I:.3f}A in noise band - "
                              f"treating as OFF")
                    print(f"off: residual {self.I:.3f}A is metering noise")
                    return
            self.dlog(f"off: still {self.I:.3f}A, retrying ({attempt + 2}/3)")
            print(f"off: still drawing, retrying ({attempt + 2}/3)")
        self.dlog(f"off: WARNING still {self.I:.3f}A after 3 attempts")
        print(f"off: WARNING still {self.I:.3f}A after 3 attempts")

    # ---------- HOMING (hand-specified) ----------
    #
    # [M, -x10 acked, -x50 fast] x 12 cycles.
    # Every cursor position receives >= 10 acked '-' presses, which zeroes
    # ITS digit (each digit is 0-9, so 10 presses always suffice, and a
    # dropped press is covered by the 50-press fast tail). After 12 cycles
    # every digit has been swept repeatedly: counter = 0000.0 / 0000.1
    # regardless of the start value - and NO cursor knowledge needed.

    async def home(self):
        print(f"homing: [M, -x{HOMING_ACKED} acked, -x{HOMING_FAST}] "
              f"x {HOMING_CYCLES} ...")
        self.dlog("homing start")
        for cycle in range(HOMING_CYCLES):
            await self.send(CMD_M, 1, reliable=True)
            await self.send(CMD_DOWN, HOMING_ACKED, delay=0.03, reliable=True)
            await self.send(CMD_DOWN, HOMING_FAST, delay=0.012,
                            reliable=False)
        self.dlog("homing done: counter ~0 (all digits swept)")
        print("homing: counter floored to ~0 (all digits swept)")

    # ---------- digit identification (slope method) ----------

    async def identify(self, trip_w=TRIP_W):
        """Turn ON, press '+' in escalating bursts; the per-press power
        slope identifies the cursor digit. Trip -> thousands digit +
        homing retry. Returns (weight_w_per_click, presses_done)."""
        old_trip = self.trip_limit
        self.trip_limit = trip_w
        presses = 0
        prev_P = None
        prev_n = 0
        weight = None
        try:
            await self.on()
            await self.wait_frame()
            for stage in (1, 9, 30, 60):
                await self.send(CMD_UP, stage, reliable=True)
                presses += stage
                await self.wait_frame()
                await asyncio.sleep(SETTLE_S - 1.0)
                await self.wait_frame()
                # trip during this stage: watcher already cut the load.
                # a single press tripping = thousands digit, and it also
                # means this homing pass left residue -> re-home once.
                if not self.is_on and self.I < OFF_A:
                    self.dlog(f"identify: trip at {presses} presses "
                              f"-> thousands digit -> re-homing")
                    print(f"identify: trip at {presses} presses -> "
                          f"thousands digit -> re-homing")
                    await self.home()
                    await self.on()
                    presses = 0
                    prev_P, prev_n = None, 0
                    continue
                cur = self.P
                if prev_P is None:
                    prev_P, prev_n = cur, presses
                    if cur > 50.0:
                        weight = 100.0
                        print(f"identify: {cur:.1f}W after 1 press -> "
                              f"hundreds digit (100W/click)")
                        break
                    continue
                slope = (cur - prev_P) / (presses - prev_n)
                print(f"identify: {presses} presses -> {cur:.1f}W "
                      f"(slope {slope:.2f} W/click)")
                if slope >= 5.0:
                    weight = 10.0
                elif slope >= 0.5:
                    weight = 1.0
                else:
                    weight = 0.1
                break
            if weight is None:
                weight = 0.1
                print("identify: slope never rose - assuming tenths digit")
            self.dlog(f"identified: {weight}W/click after {presses} presses")
            print(f"identify: cursor at the {weight}W digit "
                  f"({presses} presses done, setpoint ~= "
                  f"{self.P:.1f}W)")
            return weight, presses
        finally:
            self.trip_limit = old_trip

    # ---------- stats ----------

    def stats(self):
        print(f"V={self.V} I={self.I:.3f}A P={self.P:.1f}W T={self.temp}C "
              f"frames={self.frames} trips={self.trip_count} "
              f"state={'ON' if self.is_on else 'OFF'}")


# ---------------------------------------------------------------------------
# CLI
# ---------------------------------------------------------------------------

HELP = ("commands: on | off | home (homing+digit-ID) | stats | up [N] | "
        "down [N] | m [N] | reset | quit")


async def cli():
    d = DL24M()
    await d.connect()
    # every start: homing + digit identification
    try:
        await d.home()
        w, presses = await d.identify()
        print(f"startup: state known - cursor at the {w}W digit, "
              f"{presses} presses accrued (setpoint ~= {d.P:.1f}W)")
    except Exception as e:
        print(f"startup identification failed: {type(e).__name__}: {e}")

    loop = asyncio.get_running_loop()
    q: asyncio.Queue = asyncio.Queue()

    def reader():
        for line in sys.stdin:
            loop.call_soon_threadsafe(q.put_nowait, line.strip())
        loop.call_soon_threadsafe(q.put_nowait, "quit")

    loop.run_in_executor(None, reader)
    print(HELP, flush=True)

    running = True
    while running:
        try:
            line = await asyncio.wait_for(q.get(), timeout=2.0)
        except asyncio.TimeoutError:
            line = None
        try:
            if line is not None:
                cmd, *args = (line.split() + [""])[:2]
                n = int(args[0]) if args and args[0].isdigit() else 1
                if line in ("quit", "exit", "q"):
                    running = False
                elif cmd == "on":
                    await d.on()
                elif cmd == "off":
                    await d.off()
                elif cmd == "home":
                    await d.home()
                    w, presses = await d.identify()
                    print(f"state: cursor at the {w}W digit, "
                          f"{presses} presses accrued")
                elif cmd == "stats":
                    d.stats()
                elif cmd == "up":
                    await d.send(CMD_UP, n)
                    await d.wait_frame()
                    print(f"up {n}: now {d.P:.1f}W ({d.I:.3f}A)")
                elif cmd == "down":
                    await d.send(CMD_DOWN, n)
                    await d.wait_frame()
                    print(f"down {n}: now {d.P:.1f}W ({d.I:.3f}A)")
                elif cmd == "m":
                    await d.send(CMD_M, n)
                    await d.wait_frame()
                    print(f"m {n}: cursor moved (weight now unknown - "
                          f"rerun 'home' to identify)")
                elif cmd == "reset":
                    await d.send(CMD_RESET)
                    print("reset sent")
                elif cmd == "raw":
                    await d.on()
                else:
                    print(f"unknown: {line}")
            else:
                d.stats()
        except Exception as e:
            print(f"error: {type(e).__name__}: {e}")
            d.dlog(f"cli error: {type(e).__name__}: {e}")
    if d.is_on:
        print("exit: load is ON - cutting first")
        await d.off()
    await d.disconnect()


if __name__ == "__main__":
    asyncio.run(cli())
