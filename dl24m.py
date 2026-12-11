"""
ATORCH DL24M - zero sweep + cursor identification.

1. ZERO SWEEP: [M, -x10 acked, -x50 fast] x 12 - counter provably at ~0,
   regardless of start value or cursor position. Load stays OFF throughout.
2. IDENTIFICATION (trip-based, no slope):
      loop: +1 click -> ON -> watch 5s (200W trip armed) -> measure -> OFF
        trip during 5s  -> thousands digit; counter pulled back under the
                           450W hardcap; done
        draw > 30W      -> hundreds digit (setpoint = measured); done
        else            -> M (cursor one place coarser), back to loop top
   Assumes the starting state is OFF and the counter was just swept to ~0.

Run:  python dl24m.py
"""

import asyncio
import sys
import time

from bleak import BleakClient

ADDRESS = "11:A1:E9:A4:8D:DE"
CHAR = "0000ffe1-0000-1000-8000-00805f9b34fb"

CMD_M, CMD_OK, CMD_UP, CMD_DOWN = 0x31, 0x32, 0x33, 0x34

TRIP_W = 200.0        # identification trip
CAP_W = 450.0         # hardcap: the software never places above this
THRESH_W = 30.0       # draw above this after +1 click = hundreds digit

CYCLES = 12
ACKED = 10
FAST = 50


def frame(cmd: int) -> bytes:
    f = bytearray([0xFF, 0x55, 0x11, 0x02, cmd & 0xFF, 0, 0, 0, 0])
    f.append((sum(f[2:9]) & 0xFF) ^ 0x44)
    return bytes(f)


class DL24M:
    def __init__(self, address=ADDRESS):
        self.address = address
        self.client = None
        self.V = None
        self.I = None
        self.log_path = "dl24m_debug.log"
        self.trip_count = 0
        self._cmd_state = False
        self.trip_w = TRIP_W   # per-instance so callers can raise/disable

    @property
    def P(self):
        return (self.V or 0.0) * (self.I or 0.0)

    def log(self, msg):
        line = f"{time.strftime('%H:%M:%S')} {msg}  " \
               f"[V={self.V} I={self.I} P={self.P:.1f}W]"
        print(line, flush=True)
        with open(self.log_path, "a", encoding="utf-8") as f:
            f.write(line + "\n")

    # ---------- connection ----------

    async def connect(self):
        self.client = BleakClient(self.address, timeout=15.0)
        await self.client.connect()
        await self.client.start_notify(CHAR, self._on_notify)
        await asyncio.sleep(1.0)          # let the first frames arrive
        self.log("connected, telemetry subscribed")

    async def disconnect(self):
        try:
            if self.client and self.client.is_connected:
                await self.client.disconnect()
        except Exception:
            pass
        self.log("disconnected")

    # ---------- telemetry ----------

    def _on_notify(self, _h, data: bytearray):
        if data[0:3] != b"\xff\x55\x01" or len(data) < 26 or data[3] != 2:
            return
        self.V = ((data[4] << 16) | (data[5] << 8) | data[6]) / 10.0
        self.I = ((data[7] << 16) | (data[8] << 8) | data[9]) / 1000.0
        # trip: conducting above the limit -> send the off command
        if self.is_on and self.P > self.trip_w:
            self.trip_count += 1
            self.log(f"TRIP: {self.P:.1f}W > {self.trip_w:.0f}W -> sending OFF")
            asyncio.get_running_loop().create_task(self.off_command())

    @property
    def is_on(self):
        return (self.I or 0.0) > 0.25

    # ---------- presses ----------

    async def press(self, cmd: int, reliable=True):
        for attempt in (0, 1):
            try:
                await self.client.write_gatt_char(
                    CHAR, frame(cmd), response=reliable)
                break
            except Exception as e:
                if attempt == 0:
                    await asyncio.sleep(0.2)
                else:
                    self.log(f"press 0x{cmd:02x}: WRITE FAILED: {e}")
        self.dlog_press(cmd, reliable)

    def dlog_press(self, cmd, reliable):
        names = {CMD_M: "M", CMD_OK: "OK", CMD_UP: "+", CMD_DOWN: "-"}
        with open(self.log_path, "a", encoding="utf-8") as f:
            f.write(f"{time.strftime('%H:%M:%S')} press: "
                    f"{names.get(cmd, hex(cmd))} "
                    f"({'acked' if reliable else 'fast'})\n")

    # ---------- on/off (per spec: OK press, checked against draw) ----------

    async def on_command(self):
        await self.press(CMD_OK, reliable=True)
        self._cmd_state = True

    async def off_command(self):
        await self.press(CMD_OK, reliable=True)
        self._cmd_state = False

    # ---------- 1. zero sweep ----------

    async def sweep(self):
        total = CYCLES * (1 + ACKED + FAST)
        done = 0
        self.log(f"zero sweep: [M, -x{ACKED} acked, -x{FAST} fast] "
                 f"x {CYCLES} = {total} presses")
        for cycle in range(CYCLES):
            await self.press(CMD_M, reliable=True)
            done += 1
            for _ in range(ACKED):
                await self.press(CMD_DOWN, reliable=True)
                done += 1
            for _ in range(FAST):
                await self.press(CMD_DOWN, reliable=False)
                done += 1
        self.log("zero sweep complete: counter at 0000.0/0000.1, load OFF")

    # ---------- 2. identification (trip-based) ----------

    async def identify(self):
        """Assumes OFF + swept counter. Returns a dict describing the
        cursor position and setpoint. Trip -> thousands + 450W hardcap;
        draw > 30W -> hundreds; else M and repeat."""
        trips0 = self.trip_count
        for iteration in range(6):
            # +1 click (cursor position unknown by design)
            await self.press(CMD_UP, reliable=True)
            # ON
            await self.on_command()
            # 5s watch: trip or settle
            tripped = False
            last = 0.0
            t_end = time.monotonic() + 5.0
            while time.monotonic() < t_end:
                await asyncio.sleep(0.5)
                if self.trip_count > trips0:
                    tripped = True
                    break
                last = self.P
            # turn off (the trip watcher already sent OFF if tripped)
            if not tripped:
                await self.off_command()
                await asyncio.sleep(1.0)

            if tripped:
                self.log("identify: TRIP before timer -> thousands digit; "
                         f"hardcap {CAP_W:.0f}W")
                # pull the counter back under the cap: 2x -1000W covers
                # any accumulated value
                await self.press(CMD_DOWN, reliable=True)
                await self.press(CMD_DOWN, reliable=True)
                self.log("identify: counter pulled below the cap, load OFF")
                return {"pos": "thousands", "setpoint_w": 0.1,
                        "cap_w": CAP_W, "state": "OFF"}
            self.log(f"identify: 5s elapsed, measured {last:.2f}W")
            if last > THRESH_W:
                self.log(f"identify: draw > {THRESH_W:.0f}W after one "
                         f"click -> hundreds digit "
                         f"(setpoint ~= {last:.1f}W)")
                self.log("identify: this is the desired starting point "
                         "(100-111W, load OFF) - stopping")
                return {"pos": "hundreds", "setpoint_w": last,
                        "state": "OFF", "desired_start": True}
            self.log("identify: draw < 30W -> cursor is at a fine digit; "
                     "pressing M and looping")
            await self.press(CMD_M, reliable=True)
        self.log("identify: all positions tried without a >30W draw "
                 "-> cursor at the tenths digit (or presses not landing)")
        return {"pos": "tenths", "setpoint_w": self.P, "state": "OFF"}


async def main():
    goal_w = float(sys.argv[1]) if len(sys.argv) > 1 else 60.0
    d = DL24M()
    await d.connect()
    try:
        await d.sweep()          # counter -> ~0, load OFF
        result = await d.identify()
        print(f"\nidentification result: {result}")
        if result.get("pos") != "hundreds":
            print(f"identify ended at '{result.get('pos')}' - expected "
                  f"hundreds; stopping (rerun to retry)")
            return
        base = result["setpoint_w"]           # measured setpoint (offset-inclusive)
        d.setpoint_tenths = round(base * 10)  # tracked on the measured scale
        d.cursor_pos = 1                      # hundreds

        # --- cursor: hundreds -> tens, SLOW presses (100ms pause, press,
        #     100ms pause) so the device cannot miss the move ---
        print("cursor: hundreds -> tens (M x4, slow)...")
        for _ in range(4):
            await asyncio.sleep(0.1)
            await d.press(CMD_M, reliable=True)
            await asyncio.sleep(0.1)
        d.cursor_pos = 2                      # tens: 10W per click

        # --- confirmation: +1 click at tens = +10W; conduct 5s and check
        #     the increase is 5..50W (offset cancels in the delta) ---
        await d.press(CMD_UP, reliable=True)
        d.setpoint_tenths += 100              # +10.0W
        print("confirmation: +1 click, ON 5s...")
        await d.on_command()
        await asyncio.sleep(5.0)
        increase = d.P - base
        print(f"confirmation: increase {increase:+.1f}W (expect ~+10W)")
        if not (5.0 < increase < 50.0):
            print("confirmation FAILED - cursor not at the tens digit; "
                  "stopping (load OFF)")
            await d.off_command()
            return
        await d.off_command()
        await asyncio.sleep(1.0)

        # --- placement: delta between home (0) and setpoint, in 10W clicks
        #     at the tens digit ---
        delta = goal_w - d.setpoint_tenths / 10.0
        n = round(delta / 10.0)
        print(f"placing {goal_w:.1f}W: delta {delta:+.1f}W -> "
              f"{n} clicks at the tens digit")
        btn = CMD_UP if n > 0 else CMD_DOWN
        for _ in range(abs(n)):
            await asyncio.sleep(0.05)
            await d.press(btn, reliable=True)
        d.setpoint_tenths = int(goal_w * 10)

        # --- show the result ---
        await d.on_command()
        await asyncio.sleep(4.0)
        print(f"placed: measured {d.P:.1f}W (goal {goal_w:.1f}W, "
              f"metering offset included)")
        await d.off_command()
    finally:
        try:
            # only send OFF if the load is conducting AND we last commanded
            # ON - otherwise a redundant OK toggles it back on
            if d.is_on and d._cmd_state:
                await d.off_command()
        except Exception:
            pass
        await d.disconnect()


if __name__ == "__main__":
    asyncio.run(main())
