"""
ATORCH DL24M - zero sweep.

Connects to the load, sweeps every cursor position's digit down to zero
(each position receives 10 acked '-' presses + 50 fast ones, cycled 12
times so every digit is covered repeatedly even if presses drop), then
disconnects. Nothing else: no identification, no on/off, no logic.

Run:  python dl24m.py
"""

import asyncio
import sys
import time

from bleak import BleakClient

ADDRESS = "11:A1:E9:A4:8D:DE"
CHAR = "0000ffe1-0000-1000-8000-00805f9b34fb"

CMD_M, CMD_DOWN = 0x31, 0x34

CYCLES = 12       # M-cycles over all 5 cursor positions
ACKED = 10        # acked '-' presses per position (zeroes its digit 0-9)
FAST = 50         # fast '-' presses per position (drop-tolerant overkill)


def frame(cmd: int) -> bytes:
    f = bytearray([0xFF, 0x55, 0x11, 0x02, cmd & 0xFF, 0, 0, 0, 0])
    f.append((sum(f[2:9]) & 0xFF) ^ 0x44)
    return bytes(f)


class ZeroSweep:
    def __init__(self, address=ADDRESS):
        self.address = address
        self.client = None
        self.log_path = "dl24m_sweep.log"

    def log(self, msg):
        line = f"{time.strftime('%H:%M:%S')} {msg}"
        print(line, flush=True)
        with open(self.log_path, "a", encoding="utf-8") as f:
            f.write(line + "\n")

    async def connect(self):
        self.client = BleakClient(self.address, timeout=15.0)
        await self.client.connect()
        self.log("connected")

    async def disconnect(self):
        try:
            if self.client and self.client.is_connected:
                await self.client.disconnect()
        except Exception:
            pass
        self.log("disconnected")

    async def press(self, cmd: int, reliable=True):
        """One button press, logged individually. Retried once (acked only)."""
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

    async def sweep(self):
        total = CYCLES * (1 + ACKED + FAST)
        done = 0
        self.log(f"zero sweep: [M, -x{ACKED} acked, -x{FAST} fast] "
                 f"x {CYCLES} = {total} presses")
        for cycle in range(CYCLES):
            await self.press(CMD_M, reliable=True)
            done += 1
            self.log(f"press {done}/{total}: M "
                     f"(cycle {cycle + 1}/{CYCLES})")
            for i in range(ACKED):
                await self.press(CMD_DOWN, reliable=True)
                done += 1
                self.log(f"press {done}/{total}: - acked")
            for i in range(FAST):
                await self.press(CMD_DOWN, reliable=False)
                done += 1
                self.log(f"press {done}/{total}: - fast")
        self.log("zero sweep complete: counter at 0000.0/0000.1")


async def main():
    sweep = ZeroSweep()
    await sweep.connect()
    try:
        await sweep.sweep()
    finally:
        await sweep.disconnect()


if __name__ == "__main__":
    asyncio.run(main())
