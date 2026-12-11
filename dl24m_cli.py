"""
ATORCH DL24M - persistent-connection command shell.

On startup: connects, sweeps the counter to ~0, identifies the cursor,
moves it to the tens digit (10W per click) and confirms. The connection
stays open; commands are then read from stdin:

    set 150      -> place setpoint at 150W (limited to 0-350W)
    on           -> load ON
    off          -> load OFF
    status       -> show telemetry
    quit         -> disconnect and exit

Run:  python dl24m_cli.py
"""

import asyncio
import sys

from dl24m import DL24M, CMD_M, CMD_UP, CMD_DOWN, TRIP_W

MIN_W = 0.0
MAX_W = 350.0
CLICK_W = 10.0        # tens digit: 10W per click


class DL24MShell:
    def __init__(self):
        self.d = DL24M()
        self.d.trip_w = TRIP_W   # trip stays ON for identification
        self.setpoint_w = 0.0
        self.state = False

    async def startup(self):
        d = self.d
        await d.connect()
        await d.sweep()                       # counter -> ~0, load OFF
        # identify, retrying on 'thousands': the trip did its job
        # (counter pulled back under the cap, load OFF), so press M and
        # keep going until the hundreds digit is found
        result = None
        for attempt in range(1, 7):
            result = await d.identify()
            if result.get("pos") == "hundreds":
                break
            print(f"identify attempt {attempt}: "
                  f"{result.get('pos')} - pressing M, continuing")
            await d.press(CMD_M, reliable=True)
        else:
            raise RuntimeError(
                "identify did not reach 'hundreds' after retries")
        # identification done: disable the 200W trip so normal operation
        # (up to the 350W limit) is not interrupted
        d.trip_w = 10_000.0
        d.setpoint_tenths = round(result["setpoint_w"] * 10)
        self.setpoint_w = result["setpoint_w"]

        # cursor: hundreds -> tens (M x4, slow presses)
        for _ in range(4):
            await asyncio.sleep(0.1)
            await d.press(CMD_M, reliable=True)
            await asyncio.sleep(0.1)

        # confirmation: +1 click at tens = +10W
        await d.press(CMD_UP, reliable=True)
        d.setpoint_tenths += 100
        await d.on_command()
        await asyncio.sleep(5.0)
        increase = d.P - self.setpoint_w
        await d.off_command()
        await asyncio.sleep(1.0)
        print(f"confirmation: increase {increase:+.1f}W (expect ~+10W)")
        if not (5.0 < increase < 50.0):
            raise RuntimeError(
                "confirmation FAILED - cursor not at the tens digit")
        self.setpoint_w += CLICK_W
        print(f"ready: cursor at tens digit, setpoint {self.setpoint_w:.1f}W, "
              f"load OFF")

    # ---------- commands ----------

    async def _clicks(self, n):
        d = self.d
        btn = CMD_UP if n > 0 else CMD_DOWN
        for _ in range(abs(n)):
            await asyncio.sleep(0.05)
            await d.press(btn, reliable=True)

    async def _verify_round(self):
        """ON for 3s, measure the delta vs the tracked setpoint."""
        d = self.d
        await d.on_command()
        self.state = True
        await asyncio.sleep(3.0)
        residual = self.setpoint_w - d.P
        await d.off_command()
        self.state = False
        await asyncio.sleep(1.0)
        print(f"verify: measured {d.P:.1f}W, "
              f"residual {residual:+.1f}W")
        return residual

    async def cmd_set(self, arg):
        try:
            goal_w = float(arg)
        except (TypeError, ValueError):
            print("usage: set <watts>")
            return
        goal_w = max(MIN_W, min(MAX_W, goal_w))
        delta = goal_w - self.setpoint_w
        n = round(delta / CLICK_W)
        print(f"set {goal_w:.1f}W: delta {delta:+.1f}W -> {n} clicks")
        await self._clicks(n)
        self.setpoint_w += n * CLICK_W

        # verification round: ON 3s, check the delta, correct it
        residual = await self._verify_round()
        n2 = round(residual / CLICK_W)
        if n2 != 0:
            print(f"correction: {n2} clicks")
            await self._clicks(n2)
            self.setpoint_w += n2 * CLICK_W
            residual = await self._verify_round()
            if abs(residual) > CLICK_W / 2:
                print(f"warning: still off after correction "
                      f"(residual {residual:+.1f}W)")
        print(f"setpoint {self.setpoint_w:.1f}W, load OFF")

    async def cmd_on(self):
        await self.d.on_command()
        self.state = True
        print("load ON")

    async def cmd_off(self):
        await self.d.off_command()
        self.state = False
        print("load OFF")

    def cmd_status(self):
        d = self.d
        print(f"state={'ON' if self.state else 'OFF'} "
              f"setpoint={self.setpoint_w:.1f}W "
              f"V={d.V} I={d.I} P={d.P:.1f}W")


async def main():
    shell = DL24MShell()
    try:
        await shell.startup()
    except Exception as e:
        print(f"startup failed: {e}", file=sys.stderr)
        await shell.d.disconnect()
        return 1

    print("commands: set <0-350> | on | off | status | quit")
    loop = asyncio.get_running_loop()
    try:
        while True:
            line = await loop.run_in_executor(None, input, "dl24m> ")
            parts = line.strip().lower().split()
            if not parts:
                continue
            cmd, *args = parts
            if cmd == "quit" or cmd == "exit":
                break
            elif cmd == "set":
                await shell.cmd_set(args[0] if args else None)
            elif cmd == "on":
                await shell.cmd_on()
            elif cmd == "off":
                await shell.cmd_off()
            elif cmd == "status":
                shell.cmd_status()
            else:
                print("commands: set <0-350> | on | off | status | quit")
    except (EOFError, KeyboardInterrupt):
        print()
    finally:
        try:
            # only send OFF if conducting AND last commanded ON, so a
            # redundant OK does not toggle the load back on
            if shell.d.is_on and shell.d._cmd_state:
                await shell.d.off_command()
        except Exception:
            pass
        await shell.d.disconnect()
    return 0


if __name__ == "__main__":
    sys.exit(asyncio.run(main()))
