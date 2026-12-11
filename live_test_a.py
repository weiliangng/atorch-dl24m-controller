"""Live Section A (v2): floor clamp + click accounting at the tenths digit.
Every phase uses placements big enough to see above the metering noise."""

import asyncio
import time

import dl24m_ui as core
from dl24m_ui import DL24UI


async def measure_while_on(ui, seconds=4.0):
    peak, last = 0.0, None
    t_end = time.monotonic() + seconds
    while time.monotonic() < t_end:
        await ui.wait_frame()
        last = ui.P
        peak = max(peak, ui.P)
    return last, peak


async def main():
    ui = DL24UI()
    await ui.connect()
    print(f"bus {ui.V}V, start I={ui.I:.3f}A")

    # --- A1: home (floor clamp), then +50 reliable clicks = 5.0W ---
    await ui.handle("pos 4")
    await ui.handle("home")            # ends tracked at (0.0W, pos 4)
    print("A1: sending 50 reliable '+' clicks (5.0W)...")
    await ui.send(0x33, 50, delay=0.05, reliable=True)
    ui.setpoint_tenths = 50            # tracked: 5.0W
    await ui.cmd_on(expect_w=5.0)
    if not ui.is_on:
        print("A1: FAIL - no conduction at 5W placement")
        await ui.disconnect()
        return
    last, peak = await measure_while_on(ui, 4.0)
    err = last - 5.0
    print(f"A1 floor+5W: settled {last:.2f}W peak {peak:.2f}W "
          f"-> err {err:+.2f}W (offset ~+3.5W expected)")
    print(f"A1 verdict: {'PASS' if abs(err) <= 4.5 else 'FAIL'}")
    await ui.cmd_off()

    # --- A2: click accounting - +250 reliable clicks = +25.0W -> 30.0W ---
    print("A2: sending 250 reliable '+' clicks (5.0W -> 30.0W)...")
    t0 = time.monotonic()
    await ui.send(0x33, 250, delay=0.05, reliable=True)
    print(f"A2: clicks done in {time.monotonic()-t0:.1f}s")
    ui.setpoint_tenths = 300           # tracked: 30.0W
    await ui.cmd_on(expect_w=30.0)
    last, peak = await measure_while_on(ui, 4.0)
    err = last - 30.0
    print(f"A2 click accounting: settled {last:.2f}W for 30.0W of clicks "
          f"-> err {err:+.2f}W")
    print(f"A2 verdict: {'PASS' if abs(err) <= 4.5 else 'FAIL'}")
    await ui.cmd_off()
    await ui.disconnect()


asyncio.run(main())
