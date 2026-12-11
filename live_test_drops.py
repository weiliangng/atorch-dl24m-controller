"""Live experiment: click delivery rate vs pulse spacing.
At each spacing (12ms, 60ms, 150ms): floor the counter, send exactly 500
'+' clicks (50.0W at the tenths digit), conduct, and measure how many
landed. Relative comparison cancels the metering offset."""

import asyncio
import time

from dl24m_ui import DL24UI, step_state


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
    print(f"bus {ui.V}V")
    # every program start: full state discovery (homing + cursor ID)
    result = await ui.discover()
    if not result:
        print("discovery failed - aborting")
        await ui.disconnect()
        return
    print(f"discovered: {result}\n")

    results = []
    for spacing_ms in (12, 60, 150):
        # floor from whatever the last burst left
        await ui.handle("home")            # tracked -> (0.0W, pos 4)
        n = 500                            # 50.0W worth of 0.1W clicks
        print(f"spacing {spacing_ms}ms: sending {n} clicks "
              f"({n * 0.1:.1f}W)...")
        t0 = time.monotonic()
        await ui.send(0x33, n, delay=spacing_ms / 1000.0, reliable=True)
        dt = time.monotonic() - t0
        ui.setpoint_tenths = ui.setpoint_tenths + n
        expect_w = ui.setpoint_tenths / 10.0
        await ui.cmd_on(expect_w=expect_w)
        if not ui.is_on:
            print(f"  spacing {spacing_ms}ms: no conduction - skipping")
            results.append((spacing_ms, None))
            continue
        last, peak = await measure_while_on(ui, 4.0)
        landed = (last * 10 - (ui.setpoint_tenths - n)) / n * 100.0
        results.append((spacing_ms, landed))
        print(f"  -> burst took {dt:.1f}s; settled {last:.1f}W; "
              f"landed {landed:.1f}/500 clicks "
              f"({100 * landed / n:.1f}% delivery)")
        await ui.cmd_off()

    print("\n=== DELIVERY RATE vs SPACING ===")
    base = next((l for s, l in results if s == 150 and l is not None), None)
    for s, landed in results:
        if landed is None:
            print(f"  {s:4d} ms : no data")
        else:
            rel = f" (relative to 150ms: {landed - base:+.1f} clicks)" \
                if base is not None else ""
            print(f"  {s:4d} ms : {landed:.1f}/500 = "
                  f"{100 * landed / 500:.1f}%{rel}")
    await ui.disconnect()


asyncio.run(main())
