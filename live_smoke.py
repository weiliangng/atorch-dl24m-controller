"""Live smoke test of the final architecture:
sync (homing + discovery) -> set 60W (floor-climb-top-up) -> verify."""

import asyncio
import time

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
    result = await ui.discover()
    if not result or not result.get("verified"):
        print("SMOKE: discovery did not verify - aborting")
        await ui.disconnect()
        return

    t0 = time.monotonic()
    await ui.handle("set 60.0W")
    dt = time.monotonic() - t0
    if not ui.is_on:
        await ui.cmd_on(expect_w=60.0)
    last, peak = await measure_while_on(ui, 4.0)
    ok = abs(last - 60.0) <= 4.5
    print(f"SMOKE set 60W: settled {last:.2f}W peak {peak:.2f}W in {dt:.0f}s "
          f"-> {'PASS' if ok else 'FAIL'}")
    await ui.cmd_off()
    await ui.disconnect()


asyncio.run(main())
