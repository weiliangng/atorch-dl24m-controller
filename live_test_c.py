"""Live Section C: the M-free measure-and-top-up placement loop.
Declares the current state (~40W), then converges to 60W purely by
measure -> press -> measure, self-correcting in BOTH directions."""

import asyncio
import time

import dl24m_ui as core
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
    print(f"bus {ui.V}V, start I={ui.I:.3f}A")

    # declare the known state from Section A: ~40W at the tenths digit
    await ui.handle("pos 4")
    await ui.handle("val 40.0W")
    await ui.cmd_on(expect_w=40.0)
    if not ui.is_on:
        print("C: FAIL - no conduction")
        await ui.disconnect()
        return

    goal = 60.0
    offset_est = None          # learned: measured - tracked setpoint
    history = []
    for rnd in range(6):
        last, peak = await measure_while_on(ui, 3.0)
        # calibrate the offset from the tracked setpoint each round
        sp_w = ui.setpoint_tenths / 10.0
        offset_est = last - sp_w
        shortfall = goal - last
        history.append((round(sp_w, 1), round(last, 1), round(shortfall, 2)))
        if abs(shortfall) <= 2.0:
            print(f"C: converged at {last:.2f}W (goal {goal}) in {rnd} rounds")
            break
        clicks = max(1, round(shortfall * 10))
        btn = "UP" if shortfall > 0 else "DOWN"
        print(f"C round {rnd}: setpoint {sp_w:.1f}W measured {last:.2f}W "
              f"(offset {offset_est:+.2f}W) -> {btn} x{clicks}")
        await ui.send(0x33 if shortfall > 0 else 0x34, clicks,
                      delay=0.05, reliable=True)
        for _ in range(clicks):
            step = "+" if shortfall > 0 else "-"
            ui.setpoint_tenths, ui.cursor_pos = step_state(
                ui.setpoint_tenths, ui.cursor_pos, step)
    else:
        last, peak = await measure_while_on(ui, 3.0)
        print(f"C: final {last:.2f}W after 6 rounds")
        check = abs(last - goal) <= 3.0
        print(f"C verdict: {'PASS' if check else 'FAIL'} "
              f"(|err| <= 3.0W after offset calibration)")
        await ui.cmd_off()
        await ui.disconnect()
        return
    last, peak = await measure_while_on(ui, 3.0)
    check = abs(last - goal) <= 3.0
    print(f"C verdict: {'PASS' if check else 'FAIL'} final {last:.2f}W "
          f"(goal {goal}, |err| <= 3.0W)")
    print(f"C history (setpoint, measured, shortfall): {history}")
    await ui.cmd_off()
    await ui.disconnect()


asyncio.run(main())
