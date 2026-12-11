"""
dl24m_test.py - comprehensive command-interplay test suite for the DL24M.

Every setpoint placement is verified by actually conducting: the unified
'set' command places (blind-from-tracked-state when OFF), turns ON, then
runs its verify/self-heal pass - and the suite independently measures the
settled power, checks overshoot, and turns the load OFF.

Resilience: every test START and verdict is appended immediately to
dl24m_test_results.jsonl (partial results survive a crash or PSU OCP trip),
and a bus-voltage collapse mid-test aborts cleanly with remaining tests
marked SKIPPED instead of cascading failures.

Run: python dl24m_test.py
"""

import asyncio
import json
import time

import dl24m_ui as core
from dl24m_ui import DL24UI, step_state

RESULTS_FILE = "dl24m_test_results.jsonl"
RESULTS = []
ABORT = False


def _append(rec):
    with open(RESULTS_FILE, "a", encoding="utf-8") as f:
        f.write(json.dumps(rec) + "\n")


def mark(name, status="START"):
    _append({"t": time.strftime("%H:%M:%S"), "name": name, "status": status})


def check(name, ok, detail, status="DONE"):
    rec = {"t": time.strftime("%H:%M:%S"), "name": name, "ok": bool(ok),
           "detail": detail, "status": status}
    RESULTS.append(rec)
    _append(rec)
    print(f"{'PASS' if ok else 'FAIL'}  {name:46s} {detail}", flush=True)


class SourceTripped(Exception):
    pass


async def measure_while_on(ui, seconds=4.0):
    """Measure settled power + peak while ON. Raises SourceTripped if the
    bus collapses (PSU OCP) mid-measurement."""
    peak, last = 0.0, None
    t_end = time.monotonic() + seconds
    while time.monotonic() < t_end:
        await ui.wait_frame()
        last = ui.P
        peak = max(peak, ui.P)
        if (ui.V or 99.0) < core.V_MIN:
            raise SourceTripped(f"bus collapsed to {ui.V}V at {ui.P:.0f}W")
    return last, peak


async def set_and_verify(ui, name, target_w, expect_hint=True):
    global ABORT
    if ABORT:
        check(name, False, "skipped (source tripped earlier)", status="SKIPPED")
        return
    mark(name)
    try:
        await ui.handle(f"set {target_w:.1f}W")
        if not ui.is_on:
            await ui.cmd_on(expect_w=target_w if expect_hint else None)
        if not ui.is_on:
            check(name, False, "load never drew current")
            return
        last, peak = await measure_while_on(ui, 4.0)
        tol = max(4.0, target_w * 0.05) + 3.5   # +3.5W: device metering offset
        peak_lim = target_w + max(3.0, target_w * 0.05) + 3.5
        ok = abs(last - target_w) <= tol and peak <= peak_lim
        check(name, ok, f"settled {last:.1f}W (target {target_w:.1f} "
              f"tol ±{tol:.1f}) peak {peak:.1f}W (limit {peak_lim:.1f})")
        await ui.cmd_off()
    except SourceTripped as e:
        ABORT = True
        check(name, False, str(e), status="SOURCE_TRIPPED")
        try:
            await ui.cmd_off()
        except Exception:
            pass
    except Exception as e:
        check(name, False, f"exception: {type(e).__name__}: {e}")
        try:
            if ui.cursor_pos is not None:
                await ui.handle("home")
                await ui.cmd_off()
        except Exception:
            pass


async def main():
    global ABORT
    ui = DL24UI()
    await ui.connect()
    # preflight: the suite is meaningless without bus voltage
    if (ui.V or 0) < 20.0:
        print(f"PREFLIGHT FAIL: bus at {ui.V}V (need >= 20V). "
              f"Turn the bench supply on and rerun. Load left OFF.")
        await ui.disconnect()
        return
    print(f"preflight: bus {ui.V}V OK")
    print("=== COMPREHENSIVE COMMAND INTERPLAY SUITE ===\n", flush=True)
    _append({"t": time.strftime("%H:%M:%S"), "status": "SUITE_START",
             "bus_v": ui.V})

    # Device state from the previous session: stale ~500W setpoint,
    # cursor at the 1000s digit. Home from there.
    await ui.handle("pos 0")
    await ui.handle("home")

    try:
        # T0: home correctness from a 500W stale setpoint
        mark("T0 home defuses 500W stale setpoint")
        try:
            await ui.cmd_on()
            await ui.settle(core.SETTLE_S)
            p_last, peak = await measure_while_on(ui, 3.0)
            check("T0 home defuses 500W stale setpoint", p_last is not None
                  and p_last <= 5.0, f"draws {p_last:.2f}W (peak {peak:.2f}W)")
            await ui.cmd_off()
        except SourceTripped as e:
            ABORT = True
            check("T0 home defuses 500W stale setpoint", False, str(e),
                  status="SOURCE_TRIPPED")
        except Exception as e:
            check("T0 home defuses 500W stale setpoint", False, f"{e}")

        # T1: single-click placement - the lost-click bug (1x DOWN at 10s)
        await set_and_verify(ui, "T1 set 50W (single DOWN click)", 50.0)

        # T2: climb
        await set_and_verify(ui, "T2 set 100W (climb)", 100.0)

        # T3: no-op interplay (same target twice)
        if not ABORT:
            mark("T3 set 100W again (no-op path)")
            try:
                await ui.handle("set 100.0W")   # expect 'already at target'
                await ui.cmd_on(expect_w=100.0)
                last, peak = await measure_while_on(ui, 3.0)
                check("T3 set 100W again (no-op path)",
                      abs(last - 100.0) <= 4.0,
                      f"settled {last:.1f}W peak {peak:.1f}W")
                await ui.cmd_off()
            except SourceTripped as e:
                ABORT = True
                check("T3 set 100W again (no-op path)", False, str(e),
                      status="SOURCE_TRIPPED")
            except Exception as e:
                check("T3 set 100W again (no-op path)", False, f"{e}")

        # T4: raw DOWN interplay - tracked borrow
        if not ABORT:
            mark("T4 raw DOWN x1 (tracked borrow)")
            try:
                sp, pos = ui.setpoint_tenths, ui.cursor_pos
                sp, pos = step_state(sp, pos, "-")
                ui.setpoint_tenths, ui.cursor_pos = sp, pos
                await ui.handle("down 1")
                expect_w = sp / 10
                await ui.cmd_on(expect_w=expect_w if expect_w > 5 else None)
                if ui.is_on:
                    last, peak = await measure_while_on(ui, 4.0)
                    check("T4 raw DOWN x1 (tracked borrow)",
                          abs(last - expect_w) <= 4.0,
                          f"tracked {expect_w:.1f}W, measured {last:.1f}W")
                else:
                    check("T4 raw DOWN x1 (tracked borrow)", expect_w <= 2.0,
                          f"no draw; tracked {expect_w:.1f}W (~0 expected)")
                await ui.cmd_off()
            except SourceTripped as e:
                ABORT = True
                check("T4 raw DOWN x1 (tracked borrow)", False, str(e),
                      status="SOURCE_TRIPPED")
            except Exception as e:
                check("T4 raw DOWN x1 (tracked borrow)", False, f"{e}")

        # T5: M interplay - coarse cursor, then raw DOWN
        if not ABORT:
            mark("T5 raw DOWN after M (tracked)")
            try:
                await ui.handle("set 150.0W")   # re-anchor known state
                await ui.handle("m 1")
                sp, pos = ui.setpoint_tenths, ui.cursor_pos
                sp, pos = step_state(sp, pos, "-")
                ui.setpoint_tenths, ui.cursor_pos = sp, pos
                await ui.handle("down 1")
                expect_w = sp / 10
                if expect_w >= 5:
                    await ui.cmd_on(expect_w=expect_w)
                    last, peak = await measure_while_on(ui, 4.0)
                    check("T5 raw DOWN after M (tracked)",
                          abs(last - expect_w) <= max(2.0, expect_w * 0.05),
                          f"tracked {expect_w:.1f}W, measured {last:.1f}W")
                    await ui.cmd_off()
                else:
                    check("T5 raw DOWN after M (tracked)", True,
                          f"tracked {expect_w:.1f}W below conduction band")
            except SourceTripped as e:
                ABORT = True
                check("T5 raw DOWN after M (tracked)", False, str(e),
                      status="SOURCE_TRIPPED")
            except Exception as e:
                check("T5 raw DOWN after M (tracked)", False, f"{e}")

        # T6: live climb while ON (self-heal armed) - real 200W transition
        if not ABORT:
            mark("T6 live climb to 200W")
            try:
                await ui.cmd_on(expect_w=50.0)
                if not ui.is_on:
                    await ui.handle("set 50.0W")
                await ui.handle("set 200.0W")   # live climb inside cmd_set
                last, peak = await measure_while_on(ui, 4.0)
                check("T6 live climb to 200W",
                      abs(last - 200.0) <= max(2.0, 8.0) and peak <= 230,
                      f"settled {last:.1f}W peak {peak:.1f}W")
            except SourceTripped as e:
                ABORT = True
                check("T6 live climb to 200W", False, str(e),
                      status="SOURCE_TRIPPED")
            except Exception as e:
                check("T6 live climb to 200W", False, f"{e}")

        # T7: live descent while ON
        if not ABORT:
            mark("T7 live descent to 80W")
            try:
                await ui.handle("set 80.0W")
                last, peak = await measure_while_on(ui, 4.0)
                check("T7 live descent to 80W",
                      abs(last - 80.0) <= max(2.0, 4.0),
                      f"settled {last:.1f}W peak {peak:.1f}W")
            except SourceTripped as e:
                ABORT = True
                check("T7 live descent to 80W", False, str(e),
                      status="SOURCE_TRIPPED")
            except Exception as e:
                check("T7 live descent to 80W", False, f"{e}")

        # T8: rapid toggle interplay
        if not ABORT:
            mark("T8 rapid ON/OFF toggles x2")
            try:
                for k in range(2):
                    await ui.cmd_on(expect_w=80.0)
                    await ui.cmd_off()
                check("T8 rapid ON/OFF toggles x2", not ui.is_on,
                      f"final {'ON' if ui.is_on else 'OFF'}")
            except Exception as e:
                check("T8 rapid ON/OFF toggles x2", False, f"{e}")

        # T9: live home floor
        if not ABORT:
            mark("T9 home while ON floors live")
            try:
                await ui.cmd_on(expect_w=80.0)
                if ui.is_on:
                    await ui.handle("home")
                    await ui.settle(core.SETTLE_S)
                    last, peak = await measure_while_on(ui, 3.0)
                    check("T9 home while ON floors live",
                          last is not None and last <= 5.0,
                          f"draws {last:.2f}W")
                else:
                    check("T9 home while ON floors live", False,
                          "load never drew current")
                await ui.cmd_off()
            except SourceTripped as e:
                ABORT = True
                check("T9 home while ON floors live", False, str(e),
                      status="SOURCE_TRIPPED")
            except Exception as e:
                check("T9 home while ON floors live", False, f"{e}")

        # T10: final placement
        await set_and_verify(ui, "T10 final set 120W", 120.0)

    finally:
        try:
            if ui.is_on:
                await ui.cmd_off()
        except Exception:
            pass

    print("\n=== SUMMARY ===")
    done = [r for r in RESULTS if r.get("status") == "DONE"]
    passed = sum(1 for r in done if r["ok"])
    for r in RESULTS:
        st = r.get("status", "DONE")
        tag = "" if st == "DONE" else f" [{st}]"
        print(f"{'PASS' if r.get('ok') else 'FAIL'}  {r['name']:46s} "
              f"{r['detail']}{tag}")
    print(f"\n{passed}/{len(done)} passed, "
          f"{len(RESULTS) - len(done)} skipped/aborted")
    print(f"results file: {RESULTS_FILE}")
    _append({"t": time.strftime("%H:%M:%S"), "status": "SUITE_END",
             "passed": passed, "done": len(done), "total_records": len(RESULTS)})
    try:
        if ui.is_on:
            await ui.cmd_off()
    except Exception:
        pass
    await ui.disconnect()


if __name__ == "__main__":
    asyncio.run(main())
