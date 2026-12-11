# ATORCH DL24M BLE Controller

Python control for the **ATORCH DL24M electronic load** over Bluetooth LE —
deterministic setpoint placement with a **zero-overshoot guarantee**, a
feedback servo, passive mode inference, layered safety nets, and a GUI.

Developed and verified live against a DL24M (firmware 2.1, 600 W model) with
a 23–24 V bench supply at up to 250 W draw.

![screenshot](gui_screenshot.png)

## Why this exists

The DL24M's BLE interface is deliberately minimal: 1 Hz telemetry out, and
only **four button-emulation commands** in (SET / OK / UP / DOWN). There are
no direct setpoint writes, no ACKs, and no mode byte in the telemetry. This
project turns that into proper remote control anyway:

- **Counter model + BFS planner** — the set value behaves as a 5-digit
  decimal counter (`0000.0`) whose digits UP/DOWN increment depend on a
  cursor that the M button cycles (`0.1 → 1 → 10 → 100 → 1000 → wrap`).
  The planner knows these rules exactly and computes the *minimum-click*
  sequence to any target, with the invariant that no intermediate press can
  ever push power past the target (climbing) or the current value (descending).
- **Floor-clamp homing** — the counter's underflow rule (DOWN on a zero digit
  with all-zero digits to the left clamps the whole counter to `0000.1`)
  makes "go to zero" an open-loop, monotonic, feedback-free operation from
  any value.
- **Feedback servo** — fallback when the counter state is unknown: probes the
  step size by *decreasing* first (intrinsically safe), then pulses UP/DOWN
  closed-loop against the 1 Hz telemetry until the measured current/power
  matches the target.
- **State inference** — ON/OFF is inferred from current flow; mode
  (CC/CP/CR/CV) is guessed passively from telemetry invariants and `dI/dV`
  slope signatures.

## Hardware / requirements

- ATORCH DL24M electronic load (tested on firmware 2.1; likely works on
  other DL24-family units that speak the same "Atorch" BLE protocol)
- Windows / macOS / Linux with Bluetooth LE
- Python 3.10+
- `pip install bleak` (the GUI uses only stdlib tkinter beyond that)

## Files

| File | What it is |
|---|---|
| `dl24m_qt.py` | **GUI** (PySide6 + pyqtgraph) — live rolling plots (power/setpoint, current, voltage), ON/OFF, planner placement, servo, CSV logging |
| `dl24m_ui.py` | Core library + interactive command-line UI |
| `dl24m.py` | Earlier minimal CLI (servo only; superseded by `dl24m_ui.py`) |
| `dl24m_gui.py` | Legacy Tkinter GUI (kept for a dependency-free fallback) |

> Set your load's BLE MAC address in the `ADDRESS` constant at the top of
> each file (discover it with any BLE scanner; the device advertises as
> `DL24M_BLE`).

## Quick start (GUI)

```bash
pip install bleak PySide6 pyqtgraph
python dl24m_qt.py
```

1. **Connect** — telemetry panel and rolling plots go live at ~1 Hz
   (power + setpoint, current, voltage; last 3 minutes, linked axes).
2. If you've pressed buttons on the device since the last session, read the
   cursor position off the screen, set the spinner, click **Declare pos**.
3. **Home** — floors the setpoint to `0000.0` (open-loop, can never
   increase power).
4. Type a target (e.g. `100.0` `W`) → **GoTo (planner)** — lands exactly on
   the target with zero overshoot. **Declare val…** lets you start from a
   value you read off the screen (enables descending placements).
5. **ON** / **OFF** as needed. Tick **Log CSV** to record at 1 Hz.
6. Closing the window while the load is ON cuts the load first.

## Command-line UI

```bash
python dl24m_ui.py
```

| Command | Effect |
|---|---|
| `on` / `off` | load on/off, state-inferred and telemetry-verified |
| `set 2.5A` / `set 150W` | feedback servo to target (works when counter state is unknown) |
| `pos N` | declare cursor position (0=1000s … 4=0.1s), read off the screen |
| `home` | open-loop floor to `0000.0` via the underflow clamp |
| `goto 120.0W` | BFS minimum-click placement, zero overshoot |
| `val 200.0W` | declare current setpoint (read off the screen) |
| `on 200W` | ON with expected-draw hint (widens the safe-start window) |
| `mode` / `probe` | passive mode inference / active step probe |
| `cal` | re-measure the cursor step size |
| `up N` / `down N` / `m N` | raw button pulses |
| `stats` / `monitor 30` / `reset` | link stats / 1 Hz logging / clear counters |

`--batch` mode reads commands from stdin, e.g.:

```bash
printf 'pos 2\nhome\ngoto 100.0W\non\ngoto 150.0W\noff\nquit\n' | python dl24m_ui.py --batch
```

## Verified performance (DL24M fw 2.1, CP mode)

| Test | Result |
|---|---|
| BLE telemetry | ~1 Hz, 100% frames over 20 s, ±13 ms jitter |
| Cold placement + ON | 100 W target → 101 W measured |
| Setpoint transitions (up/down, 50–200 W) | all within **±0.5%** of target after 4 s settle |
| Zero-overshoot invariant | telemetry peak never exceeded the higher of (current, target) on any transition |
| Feedback servo | 250 W target → 255 W, converged in 9 s |
| Long hold | 150 W for minutes, temp 28–32 °C |

## Safety features

- **Zero-overshoot planner** — every click sequence is provably bounded
- **Continuous watcher** — over-power (>400 W), over-temp (>65 °C), or input
  voltage collapse triggers an immediate emergency cut on any telemetry frame
- **Safe-start watchdog** — every ON is observed for 4 s; a stale setpoint
  (the device's edit cursor auto-exits after an idle gap, which can silently
  defeat pre-ON flooring) is detected, cut, re-floored, and retried
- **Down-first probing** — cursor position is always measured by *decreasing*
  (can only approach zero), never by blind incrementing
- **Close-guard** — the GUI turns the load off before exiting

**Disclaimer:** this drives a 400 W-capable load over a fire-and-forget
radio link. Use a current-limited supply, watch your thermal margins, and
don't leave high-power runs unattended. The DL24M itself is known to thermally
throttle well below its nameplate rating.

## Protocol notes (DL24M fw 2.1, verified)

- Telemetry: 36-byte frames `FF 55 01 02 …` at 1 Hz — **the checksum byte is
  garbage on this firmware** (random); never validate it. Runtime always
  reads 0.
- Commands: 10-byte `FF 55 11 02 <cmd> <4 zero bytes> <checksum>`,
  `checksum = (sum bytes 2..8 & 0xFF) ^ 0x44`. No reply is ever sent.
  Commands: `0x31` SET/M, `0x32` OK/START (toggles load), `0x33` UP,
  `0x34` DOWN, `0x05` reset counters, `0x21` backlight timeout (the only
  value-carrying command that works).
- The older PX100 serial protocol (`B1 B2 …`) is **not** supported by the
  DL24M over BLE.
- Button semantics: set value is a `0000.0` counter; M cycles the cursor
  `0.1 → 1 → 10 → 100 → 1000 → wrap`; UP carries (9→10), DOWN borrows, and
  DOWN on a zero digit with all-zero digits to the left clamps the whole
  counter to `0000.1`.

## Credits

Protocol knowledge built on the work of
[flaviutamas' DL24M reverse engineering](https://flaviutamas.com/2022/dl24m-reversing),
[NiceLabs/atorch-console](https://github.com/CursedHardware/atorch-console),
[syssi/esphome-atorch-dl24](https://github.com/syssi/esphome-atorch-dl24),
and [improwis' dl24.py](https://www.improwis.com/projects/sw_dl24/).

MIT license — use at your own risk.
