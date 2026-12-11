# ATORCH DL24M BLE control (minimal)

Minimal Python control for the ATORCH DL24M electronic load over BLE.
Single file, stdlib + bleak, fully logged.

Scope is deliberately small:

1. **BLE connection + the device's command set** — button-emulation frames
   (M / OK / UP / DOWN / reset), telemetry parse (V, I, power, temp), a
   flight-recorder debug log (`dl24m_debug.log`), and layered safety
   (watcher trips with full context, verified retry-hardened ON/OFF).
2. **Homing** (hand-specified): `[M, -x10 acked, -x50 fast] x 12` — every
   cursor position receives a monotone floor burst, so the counter ends at
   ~0000.0 regardless of start value or cursor position.
3. **Digit identification** (slope method): after homing, the load is
   switched ON and `+` is pressed in escalating bursts (1, 10, 40, 100).
   The per-press power slope identifies which digit the cursor sits on
   (0.1 / 1 / 10 / 100 W per click); the unknown metering offset cancels
   in the slope. A single press tripping the limit = the thousands digit
   (and triggers one homing retry).

Both run automatically at every program start, so the state is always
fully known without prior knowledge or manual declaration.

## Run

```bash
pip install bleak
python dl24m.py
```

Commands once running:

```
on | off          verified, retry-hardened (presses can be lost in the
                  module->MCU UART hop; telemetry is the only truth)
home              re-run homing + digit identification
up N / down N     raw button presses
m N               raw cursor move (weight becomes unknown -> rerun home)
stats             live values + trip count
reset             clear Ah/Wh/timer counters
quit
```

## Verified behavior (DL24M fw 2.1)

- Homing floors any counter value (12 cycles x 60 presses, monotone and
  idempotent at every digit; dropped presses covered by the fast tail)
- Digit identification returns the correct weight (0.1 / 1 / 10 / 100 W)
- Telemetry ~1 Hz; the incoming checksum byte is garbage on this firmware
  and is never validated
- Presses can be dropped in the module->MCU UART hop (~2-4% at any pulse
  spacing) - hence every action is verified against telemetry, and the
  pulse rate does not matter

## Safety

- Watcher trips on >200 W (configurable), overtemp >65 C, or bus collapse,
  with the full V/I/P context written to the debug log
- ON/OFF verified by telemetry with up to 3 attempts each
- The CLI cuts the load before exiting if it is conducting

Use a current-limited supply. Not affiliated with ATORCH; protocol details
from public reverse-engineering work (flaviutamas, NiceLabs, syssi,
improwis) plus live verification on fw 2.1.
