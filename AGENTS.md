# AGENTS.md

Instructions for coding agents working in this repository or driving the
hardware it controls.

**This repository is the source of truth.** The OpenCode skill in
`.opencode/skills/atorch-dl24-load/` is registered straight from here (an entry
in the global `opencode.json`), so there is no second copy to keep in sync.
`docs/PROTOCOL.md` is authoritative for how the hardware behaves; this file is
authoritative for how to work here; the skill is a self-contained summary for
sessions that start outside the repo.

## What this is

A Python controller for an **ATORCH DL24M** electronic load, over the PC's BLE
(bleak). It exposes the load as a local UDP/HTTP JSON API and a browser
dashboard, so tests can be scripted without a human pressing buttons.

* `atorch_dl24/protocol.py` — wire format (ported from `syssi/esphome-atorch-dl24`)
* `atorch_dl24/link.py` — BLE transport
* `atorch_dl24/device.py` — cursor model, placement, verification, safety
* `atorch_dl24/server.py` — UDP + HTTP surface
* `atorch_dl24/web.py` — dashboard
* `atorch_dl24/cli.py` — CLI
* `docs/PROTOCOL.md` — **read this before changing control logic**

## Driving the hardware

Start the server once and talk to it. Do not open a second BLE connection; the
load accepts exactly one client and the server owns it.

```bash
python -m atorch_dl24 serve            # udp://127.0.0.1:5599, dashboard :5600
python -m atorch_dl24 serve --open     # same, opens the dashboard
```

```bash
curl -s localhost:5600/status
curl -s -X POST localhost:5600/cmd -d '{"cmd":"set","watts":60,"run":true}'
```

UDP: one JSON datagram in, one out.

```json
{"cmd": "set", "watts": 60, "run": true}
{"cmd": "off"}
{"cmd": "watch", "seconds": 300, "interval": 1.0}
```

Every reply has `ok`, `result` and a `state` snapshot
(`load`, `conducting`, `setpoint_w`, `voltage_v`, `current_a`, `power_w`,
`trips`, `calibrated`). Commands: `status`, `set`, `on`, `off`, `press`,
`verify`, `resync`, `align`, `calibrate`, `recover`, `zero`, `limits`,
`reset`, `watch`, `help`, `stop`.

## Rules

1. **Never program above the source's capability.** `max_w` (default 350) is a
   clamp, `trip_w` (default 380) is a per-frame emergency stop. Lower both when
   testing a small supply.
2. **`set` leaves the load off** unless `run: true`. Do not leave it on when a
   task finishes; send `off`.
3. **`OK` is a toggle with no state readback.** Never press it blindly twice.
   Confirm with the measured current first — the library does this, so use
   `on`/`off` rather than `press`.
4. **The report stream is 1 Hz.** Any state change costs about a second to
   confirm; `set` costs ~5-8 s because it verifies itself. Do not shorten that
   by polling in a tight loop.
5. **Below ~3 W the load does not conduct.** A small setpoint that "fails"
   verification is physics, not a bug.
6. **`calibrate` is a one-off ~90 s** and draws ~410 W for about a second on
   the thousands digit; the scoped trip cuts it. It is persisted in
   `dl24m_state.json`, so it should not be needed again unless the load is
   power cycled or a press is lost badly.

## Working on the code

```bash
python -m unittest discover -s tests      # 53 tests, no hardware needed
```

`tests/fakes.py` simulates the front panel (five cursor positions, button
semantics, 1 Hz reports, droppable presses). Extend it rather than testing
against the real load; use the hardware only for a final smoke test.

When changing control logic, keep these invariants:

* zeroing is DOWN-only (monotone, cannot increase power);
* placement math is based on the *tracked* setpoint, verification on the
  *requested target*;
* every recovery path ends with the load off unless the caller asked for `run`;
* an `OK` press is preceded by a fresh observation and followed by a sample
  composed after the press.
