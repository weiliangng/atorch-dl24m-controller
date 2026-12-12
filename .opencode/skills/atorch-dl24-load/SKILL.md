---
name: ATORCH DL24M load control
description: Drive the ATORCH DL24M 200 W electronic load on this PC over BLE — constant-power discharge tests, load on/off, capacity/energy logging, characterising a supply. Use when a task involves a discharge/load test, a supercap or battery constant-power test, or the DL24M/ATORCH load.
---

# Driving the DL24M electronic load

Controller repo: `C:\Users\ngwei\OneDrive\Documents\atorch-dl24m-controller`
Deep protocol notes: `docs/PROTOCOL.md` in that repo (read it before changing
control logic).

> This file lives in that repository and is registered with OpenCode from
> there, so edit it in the repo — there is no installed copy. The repo is the
> source of truth: `AGENTS.md` for working on the code, `docs/PROTOCOL.md` for
> protocol and measured behaviour, this file for operating the hardware.

The device is a 200 W / ~20 A constant-power load powered from a bench supply
(≈24 V). It has **no setpoint register** — the host has to click the front-panel
buttons and infer the result from measurements. The library does all of that;
always go through its API rather than pressing buttons.

## Start the server, then talk to it

```bash
cd C:\Users\ngwei\OneDrive\Documents\atorch-dl24m-controller
python -m atorch_dl24 serve            # udp 127.0.0.1:5599, dashboard :5600
python -m atorch_dl24 serve --open     # same, opens http://127.0.0.1:5600/
```

The load accepts exactly **one** BLE client: while the server runs, do not run
the CLI or a second connection against it.

Query with `curl` (easiest) or raw UDP JSON (one datagram in, one out):

```bash
curl -s localhost:5600/status
curl -s -X POST localhost:5600/cmd -d '{"cmd":"set","watts":60,"run":true}'
curl -s -X POST localhost:5600/cmd -d '{"cmd":"off"}'
```

```json
{"cmd": "set", "watts": 60, "run": true}     // "set and run"; run:false leaves it off
{"cmd": "on"}  {"cmd": "off"}
{"cmd": "watch", "seconds": 300, "interval": 1.0}   // streams 1 Hz telemetry
{"cmd": "limits", "max_w": 120, "trip_w": 140}      // when the supply is small
{"cmd": "stop"}
```

Every reply carries a `state` snapshot: `load`, `conducting`, `setpoint_w`,
`voltage_v`, `current_a`, `power_w`, `trips`, `calibrated`. Other commands:
`status`, `verify`, `resync`, `align`, `calibrate`, `recover`, `zero`, `reset`,
`help`.

## Safety rules (this switches real power)

1. Set `max_w` / `trip_w` to what the source can actually deliver before
   running anything. Defaults are 350 W / 380 W.
2. `set` leaves the load **off** unless `run: true`. Always `off` when finished,
   or start the server with `--deadman 120` so it cuts itself if you go quiet.
3. Below ~3 W the load does not conduct; a small setpoint is not a bug.
4. Never press `OK` twice in a row blindly — it is a toggle with no readback.
   Use `on`/`off`, which confirm with measured current.

## Expected timing (1 Hz telemetry, no shortcuts)

| operation | time |
|---|---|
| `status` | ~3 ms |
| `on` / `off` | ~1 s |
| `set` | 5-8 s (it verifies with a real measurement blip) |
| `set … run` | ~5 s |
| `calibrate` | ~90 s, one-off, persisted in `dl24m_state.json` |

A `set` response includes `measurement.measured_w` and `match`; check `match`
rather than assuming the setpoint was reached. If `note` mentions the
conduction floor, the requested power is too low.

## Logging a discharge test

```bash
curl -s -X POST localhost:5600/cmd -d '{"cmd":"set","watts":60,"run":true}' >/dev/null
curl -s -X POST localhost:5600/cmd -d '{"cmd":"watch","seconds":600,"interval":1}' 
```

`watch` sends `{"event":"telemetry","telemetry":{…},"state":{…}}` datagrams to
the caller once a second, including `capacity_ah` and `energy_wh`, so no local
logging code is needed. Or poll `GET /status` and read `telemetry`.

For a multi-point characterisation, `python -m atorch_dl24 sweep 10 120 10 --csv out.csv`
steps the setpoint and records V/I/P per point.

## When things look wrong

* `device_error: cannot verify conduction …` — setpoint below the floor.
* `match: false` with a large residual — the server auto-trims, then re-anchors
  the cursor map, then recalibrates. If it still fails, run `recover`.
* `no link` on the dashboard / connection refused — the server is not running,
  or another process (CLI, old server) owns the BLE link.
* `trip_count` increasing — the load hit `trip_w`; lower the setpoint or the
  source is current-limiting.
