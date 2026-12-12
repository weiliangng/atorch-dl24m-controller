# atorch-dl24m-controller

Control an **ATORCH DL24M** electronic load from a PC over BLE, with a local
control surface an agent (or a shell script) can drive.

```bash
python -m atorch_dl24 set 60 --run      # programme 60 W, leave it running
python -m atorch_dl24 serve             # udp://127.0.0.1:5599 + http://127.0.0.1:5600
```

```
$ python -m atorch_dl24 send '{"cmd":"status"}'
{"id":null,"ok":true,"cmd":"status","result":{...},"state":{"load":"on","setpoint_w":60.0,
 "voltage_v":23.6,"current_a":2.542,"power_w":59.98,...}}
```

---

## 1. What this replaces

`dl24m.py` / `dl24m_cli.py` (the previous implementation) worked, but only
just: every session blindly swept **732 button presses** to zero the
setpoint counter, then re-derived the edit-cursor position by ramping the
load up until something tripped - at one point drawing 430 W from the
supply - and it trusted telemetry parsed straight out of raw BLE
notifications. It had no persistent state, so every run paid that cost
again.

This package keeps the parts that were correct and replaces the rest:

| previous | now |
|---|---|
| 732 press sweep, every session | 65 DOWN presses (monotone, clamps at zero), and only when state is unknown |
| blind trip-based identification on every run | cursor map measured once, persisted, re-anchored in one blip if it drifts |
| telemetry parsed per-notification, no re-assembly | `FrameAssembler` accepts split/merged frames (ported from the ESPHome component) |
| commands written to `FFE1` | commands go to `FFE2` (the documented command channel), `FFE1` fallback |
| state re-derived from scratch | `dl24m_state.json` holds the map + setpoint + address |
| no agent interface | UDP JSON + optional HTTP, one command set |
| undocumented behaviour | `docs/PROTOCOL.md`: the measured protocol, the digit map, the switch-off tail, latency |

---

## 1a. Using it as an agent

* `AGENTS.md` — how to drive the load and the rules to follow
* `.opencode/skills/atorch-dl24-load/SKILL.md` — the same knowledge as an
  OpenCode skill. It is registered **from this directory** by
  `skills` in `~/.config/opencode/opencode.json`, so there is no installed
  copy to keep in sync and the repo is the only copy.
* `docs/PROTOCOL.md` — the protocol and what the hardware actually does

```bash
python -m atorch_dl24 serve --open     # then drive it over HTTP or UDP
```

---

## 2. The protocol, as verified on this unit

Legacy Atorch framing over BLE (`0000ffe0` service):

| characteristic | direction | content |
|---|---|---|
| `0000ffe1` | device → host, and also accepts writes | 36-byte report, 1 Hz |
| `0000ffe2` | host → device | 10-byte command |

```
report    FF 55 01 <type> ...measurements...     <junk byte>
command   FF 55 11 <type> <cmd> <u32 BE value>   <checksum>
checksum  (sum of bytes from offset 2 to -1) XOR 0x44
```

Decoded report fields (DC meter, `type=0x02`):

| offset | field | scale |
|---|---|---|
| 4..6 | voltage | ×0.1 V |
| 7..9 | current | ×0.001 A |
| 10..12 | capacity | ×0.01 Ah |
| 13..16 | energy | ×10 Wh |
| 24..25 | temperature | °C |
| 26..27 / 28 / 29 | runtime h / m / s | |
| 30 | backlight | s |

Commands: `0x31` SET, `0x32` OK (load on/off), `0x33` +, `0x34` −, plus
`0x01..0x05` counter resets and `0x21` backlight / `0x22` price.

### Three facts that shape the design

1. **There is no setpoint and no load-state field.** Changing the setpoint by
   two clicks while the load conducts changes nothing in the report. Only the
   buttons can change it, so the host must track it.
2. **This firmware never sends reply frames** (`FF 55 02`). Delivery rests on
   the ATT layer: commands are written *with response*.
3. **The report checksum is junk** on the DL24M (upstream ships
   `check_crc: false` for it), so reports are decoded but not rejected on
   checksum.

---

## 3. The control model

The front panel is a five-position cursor over the digits of the setpoint:

```
position:  0     1     2      3       4
step:     1 W  10 W  100 W  1000 W  0.1 W      <- measured, not assumed
```

* `SET` advances the cursor (wrapping).
* `+`/`−` add/subtract one step on the current digit; carries propagate
  upward and `−` clamps at zero.
* `OK` toggles the load.

`calibrate` measures that map (one protected blip per position, ~90 s), stores
it in `dl24m_state.json`, and every later session just tracks SET presses.

`set <watts>` then: move the cursor to the 10 W digit → click whole tens →
move to the 1 W digit → click the remainder → blip the load on for three
frames and compare measured power against the **requested** target. If it is
off by a few watts the setpoint is trimmed closed-loop (the residual is
clicked away on the 1 W digit, which is possible because the load is a power
load), so `set 60` really does leave it drawing 60 W.

### Self-healing

A lost BLE press is a fact of life on this hardware, and a single lost `SET`
shifts the entire map by one position - which is how a "30 W" placement once
landed on the 1000 W digit. Every `set` therefore verifies itself, and on
mismatch:

1. `align` - zero the counter, measure the digit under the cursor, rotate the
   stored map to match (one blip, no re-learning);
2. still wrong → full `calibrate`;
3. still wrong → return `match: false` and leave the load off.

`resync` on connect does the same check for the persisted setpoint, including
the case "we think the setpoint is 0 but power is flowing" (which means the
tracking is stale → re-zero).

---

## 4. Measured quirks of this unit (23.6 V supply)

| behaviour | observation |
|---|---|
| power tracking | measured ≈ target: 5 → 5.1, 30 → 30.3, 45 → 45.0, 60 → 60.0, 90 → 90.3, 120 → 120.2, 150 → 147.4 W |
| minimum conduction | 1 W setpoint draws nothing, 5 W conducts; verification is skipped below `min_conducting_w` (3 W) |
| thousands digit | clamps at ~19 A ≈ 410 W, i.e. the supply's limit, not the setpoint |
| switch-off transient | 100 W → ~8 W at +1 s, then ≈13 %/s decay to <2 W after ~12 s |
| switch-on | visible on the next 1 Hz frame |
| ON/OFF at 0 W | not observable (nothing conducts) - reported as `unknown` |

The slow off-transient is why a level threshold alone cannot answer "is it
off?": a decaying tail looks exactly like a load running at a few watts. The
controller classifies **steady vs decaying** (a power load holds its
setpoint; a switch-off falls), which is also why the old script's blunt
`I < 0.25 A` convention exists.

### Where the latency goes

The BLE link is held open for the life of the server; `ping`/`status` answer in
**~3 ms** and a redundant `on`/`off` in ~10 ms. What costs time is the 1 Hz
report stream plus the settling needed to be sure a command took effect:

| operation | time | why |
|---|---|---|
| `status`, redundant `on`/`off` | ~3-10 ms | nothing to wait for |
| `on` / `off` | ~1.0 s | press OK, wait one post-press frame (~0.2 s guard + up to 1 s) |
| `set` | ~5-8 s | placement + one verification blip (on, 3 samples, off) |
| `set ... run` | ~5 s | the blip doubles as the switch-on |
| `calibrate` | ~90 s | five probes, one of which has to be cut by the trip |

The old numbers for the same calls were 8055 ms (`on`), 8054 ms (`off`) and
20943 ms (`set`), all spent waiting for four-frame shape classifications that
one post-press sample makes unnecessary.

---

## 5. Install

```bash
pip install bleak          # the only dependency
pip install -e .           # optional: gives you the `atorch-dl24` command
```

The load advertises as `DL24M_BLE`. The first run scans for it (~12 s) and
remembers the address in `dl24m_state.json`; later runs connect directly.
Override with `--address` or `--name`.

---

## 5. Human dashboard

```bash
python -m atorch_dl24 serve --open      # opens http://127.0.0.1:5600/
```

Live power / voltage / current / temperature, a two-minute power trace with
the setpoint as a dashed line, and controls that map straight onto the API:

* `Load ON` / `Load OFF`
* setpoint box + slider, `−10 −1 +1 +10`, `Set`, `Set & run`, `Verify`, `Zero`
* keyboard: `space` toggles the load, `↑`/`↓` nudge by 1 W (`shift` = 10 W)
* a log of every action, including whether the verification matched

It is one self-contained page (no CDN, no build step) talking to the same
`/cmd` endpoint an agent would use, so anything you can click is scriptable.

## 6. CLI
```bash
python -m atorch_dl24 status [--json]      # telemetry + tracked state
python -m atorch_dl24 set 60 [--run]       # programme; verifies with a blip
python -m atorch_dl24 on | off
python -m atorch_dl24 monitor [--seconds N]
python -m atorch_dl24 sweep 10 100 10 [--csv out.csv]   # characterise the source
python -m atorch_dl24 verify               # blip + compare with the setpoint
python -m atorch_dl24 calibrate            # learn the cursor map
python -m atorch_dl24 align                # cheap re-anchor
python -m atorch_dl24 recover              # zero + full re-learn
python -m atorch_dl24 resync               # check persisted state
python -m atorch_dl24 press up 5           # raw button presses
python -m atorch_dl24 zero                 # drive the counter to 0 (DOWN only)
python -m atorch_dl24 serve [--open] [--deadman N]   # UDP :5599 + HTTP :5600
python -m atorch_dl24 send '{"cmd":"status"}'
python -m atorch_dl24 shell                # old stdin contract
```

On Windows, `serve.cmd` in the repo root does `serve --open` in a console
window, so the dashboard is a double-click. Extra flags pass through
(`serve.cmd --deadman 300`).

`set` leaves the load **off** unless `--run` is given, matching the old
script's behaviour. `dl24m.py` and `dl24m_cli.py` remain as shims, so
`cap_load_guard.ps1` keeps working unchanged.

---

## 7. Agent interface

Both transports share one command set. A request is a JSON object with
`cmd`; every reply carries a compact `state` snapshot so no second round trip
is needed.

### UDP (primary)

Send a datagram, get one datagram back:

```
$ python -m atorch_dl24 send '{"id":1,"cmd":"set","watts":45,"run":true}'
{"id":1,"ok":true,"cmd":"set",
 "result":{"setpoint_w":45.0,"requested_w":45.0,"was_w":0.0,
           "moves":[{"step_w":10.0,"clicks":4},{"step_w":1.0,"clicks":5}],
           "measurement":{"setpoint_w":45.0,"expected_w":45.0,"measured_w":44.95,
                          "residual_w":-0.05,"match":true,"tripped":false}},
 "state":{"load":"on","conducting":true,"setpoint_w":45.0,"voltage_v":23.5,
          "current_a":1.911,"power_w":44.91,"trips":0,"calibrated":true}}
```

Read-only commands never draw power: connecting is passive, and the
verification blip only happens on `set` / `verify` / `resync`.

Shortcuts are accepted too (`status`, `set 45 run`, `off`), and a JSON *list*
is executed in order. `watch` streams 1 Hz telemetry datagrams back to the
caller:
```json
{"cmd": "watch", "seconds": 600, "interval": 1.0}
{"event": "telemetry", "seq": 0, "telemetry": {...}, "state": {...}}
```

### HTTP (convenience)

```bash
curl -s localhost:5600/status
curl -s -X POST localhost:5600/cmd -d '{"cmd":"set","watts":60,"run":true}'
curl -s 'localhost:5600/set?watts=60&run=1'    # shorthand
```

`GET /` serves the [dashboard](#5-human-dashboard); `/help` returns the command
list as JSON.

### Commands

| cmd | parameters |
|---|---|
| `status`, `ping`, `help` | – |
| `set` | `watts`, `verify` (bool), `run` (bool), `precision_w` (1 / 10 / 0.1) |
| `on`, `off` | – |
| `press` | `button` = set/ok/up/down, `count` |
| `verify`, `resync`, `align`, `calibrate`, `recover`, `zero` | – |
| `limits` | `max_w`, `trip_w`, `probe_limit_w` |
| `reset` | `which` = energy/capacity/runtime/all |
| `watch` | `seconds`, `interval` |
| `stop` | – |

All commands are serialised behind one lock; the device is single-session, so
the server is the only BLE client while it runs.

> **PowerShell note.** PowerShell eats the double quotes in
> `python -m atorch_dl24 send '{"cmd":"status"}'`. Either pipe the JSON in
> (`'{"cmd":"status"}' | python -m atorch_dl24 send -`) or use `curl`. From
> Python/Node, send a raw datagram - that is all the protocol is.

---

## 8. Safety

* `max_w` (default 350 W) clamps every programmed setpoint.
* `trip_w` (default 380 W) is checked on **every** telemetry frame; a trip
  presses OK immediately and blocks further OK presses for 3 s so the
  emergency stop cannot be toggled back.
* Verification and probe blips use a **scoped** trip: 3× the target (min
  25 W), so a mis-placed setpoint is cut on the first frame instead of being
  sampled at 100 W+.
* `serve --deadman N` switches the load off if no client has sent a command
  for N seconds while it is conducting.
* The server switches the load off on shutdown, and `set` leaves it off
  unless you ask for `run`.
* Zeroing the counter is always safe: `−` is monotone and clamps at zero, so
  a blind sweep cannot increase power.

---

## 9. Layout

```
atorch_dl24/protocol.py   framing, checksum, report decode, frame assembler
atorch_dl24/link.py       bleak transport, FFE1/FFE2, report stream, presses
atorch_dl24/device.py     cursor model, calibration, placement, safety
atorch_dl24/server.py     UDP + HTTP command surface
atorch_dl24/web.py        browser dashboard
atorch_dl24/cli.py        command line, legacy shell
docs/PROTOCOL.md          measured protocol + control model (the reference)
AGENTS.md                 how a coding agent should drive and change this
.opencode/skills/         the same, as an OpenCode skill
tests/                    53 tests: protocol vectors + simulated front panel
```

```bash
python -m unittest discover -s tests
```

`tests/test_device.py` runs the whole control model against a simulated
front panel (five cursor positions, button semantics, 1 Hz reports), so the
placement, recovery and trip logic is regression-tested without hardware.
`tests/test_server.py` covers the UDP/HTTP surface, including a real
loopback datagram round trip.

`dl24m_state.json` (gitignored) holds the learned map, the tracked setpoint
and the BLE address. Delete it to force a fresh `calibrate`; use `--state`
to keep several loads apart.

---

## 10. Credits

Protocol work is not mine: the framing, checksum, report layout and command
codes are ported from [syssi/esphome-atorch-dl24](https://github.com/syssi/esphome-atorch-dl24)
(itself based on [NiceLabs/atorch-console](https://github.com/NiceLabs/atorch-console)),
with the DL24M button mapping from [flaviutamas' reversing notes](https://flaviutamas.com/2022/dl24m-reversing).
The ESPHome component is C++ for ESPHome and has no setpoint API (its entire
command surface is buttons and counter resets), which is why the cursor model
above exists here instead of being imported.

Not affiliated with ATORCH. Use at your own risk around things that can
overheat.
