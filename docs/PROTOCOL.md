# ATORCH DL24M — protocol notes and control model

Everything here was measured on a **DL24M, firmware 2.1**, over BLE, at
~23.6 V. It documents what the device *actually* does, including the parts
that are not in any of the public protocol descriptions, because those parts
determine how a controller has to be built.

Reference implementations this was ported from and checked against:

* [syssi/esphome-atorch-dl24](https://github.com/syssi/esphome-atorch-dl24) — C++ ESPHome component (framing, checksum, report layout, command codes)
* [NiceLabs/atorch-console](https://github.com/NiceLabs/atorch-console) — the protocol write-up upstream is based on
* [flaviutamas reversing notes](https://flaviutamas.com/2022/dl24m-reversing) — the DL24M button mapping

---

## 1. Transport

The load advertises as `DL24M_BLE` and exposes one vendor service:

| UUID | direction | role |
|---|---|---|
| `0000ffe0-…` | – | service |
| `0000ffe1-…` | device → host | 36-byte measurement report, **1 Hz**; also accepts writes |
| `0000ffe2-…` | host → device | command channel (present on DL24/DT24 too) |

No pairing, no bonding, no MTU negotiation needed. Commands work on either
characteristic, but `FFE2` is the documented command channel and is what the
ESPHome component uses; this implementation writes there with an `FFE1`
fallback.

**One connection at a time.** The module accepts a single BLE client, so a
server holding the link blocks any other tool. All commands are serialised
behind one lock for the same reason.

---

## 2. Framing

```
offset 0   1   2      3            4 …                  last
       0xFF 0x55 type device-type  payload              checksum

type 0x01  report   36 bytes   device → host
type 0x02  reply     8 bytes   device → host   (never sent by this firmware)
type 0x11  command  10 bytes   host → device
```

Checksum = `(sum of bytes from offset 2 up to but excluding the checksum) XOR 0x44`.

Command payload is `command (u8)` + `value (u32 big-endian)`.

### Command frames (DC meter, device type `0x02`)

| action | frame |
|---|---|
| `SET` (cursor) | `ff 55 11 02 31 00 00 00 00 00` |
| `OK` (load on/off) | `ff 55 11 02 32 00 00 00 00 01` |
| `+` | `ff 55 11 02 33 00 00 00 00 02` |
| `−` | `ff 55 11 02 34 00 00 00 00 03` |
| backlight 60 s | `ff 55 11 02 21 00 00 00 3c 34` |
| reset W·h | `ff 55 11 02 01 00 00 00 00 52` |

Other commands: `0x02` reset A·h, `0x03` reset runtime, `0x05` reset all,
`0x22` price (1…999999), and the AC/USB variants `0x11`/`0x12` (plus/minus).

> Naming trap: the ESPHome component calls `0x33`/`0x34` `usb_plus`/`usb_minus`.
> On the DL24M they are the main `+`/`−` keys, as the vendor app's decompile
> shows (`51 = jia`, `52 = jian`, `50 = ok`, `49 = set`).

---

## 3. Report

Real idle capture at ~23.6 V (36 bytes):

```
ff 55 01 02  00 00 ec  00 00 00  00 1e 48  00 00 00 87
00 00 00 00  00 00 00 00  00 1d  00 00  00  00  3c  00 00 00 00  ae
```

| offset | field | scale | example |
|---|---|---|---|
| 2 | message type | – | `01` |
| 3 | device type | – | `02` DC meter (`01` AC, `03` USB) |
| 4..6 | voltage | ×0.1 V | `0000ec` → 23.6 V |
| 7..9 | current | ×0.001 A | `000000` → 0 A |
| 10..12 | capacity | ×0.01 Ah | `001e48` → 77.52 Ah |
| 13..16 | energy | ×10 Wh | `87` → 1350 Wh |
| 24..25 | temperature | °C | `001d` → 29 °C |
| 26..27 | runtime hours | h | `0000` |
| 28 | runtime minutes | – | `00` |
| 29 | runtime seconds | – | `00` |
| 30 | backlight | s | `3c` → 60 s |
| 35 | checksum | – | **junk on this firmware** |

Two firmware quirks that matter:

* **The report checksum is invalid.** Identical bodies carry different last
  bytes (`ae`, `80`, `d2`, `ac`, …). Upstream ships `check_crc: false` for the
  DL24M for this reason; this implementation decodes reports and reports
  `checksum_ok: false` rather than rejecting them.
* **The current does not stop when the load stops.** See §5.

Notifications are not guaranteed to carry exactly one frame. A 36-byte report
can arrive split across two notifications, and two replies can arrive glued
together, so a magic-aligned reassembler is required (upstream `assemble()`,
here `FrameAssembler`).

---

## 4. There is no setpoint register

This is the finding the whole control model follows from. **The report
contains no setpoint and no load on/off state**, and the command set has no
"set power/current" command — only four front-panel buttons.

Proof: with the load conducting, pressing `SET` and `+` changes the target on
the LCD, and *not one byte of the report changes*. The only way to learn the
setpoint is to measure the load and infer it.

The DL24M here does **not** have the newer USB-HID protocol (frame
`55 05 <reg> …`, command `0x21` = set setpoint) that some later DL24 variants
use; that revision enumerates as VID `0483`/PID `5750`, which this unit does
not present. BLE is legacy-only, so everything goes through the buttons.

### The front panel model

`SET` cycles an edit cursor through five digits; `+`/`−` add or subtract one
step on the selected digit; `OK` toggles the load.

| step per click | digit |
|---|---|
| 0.1 W | tenths |
| 1 W | ones |
| 10 W | tens |
| 100 W | hundreds |
| 1000 W | thousands |

Measured cycle order on this unit (five `SET` presses return to the start):

```
100 W → 1000 W → 0.1 W → 1 W → 10 W → (100 W)
```

so the order is fixed by the firmware but its *starting position* is not
knowable after a power cycle. `+` carries upward (`95 → 105`); `−` clamps at
zero and does not borrow down from a higher digit — which is why zeroing uses
`−` only (monotone and safe) and placement never relies on borrowing.

---

## 5. Measured quirks

| behaviour | observation |
|---|---|
| power tracking | measured ≈ target; 5 → 5.1, 30 → 30.3, 45 → 45.0, 60 → 60.0, 90 → 90.3, 120 → 120.2, 150 → 147.4 W |
| conduction floor | a 1 W setpoint draws nothing; 5 W conducts. Below ~3 W verification is skipped |
| thousands digit | ~19 A, i.e. ~410 W at 23.6 V — the supply's limit, not the setpoint |
| switch-on | visible on the next 1 Hz frame |
| **switch-off tail** | 100 W → **7.95 W at +1 s**, 6.04 at +3 s, 2.86 at +9 s, 1.89 W at +12 s; still falling |
| on/off at 0 W | not observable (nothing conducts) |

The switch-off tail is the reason a simple "current < X" test is unsafe: a
decaying 8 W tail is indistinguishable from a load genuinely running at 8 W by
level alone. The old script used a blunt `I < 0.25 A`; this implementation
uses the *shape* of the signal where the state is unknown, and a
single post-press sample where it just pressed the button itself.

### Command latency (measured through the API, persistent link)

| operation | time | why |
|---|---|---|
| `status`, redundant `on`/`off` | 3-10 ms | nothing to wait for |
| `on` / `off` | ~1.0 s | press, then one post-press frame (0.2 s guard + ≤1 s) |
| `set` | 5-8 s | placement + one verification blip (on, 3 samples, off) |
| `set … run` | ~5 s | the blip doubles as the switch-on |
| `calibrate` | ~90 s | five probes; one is cut short by the trip |

The 1 Hz report rate is the floor: every command has to be confirmed by a
measurement, so no operation that changes state can be faster than one frame.
An earlier version of this code took 8 s per toggle because it waited for two
four-frame shape classifications each time; one sample after an explicit press
is sufficient and 8× faster.

---

## 6. Control model

State to keep (persisted in `dl24m_state.json`):

* `steps` — measured map `cursor position → W per click`
* `cursor` — current position (tracks every `SET` press)
* `setpoint_w` — current target
* `load` — believed on/off/unknown
* `address` — BLE address, so startup does not depend on a scan

### Zero

`SET, −×12` repeated five times = 65 presses. 12 `−` presses zero every digit
even with no borrowing, and `−` is monotone, so this is safe from any value
and needs no measurement. (The original implementation swept 732 presses.)

### Calibrate (once, ~90 s)

Zero, then for each of the five cursor positions: `+` once, switch the load on,
measure, switch off, undo, `SET`. The measured jump identifies the digit
(`0.1 / 1 / 10 / 100 / 1000`). Two refinements make it work in practice:

* a 0.1 W digit cannot conduct, so a probe that reads ~0 is retried with 10
  clicks (1 W at the tenths digit, 10 W at the ones digit, then divided by the
  click count);
* the thousands-digit probe would draw ~410 W, so a scoped trip at
  `probe_limit_w` (150 W) cuts it on the first frame and the probe is recorded
  as the 1000 W digit.

The map is sanity-checked as a multiset of the five steps; duplicates mean a
lost press and the calibration is rejected rather than saved.

### Place

Move the cursor to the 10 W digit, click whole tens, move to the 1 W digit,
click the remainder. `precision_w` selects the final digit (0.1/1/10).

### Verify, trim, align

A lost press is normal over BLE, and a lost `SET` shifts the whole map by one
position — which is how a "30 W" placement once landed on the 1000 W digit.
Every `set` therefore:

1. blips the load on for 3 frames and compares against the **requested target**
   (not the tracked setpoint, which may legitimately differ after a trim);
2. if off by a few watts, **trims** — clicks the residual away on the 1 W
   digit, then re-bases the tracked setpoint to the target;
3. if still off, **aligns** — zeroes, measures the digit under the cursor and
   rotates the stored map to match (one blip);
4. if still off, fully **calibrates**;
5. if nothing flowed at all at a small target, reports "below the conduction
   floor" instead of recalibrating forever.

### Safety

* `max_w` (default 350 W) clamps every programmed setpoint.
* `trip_w` (default 380 W) is evaluated on **every** telemetry frame; a trip
  presses `OK` immediately and blocks further `OK` presses for the duration so
  the emergency stop cannot be toggled back on.
* Verification and probe blips use a **scoped** trip of `3 × target` (min
  25 W), so a mis-placed setpoint is cut on the first frame.
* The server switches the load off on shutdown and supports a deadman timer.
* Zeroing never increases power.
* `OK` is only pressed after observing current flow (or lack of it) on a
  sample composed *after* the previous press, because `OK` is a toggle.

---

## 7. Test vectors

```python
from atorch_dl24.protocol import encode_command, Button, decode_report

encode_command(Button.SET) == bytes.fromhex("ff551102310000000000")
encode_command(Button.OK)  == bytes.fromhex("ff551102320000000001")
encode_command(0x21, 60)   == bytes.fromhex("ff551102210000003c34")

r = decode_report(bytes.fromhex(
    "ff5501020000ec000000001e480000008700000000000000001d000000003c00000000ae"))
r.voltage, r.current, r.capacity_ah, r.energy_wh, r.temperature_c
# (23.6, 0.0, 77.52, 1350.0, 29.0)
```

More vectors (DC and USB reports from the upstream docs, reply frames,
fragmented/merged notifications) live in `tests/test_protocol.py`.

---

## 8. Related hardware

The same legacy protocol covers DL24, DL24P, DT24, DT24PW, J7-C, J7-H, AT24,
UD18, T18 and others; AC and USB variants send device type `0x01`/`0x03` and
share most of the layout. The DL24M is unusual in two ways: its report
checksum is junk, and it never sends reply frames.
