# ATORCH DL24M zero sweep

Single-purpose tool: connects to the ATORCH DL24M electronic load over BLE
and sweeps the set-value counter to zero — no identification, no on/off, no
other logic.

## The sweep

`[M, −×10 acked, −×50 fast] × 12 cycles` = 732 presses.

- The M press cycles through the 5 cursor positions (thousands → hundreds →
  tens → ones → tenths → wrap), so 12 cycles visit every position repeatedly
- Each position receives 10 ACKed `−` presses (guaranteed delivery; zeroes
  its digit 0-9) plus 50 fire-and-forget `−` presses (drop-tolerant overkill)
- DOWN is monotone and idempotent at the clamp, so extra presses are always
  harmless and the counter provably ends at `0000.0`/`0000.1`

Every press is logged individually to console and `dl24m_sweep.log`.

## Run

```bash
pip install bleak
python dl24m.py
```

Set `ADDRESS` at the top of `dl24m.py` to your load's BLE MAC (advertises
as `DL24M_BLE`). Only dependency: bleak. Protocol verified on firmware 2.1.

Not affiliated with ATORCH; protocol details from public reverse-engineering
work (flaviutamas, NiceLabs, syssi, improwis) plus live verification.
