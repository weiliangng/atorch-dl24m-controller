"""ATORCH DL24M electronic load control over BLE.

Quick start::

    import asyncio
    from atorch_dl24 import DL24M, Config

    async def main():
        load = DL24M(Config())          # scans for DL24M_BLE
        await load.connect()            # re-anchors persisted state
        await load.set_watts(60, run=True)
        print(load.status()["telemetry"])
        await load.close()

    asyncio.run(main())

The protocol layer mirrors the ESPHome component by syssi
(https://github.com/syssi/esphome-atorch-dl24): same framing, checksum,
report layout and command codes.
"""

from .device import CalibrationError, Config, DeviceError, DL24M, State
from .link import BleLink, LinkError
from .protocol import (
    Button,
    Command,
    FrameAssembler,
    Report,
    Reply,
    checksum,
    decode_report,
    decode_reply,
    encode_command,
)

__all__ = [
    "BleLink",
    "Button",
    "CalibrationError",
    "Command",
    "Config",
    "DL24M",
    "DeviceError",
    "FrameAssembler",
    "LinkError",
    "Report",
    "Reply",
    "State",
    "checksum",
    "decode_report",
    "decode_reply",
    "encode_command",
]

__version__ = "1.0.0"
