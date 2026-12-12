import unittest

from atorch_dl24.protocol import (
    Button,
    FrameAssembler,
    checksum,
    decode_report,
    decode_reply,
    encode_command,
)


# Real captures, DL24M firmware 2.1 (the report checksum is junk on this model)
DL24M_IDLE = bytes.fromhex(
    "ff5501020000ec000000001e480000008700000000000000001d000000003c00000000ae"
)
# DC meter sample from the esphome-atorch-dl24 documentation
DL24_DC = bytes.fromhex(
    "ff55010200011a00003c0004d40000002000006400000000002600590d363c00000000f0"
)
# USB meter sample from the esphome-atorch-dl24 documentation
USB_SAMPLE = bytes.fromhex(
    "ff5501030001f3000000000638000003110007000a000000122e333c000000000000004e"
)


class EncodeTests(unittest.TestCase):
    def test_button_frames_match_the_captured_app(self):
        self.assertEqual(encode_command(Button.SET), bytes.fromhex("ff551102310000000000"))
        self.assertEqual(encode_command(Button.OK), bytes.fromhex("ff551102320000000001"))
        self.assertEqual(encode_command(Button.UP), bytes.fromhex("ff551102330000000002"))
        self.assertEqual(encode_command(Button.DOWN), bytes.fromhex("ff551102340000000003"))

    def test_checksum_algorithm(self):
        # sample from docs/protocol-design.md (device type 0x03)
        packet = bytes.fromhex("ff551103310000000001")
        self.assertEqual(checksum(packet[:-1]), packet[-1])

    def test_backlight_frame(self):
        # capture from the real device
        self.assertEqual(encode_command(0x21, 60), bytes.fromhex("ff551102210000003c34"))

    def test_value_is_big_endian(self):
        frame = encode_command(0x21, 60)
        self.assertEqual(frame[5:9], b"\x00\x00\x00\x3c")
        self.assertEqual(frame[9], checksum(frame[:-1]))

    def test_value_out_of_range(self):
        with self.assertRaises(ValueError):
            encode_command(0x21, 1 << 32)


class DecodeTests(unittest.TestCase):
    def test_idle_dl24m(self):
        report = decode_report(DL24M_IDLE)
        self.assertEqual(report.device_type, 2)
        self.assertAlmostEqual(report.voltage, 23.6)
        self.assertAlmostEqual(report.current, 0.0)
        self.assertAlmostEqual(report.capacity_ah, 77.52)
        self.assertAlmostEqual(report.energy_wh, 1350.0)
        self.assertAlmostEqual(report.temperature_c, 29.0)
        self.assertEqual(report.runtime_s, 0)
        self.assertEqual(report.backlight_s, 60)
        # the DL24M never computes a valid report checksum
        self.assertFalse(report.checksum_ok)

    def test_dc_meter_sample(self):
        report = decode_report(DL24_DC)
        self.assertAlmostEqual(report.voltage, 28.2)
        self.assertAlmostEqual(report.current, 0.06)
        self.assertAlmostEqual(report.power, 1.692)
        self.assertAlmostEqual(report.capacity_ah, 12.36)
        self.assertAlmostEqual(report.energy_wh, 320.0)
        self.assertAlmostEqual(report.temperature_c, 38.0)
        self.assertEqual(report.runtime_s, 89 * 3600 + 13 * 60 + 54)
        self.assertEqual(report.backlight_s, 60)

    def test_usb_meter_sample(self):
        report = decode_report(USB_SAMPLE)
        self.assertEqual(report.device_type, 3)
        self.assertAlmostEqual(report.voltage, 4.99)
        self.assertAlmostEqual(report.capacity_ah, 1.592)
        self.assertAlmostEqual(report.energy_wh, 7.85)
        self.assertEqual(report.runtime_s, 18 * 3600 + 46 * 60 + 51)

    def test_rejects_wrong_length(self):
        with self.assertRaises(ValueError):
            decode_report(DL24M_IDLE[:20])
        with self.assertRaises(ValueError):
            decode_report(b"\x00" * 36)

    def test_reply(self):
        reply = decode_reply(bytes.fromhex("ff55020101000040"))
        self.assertEqual(reply.status, "ok")
        self.assertEqual(decode_reply(bytes.fromhex("ff55020103000042")).status, "unsupported")


class AssemblerTests(unittest.TestCase):
    def test_whole_frames(self):
        asm = FrameAssembler()
        self.assertEqual(list(asm.feed(DL24M_IDLE)), [DL24M_IDLE])

    def test_split_frame(self):
        asm = FrameAssembler()
        out = list(asm.feed(DL24M_IDLE[:10]))
        out += list(asm.feed(DL24M_IDLE[10:]))
        self.assertEqual(out, [DL24M_IDLE])

    def test_byte_by_byte(self):
        asm = FrameAssembler()
        out = []
        for byte in DL24M_IDLE:
            out += list(asm.feed(bytes([byte])))
        self.assertEqual(out, [DL24M_IDLE])

    def test_glued_frames(self):
        asm = FrameAssembler()
        self.assertEqual(list(asm.feed(DL24M_IDLE + DL24_DC)), [DL24M_IDLE, DL24_DC])

    def test_garbage_prefix_is_dropped(self):
        asm = FrameAssembler()
        self.assertEqual(list(asm.feed(b"\x01\x02\xff" + DL24M_IDLE)), [DL24M_IDLE])
        self.assertEqual(asm.dropped_bytes, 3)

    def test_unknown_message_type_resyncs(self):
        asm = FrameAssembler()
        self.assertEqual(list(asm.feed(b"\xff\x55\x99\x00" + DL24M_IDLE)), [DL24M_IDLE])


if __name__ == "__main__":
    unittest.main()
