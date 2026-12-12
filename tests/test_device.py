"""Control-logic tests against a simulated DL24M front panel (see fakes.py)."""

import asyncio
import tempfile
import unittest
from pathlib import Path

from atorch_dl24.device import Config, DL24M, DeviceError, State, _nearest_step
from atorch_dl24.protocol import Button, Report

from fakes import FakeLink, FakeLoad

SET, OK, UP, DOWN = int(Button.SET), int(Button.OK), int(Button.UP), int(Button.DOWN)


class DeviceTestCase(unittest.IsolatedAsyncioTestCase):
    def make(self, **cfg):
        self.tmp = tempfile.TemporaryDirectory()
        self.addCleanup(self.tmp.cleanup)
        self.fake = FakeLoad(**{k: v for k, v in cfg.items() if k in ("steps", "setpoint", "on")})
        config = Config(state_path=Path(self.tmp.name) / "state.json", save_state=True)
        # no real pacing needed against the simulator
        config.press_gap = 0.0
        config.cursor_gap = 0.0
        config.burst_settle = 0.0
        config.fresh_delay = 0.0
        for key, value in cfg.items():
            if key in ("steps", "setpoint", "on"):
                continue
            setattr(config, key, value)
        self.link = FakeLink(self.fake)
        self.dev = DL24M(config, link=self.link)
        return self.dev


class CalibrationTests(DeviceTestCase):
    async def test_calibration_learns_a_permuted_cursor_cycle(self):
        dev = self.make(trip_w=1200, probe_limit_w=150)
        result = await dev.calibrate()
        self.assertTrue(result["ok"])
        self.assertEqual(dev.state.steps, self.fake.steps)
        self.assertEqual(self.fake.setpoint, 0.0)
        # the 1000 W digit is deliberately cut short by the scoped probe trip
        self.assertEqual(dev.trip_count, 1)
        self.assertTrue(result["probes"][2]["aborted"])

    async def test_calibration_uses_65_presses_for_zeroing(self):
        dev = self.make(trip_w=1200)
        await dev.calibrate()
        # zero sweep alone is 5 * (1 SET + 12 DOWN); calibration adds 5 probes
        self.assertGreaterEqual(self.fake.history.count(DOWN), 60)


class PlacementTests(DeviceTestCase):
    async def calibrated(self, **cfg):
        dev = self.make(trip_w=1200, **cfg)
        await dev.calibrate()
        return dev

    async def test_place_exact_watts(self):
        dev = await self.calibrated()
        placed = await dev.set_watts(60)
        self.assertEqual(placed["setpoint_w"], 60.0)
        self.assertEqual(self.fake.setpoint, 60.0)
        self.assertEqual(placed["measurement"]["measured_w"], 60.0)
        self.assertTrue(placed["measurement"]["match"])
        self.assertFalse(self.fake.on)  # verify blip ends with the load off

    async def test_place_with_tenth_watt_precision(self):
        dev = await self.calibrated()
        placed = await dev.set_watts(200.5, precision_w=0.1)
        self.assertEqual(placed["setpoint_w"], 200.5)
        self.assertEqual(self.fake.setpoint, 200.5)

    async def test_setpoint_is_clamped_to_max(self):
        dev = await self.calibrated(max_w=120)
        placed = await dev.set_watts(999)
        self.assertEqual(placed["setpoint_w"], 120.0)
        self.assertEqual(self.fake.setpoint, 120.0)

    async def test_large_move_up_and_down(self):
        dev = await self.calibrated()
        await dev.set_watts(300, verify=False)
        self.assertEqual(self.fake.setpoint, 300.0)
        await dev.set_watts(25, verify=False)
        self.assertEqual(self.fake.setpoint, 25.0)
        await dev.set_watts(0, verify=False)
        self.assertEqual(self.fake.setpoint, 0.0)

    async def test_run_leaves_the_load_conducting(self):
        dev = await self.calibrated()
        await dev.set_watts(30, run=True)
        self.assertTrue(self.fake.on)
        self.assertTrue(dev.conducting)
        await dev.load_off()
        self.assertFalse(self.fake.on)
        self.assertFalse(dev.conducting)

    async def test_measurement_offset_still_matches(self):
        dev = await self.calibrated(verify_frames=2)
        self.fake.noise = 1.5
        placed = await dev.set_watts(100)
        self.assertAlmostEqual(placed["measurement"]["measured_w"], 101.5)
        self.assertTrue(placed["measurement"]["match"])

    async def test_split_placement_is_monotone(self):
        dev = await self.calibrated()
        await dev.set_watts(180, verify=False)
        self.assertEqual(self.fake.setpoint, 180.0)
        await dev.set_watts(181, verify=False)
        self.assertEqual(self.fake.setpoint, 181.0)


class RecoveryTests(DeviceTestCase):
    async def test_resync_detects_a_lost_setpoint(self):
        dev = self.make(trip_w=1200)
        await dev.calibrate()
        await dev.set_watts(60, verify=False)
        self.fake.setpoint = 0.0  # e.g. the load was power cycled
        result = await dev.resync()
        self.assertFalse(result["ok"])
        self.assertEqual(result["measurement"]["measured_w"], 0.0)

    async def test_set_watts_recovers_from_a_lost_setpoint(self):
        dev = self.make(trip_w=1200)
        await dev.calibrate()
        await dev.set_watts(60, verify=False)
        self.fake.setpoint = 0.0
        placed = await dev.set_watts(60)
        self.assertTrue(placed.get("aligned") or placed.get("calibrated"))
        self.assertEqual(self.fake.setpoint, 60.0)
        self.assertTrue(placed["measurement"]["match"])

    async def test_dropped_press_is_detected_and_fixed(self):
        dev = self.make(trip_w=1200)
        await dev.calibrate()
        await dev.set_watts(60, verify=False)
        # the next 4 UP presses vanish on the wire
        self.fake.drop_up = 4
        await dev.set_watts(100, verify=False)
        self.assertEqual(self.fake.setpoint, 60.0)  # nothing landed
        placed = await dev.set_watts(100)
        self.assertEqual(self.fake.setpoint, 100.0)
        self.assertTrue(placed["measurement"]["match"])

    async def test_trim_rebases_the_tracked_setpoint(self):
        dev = self.make(trip_w=1200)
        await dev.calibrate()
        await dev.set_watts(60, verify=False)
        self.assertEqual(self.fake.setpoint, 60.0)
        # one DOWN click vanishes on the wire: the device lands 10 W high
        self.fake.drop_down = 1
        placed = await dev.set_watts(30)
        self.assertEqual(self.fake.setpoint, 30.0)
        self.assertEqual(dev.state.setpoint_w, 30.0)  # tracking follows the target
        self.assertTrue(placed["measurement"]["match"])
        self.assertIn("trimmed", placed)

    async def test_state_survives_a_restart(self):
        dev = self.make(trip_w=1200)
        await dev.calibrate()
        await dev.set_watts(45, verify=False)
        again = DL24M(dev.cfg, link=FakeLink(self.fake))
        self.assertEqual(again.state.setpoint_w, 45.0)
        self.assertEqual(again.state.steps, self.fake.steps)


class SafetyTests(DeviceTestCase):
    async def test_over_power_trip_switches_the_load_off(self):
        dev = self.make(trip_w=5.0)
        dev.state.steps = self.fake.steps
        dev.state.cursor = 4
        dev.state.setpoint_w = 10.0
        self.fake.setpoint = 10.0
        self.fake.on = True
        await dev.wait(1)
        self.assertTrue(self.fake.on)  # report itself raised the trip
        await asyncio.sleep(0.05)
        self.assertFalse(self.fake.on)
        self.assertEqual(dev.trip_count, 1)
        self.assertEqual(dev.last_trip["power_w"], 10.0)

    async def test_ensure_idle_presses_ok_only_while_conducting(self):
        dev = self.make(trip_w=1200)
        dev.state.steps = self.fake.steps
        dev.state.setpoint_w = 50.0
        self.fake.setpoint = 50.0
        self.fake.on = True
        await dev.ensure_idle()
        self.assertFalse(self.fake.on)
        presses = self.fake.presses
        await dev.ensure_idle()
        self.assertEqual(self.fake.presses, presses)  # no blind toggling

    async def test_load_on_at_zero_setpoint_is_refused(self):
        dev = self.make(trip_w=1200)
        with self.assertRaises(DeviceError):
            await dev.load_on()

    async def test_status_shape(self):
        dev = self.make(trip_w=1200)
        await dev.wait(1)
        status = dev.status()
        for key in ("connected", "load", "setpoint_w", "telemetry", "link"):
            self.assertIn(key, status)
        self.assertEqual(status["telemetry"]["voltage_v"], 23.6)


class HelperTests(unittest.TestCase):
    def test_nearest_step(self):
        self.assertEqual(_nearest_step(0.0), 0.1)
        self.assertEqual(_nearest_step(1.2), 1.0)
        self.assertEqual(_nearest_step(11.2), 10.0)
        self.assertEqual(_nearest_step(109.6), 100.0)
        self.assertEqual(_nearest_step(60.0), 100.0)  # 60 W is closer to 100 than 10 on a log scale

    def test_state_roundtrip(self):
        state = State(steps={0: 0.1, 1: 1.0, 2: 10.0, 3: 100.0, 4: 1000.0}, cursor=2, setpoint_w=12.3)
        again = State.from_dict(state.as_dict())
        self.assertEqual(again.steps, state.steps)
        self.assertEqual(again.cursor, 2)
        self.assertEqual(again.setpoint_w, 12.3)


if __name__ == "__main__":
    unittest.main()
