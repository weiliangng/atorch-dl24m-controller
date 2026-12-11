"""
dl24m.py - BLE control for the ATORCH DL24M electronic load.

The DL24M's BLE interface has no direct setpoint writes and no command ACKs.
It exposes only button emulation (SET/OK/UP/DOWN) plus a 1 Hz telemetry stream.
This module closes the loop: every action is *inferred and verified from the
telemetry state*.

  on()/off()          - inferred from whether current is flowing (0x32 toggles)
  set_current(x)      - floors the setpoint, turns ON, then UP/DOWN-servos the
                        measured current to the target (works in CC mode)
  set_power(x)        - same servo on measured power V*I (works in CC or CP)
  reset_counters()    - clears Ah/Wh/timer accumulators
  state               - V, I, P, temp, runtime from the 1 Hz stream

Safety rails (set via constructor):
  max_w_cont=300      - hard cap; servo target is clamped below this
  max_temp_c=65       - emergency off if exceeded
  v_min=8             - emergency off if input collapses while loaded

Protocol (verified live + NiceLabs/syssi/improwis docs):
  telemetry : FF 55 01 02 ... (36 bytes, 1 Hz; DL24M sends garbage checksum -
              never validate it)
  command   : FF 55 11 02 <cmd> <4 param bytes> <checksum>  (10 bytes)
              checksum = (sum bytes 2..8 & 0xFF) ^ 0x44
  cmds      : 0x31 SET  0x32 OK/START(toggle)  0x33 UP  0x34 DOWN
              0x05 reset all counters
  the device never replies; verification is via telemetry only

Usage:
  python dl24m.py state
  python dl24m.py on | off
  python dl24m.py set 2.5A        # servo current to 2.5 A
  python dl24m.py set 50W         # servo power to 50 W
  python dl24m.py monitor 30      # log telemetry for 30 s
  python dl24m.py reset
"""

import asyncio
import time

from bleak import BleakClient

ADDRESS = "11:A1:E9:A4:8D:DE"
CHAR = "0000ffe1-0000-1000-8000-00805f9b34fb"

CMD_SET, CMD_OK, CMD_UP, CMD_DOWN, CMD_RESET = 0x31, 0x32, 0x33, 0x34, 0x05

ON_THRESHOLD_A = 0.005          # >5 mA flowing -> load considered ON


def atorch_frame(cmd: int) -> bytes:
    f = bytearray([0xFF, 0x55, 0x11, 0x02, cmd & 0xFF, 0, 0, 0, 0])
    f.append((sum(f[2:9]) & 0xFF) ^ 0x44)
    return bytes(f)


class DL24M:
    def __init__(self, max_w_cont=300.0, max_w_peak=400.0, max_temp_c=65.0,
                 v_min=8.0, verbose=True):
        self.max_w_cont = max_w_cont
        self.max_w_peak = max_w_peak
        self.max_temp_c = max_temp_c
        self.v_min = v_min
        self.verbose = verbose
        self.client = None
        # latest telemetry (all None until first frame)
        self.V = self.I = self.temp = self.runtime = None
        self.Ah = self.Wh = None
        self._frame_evt = asyncio.Event()
        self._last_frame_t = 0.0
        self.frames = 0

    # ---------- plumbing ----------

    def _log(self, msg):
        if self.verbose:
            print(msg, flush=True)

    def _on_notify(self, _h, data: bytearray):
        if len(data) < 26 or data[0:2] != b"\xff\x55" or data[2] != 0x01:
            return
        if data[3] != 2:            # not a DC-meter frame
            return
        self.V = ((data[4] << 16) | (data[5] << 8) | data[6]) / 10.0
        self.I = ((data[7] << 16) | (data[8] << 8) | data[9]) / 1000.0
        self.Ah = ((data[10] << 16) | (data[11] << 8) | data[12]) / 100.0
        self.Wh = ((data[13] << 24) | (data[14] << 16) | (data[15] << 8)
                   | data[16]) / 100.0
        self.temp = (data[24] << 8) | data[25]
        self.runtime = (data[26] << 24) | (data[27] << 16) | (data[28] << 8) | data[29]
        self.frames += 1
        self._last_frame_t = time.monotonic()
        self._frame_evt.set()

    async def connect(self, timeout=15.0):
        self.client = BleakClient(ADDRESS, timeout=timeout)
        await self.client.connect()
        await self.client.start_notify(CHAR, self._on_notify)
        await self.wait_frame(10.0)     # first telemetry
        self._log(f"connected. V={self.V} I={self.I} temp={self.temp}C "
                  f"({self.frames} frames)")
        return self

    async def disconnect(self):
        if self.client and self.client.is_connected:
            try:
                await self.client.stop_notify(CHAR)
                await self.client.disconnect()
            except Exception:
                pass

    async def wait_frame(self, timeout=3.0):
        """Wait for the next telemetry frame."""
        self._frame_evt.clear()
        try:
            await asyncio.wait_for(self._frame_evt.wait(), timeout)
        except asyncio.TimeoutError:
            raise TimeoutError("no telemetry frame received")

    @property
    def P(self):
        return (self.V or 0.0) * (self.I or 0.0)

    @property
    def is_on(self):
        return (self.I or 0.0) > ON_THRESHOLD_A

    # ---------- raw actions ----------

    async def _send(self, cmd, n=1, delay=0.015):
        for _ in range(n):
            await self.client.write_gatt_char(CHAR, atorch_frame(cmd),
                                              response=False)
            if delay:
                await asyncio.sleep(delay)

    def _check_safety(self):
        if self.temp is not None and self.temp > self.max_temp_c:
            raise RuntimeError(f"OVERTEMP {self.temp}C (limit {self.max_temp_c}C)")
        if self.P > self.max_w_peak:
            raise RuntimeError(f"OVERPOWER {self.P:.0f}W (limit {self.max_w_peak}W)")
        if self.is_on and self.V is not None and self.V < self.v_min:
            raise RuntimeError(f"INPUT COLLAPSE {self.V}V (limit {self.v_min}V)")

    # ---------- state-inferred actions ----------

    async def on(self, verify=True):
        """Turn the load ON (no-op if telemetry shows it already drawing)."""
        await self.wait_frame()
        if self.is_on:
            self._log("on(): already ON (I=%.3fA) - nothing sent" % self.I)
            return
        self._log("on(): telemetry shows OFF -> sending START toggle")
        await self._send(CMD_OK)
        if verify:
            await asyncio.sleep(1.4)
            await self.wait_frame()
            if self.is_on:
                self._log(f"on(): verified ON, I={self.I:.3f}A")
            else:
                self._log("on(): WARNING no current after toggle "
                          "(setpoint may be 0 / Vcut tripped / screen in menu)")

    async def off(self, verify=True):
        """Turn the load OFF (no-op if telemetry shows no current)."""
        await self.wait_frame()
        if not self.is_on:
            self._log("off(): already OFF (I=%.3fA) - nothing sent" % self.I)
            return
        self._log("off(): telemetry shows ON -> sending START toggle")
        await self._send(CMD_OK)
        if verify:
            # after a cut the reported current decays over several frames
            # (6.6A -> 0.4 -> 0.09 -> 0.035 -> 0 measured live); only warn if
            # it is STILL flowing after ~10s
            for _ in range(8):
                await asyncio.sleep(1.2)
                await self.wait_frame()
                if not self.is_on:
                    self._log("off(): verified OFF")
                    return
            self._log("off(): WARNING still drawing %.3fA after 8 frames" % self.I)

    async def reset_counters(self):
        await self._send(CMD_RESET)
        self._log("counters reset sent")

    # ---------- servo ----------

    async def _floor_setpoint(self):
        """Mash DOWN many times so the setpoint sits at its minimum.
        Only safe/meaningful with the load OFF (or it just dips the draw)."""
        self._log("flooring setpoint (200x DOWN)...")
        await self._send(CMD_DOWN, 200, delay=0.012)

    async def _servo(self, target, measure, tol, max_iter=40, label=""):
        """Closed-loop: pulse UP/DOWN until measure() ~= target."""
        step = None                       # value change per button press
        stall = 0
        for it in range(max_iter):
            await self.wait_frame()
            self._check_safety()
            cur = measure()
            err = target - cur
            # effective tolerance: never tighter than the setpoint resolution
            etol = tol if step is None else max(tol, 0.6 * step)
            if abs(err) <= etol:
                self._log(f"servo[{label}]: reached {cur:.3f} "
                          f"(target {target}) in {it} iterations")
                return cur
            if step is None:
                # learn the per-press step with a probe burst
                probe = 20
                await self._send(CMD_UP, probe)
                await asyncio.sleep(1.4)
                await self.wait_frame()
                delta = measure() - cur
                if delta <= 0:
                    stall += 1
                    if stall >= 2:
                        await self.off()
                        raise RuntimeError(
                            "servo: UP presses do nothing - is the screen on "
                            "the set-current field? (aborting, load OFF)")
                    continue
                step = delta / probe
                self._log(f"servo[{label}]: learned step ~{step:.4f}/press")
                err = target - measure()
            k = max(-300, min(300, round(err / step)))
            if k == 0:
                k = 1 if err > 0 else -1
            await self._send(CMD_UP if k > 0 else CMD_DOWN, abs(k))
            self._log(f"servo[{label}]: {cur:.3f} -> target {target}, "
                      f"sending {'UP' if k > 0 else 'DOWN'} x{abs(k)}")
        await self.off()
        raise RuntimeError(f"servo[{label}]: did not converge, load OFF")

    async def set_current(self, target, tol=0.02):
        """Servo the load to a constant current. Target is clamped by safety
        limits. Turns the load ON as needed; leaves it running."""
        if self.V:
            w = self.V * target
            if w > self.max_w_cont:
                target = self.max_w_cont / self.V
                self._log(f"set_current: clamped to {target:.3f}A "
                          f"({self.max_w_cont}W limit)")
        await self.wait_frame()
        if not self.is_on:
            await self._floor_setpoint()
            await self.on()
        return await self._servo(target, lambda: self.I, tol, label="I")

    async def set_power(self, target, tol=None):
        """Servo the load to constant power (works in CC or CP mode: we close
        the loop externally on V*I)."""
        if target > self.max_w_cont:
            target = self.max_w_cont
            self._log(f"set_power: clamped to {target}W (continuous limit)")
        tol = tol or max(1.0, target * 0.02)
        await self.wait_frame()
        if not self.is_on:
            await self._floor_setpoint()
            await self.on()
        return await self._servo(target, lambda: self.P, tol, label="P")

    async def emergency_off(self):
        try:
            await self._send(CMD_DOWN, 100)
            await self._send(CMD_OK)
        except Exception:
            pass


# ---------- CLI ----------

async def _cli(args):
    load = DL24M()
    try:
        await load.connect()
        if not args or args[0] == "state":
            print(f"V={load.V}V I={load.I}A P={load.P:.2f}W temp={load.temp}C "
                  f"Ah={load.Ah} Wh={load.Wh} on={load.is_on}")
        elif args[0] == "on":
            await load.on()
        elif args[0] == "off":
            await load.off()
        elif args[0] == "reset":
            await load.reset_counters()
        elif args[0] == "monitor":
            secs = float(args[1]) if len(args) > 1 else 30
            t_end = time.monotonic() + secs
            print(f"monitoring for {secs}s... (t, V, I, P, temp)")
            while time.monotonic() < t_end:
                await load.wait_frame()
                print(f"{time.strftime('%H:%M:%S')}  {load.V:7.1f}V  "
                      f"{load.I:7.3f}A  {load.P:7.2f}W  {load.temp}C")
        elif args[0] == "set":
            val = args[1]
            try:
                target = float(val[:-1])
            except ValueError:
                raise SystemExit(f"bad value: {val} (e.g. 2.5A or 50W)")
            if val[-1].upper() == "A":
                await load.set_current(target)
            elif val[-1].upper() == "W":
                await load.set_power(target)
            else:
                raise SystemExit(f"bad unit: {val} (use A or W)")
            print(f"settled: V={load.V} I={load.I} P={load.P:.2f}W")
        elif args[0] == "offhard":
            await load.emergency_off()
        else:
            raise SystemExit(__doc__)
    finally:
        try:
            await load.wait_frame(1.0)
            load._check_safety()
        except RuntimeError as e:
            print(f"SAFETY: {e} - forcing load off")
            await load.emergency_off()
        except TimeoutError:
            pass
        await load.disconnect()


if __name__ == "__main__":
    import sys
    asyncio.run(_cli(sys.argv[1:]))
