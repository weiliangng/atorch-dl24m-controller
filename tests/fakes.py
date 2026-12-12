"""Simulated DL24M front panel + link, shared by the tests.

It reproduces the only interface the real device offers: four buttons, a
five-position cursor, and 1 Hz reports that carry measurements but no
setpoint and no load state.
"""

from atorch_dl24.protocol import Button, Report

SET, OK, UP, DOWN = int(Button.SET), int(Button.OK), int(Button.UP), int(Button.DOWN)


class FakeLoad:
    def __init__(self, steps=None, setpoint=0.0, on=False):
        # deliberately not in digit order, so calibration must measure
        self.steps = dict(steps or {0: 10.0, 1: 100.0, 2: 1000.0, 3: 0.1, 4: 1.0})
        self.cursor = 0
        self.setpoint = setpoint
        self.on = on
        self.voltage = 23.6
        self.noise = 0.0
        self.presses = 0
        self.history = []
        self.drop_up = 0  # number of UP presses to swallow
        self.drop_down = 0  # number of DOWN presses to swallow

    def press(self, button):
        self.presses += 1
        self.history.append(button)
        key = int(button)
        if key == SET:
            self.cursor = (self.cursor + 1) % 5
        elif key == UP:
            if self.drop_up:
                self.drop_up -= 1
                return
            self.setpoint = round(min(self.setpoint + self.steps[self.cursor], 9999.9), 1)
        elif key == DOWN:
            if self.drop_down:
                self.drop_down -= 1
                return
            self.setpoint = round(max(self.setpoint - self.steps[self.cursor], 0.0), 1)
        elif key == OK:
            self.on = not self.on

    def report(self) -> Report:
        power = max(self.setpoint + self.noise, 0.0) if self.on else 0.0
        return Report(
            device_type=2,
            voltage=self.voltage,
            current=power / self.voltage,
            power=power,
            capacity_ah=0.0,
            energy_wh=0.0,
            temperature_c=25.0,
            runtime_s=0,
            backlight_s=60,
            seconds=0,
            checksum_ok=False,
            raw=b"",
        )


class FakeLink:
    def __init__(self, fake: FakeLoad):
        self.fake = fake
        self.connected = True
        self.address = "FA:KE:00:00:00:01"
        self.last_report = None
        self.report_count = 0
        self.reply_count = 0
        self.command_char = "fake"
        self._callbacks = []

    def on_report(self, callback):
        self._callbacks.append(callback)

    def on_reply(self, callback):  # pragma: no cover - unused
        pass

    def _emit(self):
        report = self.fake.report()
        self.last_report = report
        self.report_count += 1
        for callback in self._callbacks:
            callback(report)

    async def press(self, button, count=1, gap=0.0, response=True):
        for _ in range(count):
            self.fake.press(button)
            self._emit()

    async def write_command(self, command, value=0, response=True):
        self.fake.history.append(("cmd", command, value))

    async def wait_reports(self, count=1, timeout=5.0):
        for _ in range(count):
            self._emit()
        return self.last_report

    @property
    def report_age(self):
        return 0.0

    def stats(self):
        return {"fake": True}

    async def connect(self):
        self.connected = True

    async def disconnect(self):
        self.connected = False
