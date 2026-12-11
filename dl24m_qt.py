"""
dl24m_qt.py - PySide6 + pyqtgraph GUI for the ATORCH DL24M electronic load.

Upgrade of dl24m_gui.py (Tkinter): same core (dl24m_ui.py), same safety
nets, but with real-time rolling plots (power + setpoint, current, voltage),
a docked layout, and a cleaner thread bridge (asyncio loop in a daemon
thread; the Qt main thread only ever reads shared state on a timer - no
cross-thread widget calls).

Run:            python dl24m_qt.py
Automated test: python dl24m_qt.py --selftest
"""

import asyncio
import queue
import sys
import threading
import time
from collections import deque

import pyqtgraph as pg
from PySide6.QtCore import QTimer
from PySide6.QtWidgets import (QApplication, QCheckBox, QComboBox, QGridLayout,
                               QGroupBox, QHBoxLayout, QLabel, QLineEdit,
                               QMainWindow, QPlainTextEdit, QPushButton,
                               QSpinBox, QVBoxLayout, QWidget)

import dl24m_ui as core

pg.setConfigOptions(antialias=True, background="w", foreground="k")

PLOT_WINDOW_S = 180.0          # rolling window shown in the plots


class LogQueue:
    """Captures print() output (any thread) for the GUI log pane."""
    def __init__(self):
        self.q = queue.Queue()
        self._orig = None

    def write(self, s):
        if s and s.strip():
            self.q.put(s.rstrip("\n"))
        if self._orig:
            try:
                self._orig.write(s)
            except Exception:
                pass

    def flush(self):
        if self._orig:
            try:
                self._orig.flush()
            except Exception:
                pass


class MainWindow(QMainWindow):
    def __init__(self, selftest=False):
        super().__init__()
        self.setWindowTitle("DL24M Load Control")
        self.resize(1150, 760)

        self.ui = core.DL24UI()
        self.loop = None
        self.connected = False
        self._cmd_running = False
        self._close_requested = False
        self._force_close_at = None
        self._csv_file = None
        self._csv_rows = 0
        self._csv_last_frame = -1
        self._last_frame_seen = -1

        # rolling plot data
        self.t0 = time.monotonic()
        self.t = deque(maxlen=600)
        self.v = deque(maxlen=600)
        self.i = deque(maxlen=600)
        self.p = deque(maxlen=600)

        self._log = LogQueue()
        self._log._orig = sys.stdout
        sys.stdout = self._log

        self._build()

        # asyncio loop in a daemon thread; created synchronously so submit()
        # can never race the thread start
        self.loop = asyncio.new_event_loop()
        asyncio.set_event_loop(self.loop)
        threading.Thread(target=self._run_loop, daemon=True,
                         args=(self.loop,)).start()

        # single UI timer: widgets are ONLY touched here (main thread)
        self.timer = QTimer(self)
        self.timer.timeout.connect(self._poll)
        self.timer.start(100)

        if selftest:
            self.submit(self._selftest())

    # ---------- asyncio bridge ----------

    @staticmethod
    def _run_loop(loop):
        asyncio.set_event_loop(loop)
        loop.run_forever()

    def submit(self, coro):
        if self.loop:
            asyncio.run_coroutine_threadsafe(coro, self.loop)
        else:
            coro.close()
            self.log("BLE loop not ready - command dropped")

    # ---------- layout ----------

    def _build(self):
        central = QWidget()
        self.setCentralWidget(central)
        root = QHBoxLayout(central)

        # ---- left: controls ----
        left = QVBoxLayout()
        root.addLayout(left, 0)

        conn = QGroupBox("Connection")
        cl = QHBoxLayout(conn)
        self.btn_connect = QPushButton("Connect")
        self.btn_connect.clicked.connect(self.connect)
        self.btn_disc = QPushButton("Disconnect")
        self.btn_disc.clicked.connect(self.disconnect)
        self.btn_disc.setEnabled(False)
        self.lbl_link = QLabel("disconnected")
        cl.addWidget(self.btn_connect)
        cl.addWidget(self.btn_disc)
        cl.addWidget(self.lbl_link, 1)
        left.addWidget(conn)

        live = QGroupBox("Live telemetry")
        gl = QGridLayout(live)
        self.lbl_v, self.lbl_i, self.lbl_p = QLabel("—"), QLabel("—"), QLabel("—")
        self.lbl_t, self.lbl_mode, self.lbl_link2 = QLabel("—"), QLabel("—"), QLabel("—")
        for col, (name, val) in enumerate(
                [("Voltage", self.lbl_v), ("Current", self.lbl_i),
                 ("Power", self.lbl_p), ("Temp", self.lbl_t),
                 ("Mode guess", self.lbl_mode), ("Link", self.lbl_link2)]):
            gl.addWidget(QLabel(name), 0, col)
            val.setStyleSheet("font-weight: bold; font-size: 13pt;")
            gl.addWidget(val, 1, col)
        left.addWidget(live)

        ctl = QGroupBox("Load control")
        cv = QVBoxLayout(ctl)
        row1 = QHBoxLayout()
        self.btn_on = QPushButton("ON")
        self.btn_on.clicked.connect(lambda: self.run_cmd("on"))
        self.btn_off = QPushButton("OFF")
        self.btn_off.clicked.connect(lambda: self.run_cmd("off"))
        row1.addWidget(self.btn_on)
        row1.addWidget(self.btn_off)
        row1.addStretch(1)
        cv.addLayout(row1)

        row2 = QHBoxLayout()
        row2.addWidget(QLabel("Target"))
        self.ent_target = QLineEdit("50.0")
        self.ent_target.setMaximumWidth(70)
        self.cmb_unit = QComboBox()
        self.cmb_unit.addItems(["W", "A"])
        self.btn_goto = QPushButton("GoTo (planner)")
        self.btn_goto.clicked.connect(self._goto_clicked)
        self.btn_set = QPushButton("Servo (set)")
        self.btn_set.clicked.connect(self._servo_clicked)
        for w in (self.ent_target, self.cmb_unit, self.btn_goto, self.btn_set):
            row2.addWidget(w)
        row2.addStretch(1)
        cv.addLayout(row2)

        row3 = QHBoxLayout()
        row3.addWidget(QLabel("Cursor pos"))
        self.spin_pos = QSpinBox()
        self.spin_pos.setRange(0, 4)
        self.spin_pos.setValue(4)
        self.btn_pos = QPushButton("Declare pos")
        self.btn_pos.clicked.connect(
            lambda: self.run_cmd(f"pos {self.spin_pos.value()}"))
        self.btn_home = QPushButton("Home (floor to 0000.0)")
        self.btn_home.clicked.connect(lambda: self.run_cmd("home"))
        for w in (self.spin_pos, self.btn_pos, self.btn_home):
            row3.addWidget(w)
        row3.addStretch(1)
        cv.addLayout(row3)
        left.addWidget(ctl)

        counter = QGroupBox("Counter state (deterministic planner)")
        cv2 = QHBoxLayout(counter)
        self.lbl_counter = QLabel("unknown")
        self.btn_val = QPushButton("Declare val…")
        self.btn_val.clicked.connect(self._val_clicked)
        cv2.addWidget(QLabel("setpoint:"))
        cv2.addWidget(self.lbl_counter, 1)
        cv2.addWidget(self.btn_val)
        left.addWidget(counter)

        csvbox = QGroupBox("Logging")
        csvl = QHBoxLayout(csvbox)
        self.chk_csv = QCheckBox("Log CSV (dl24m_log.csv)")
        self.chk_csv.toggled.connect(self._csv_toggled)
        self.lbl_csv = QLabel("")
        csvl.addWidget(self.chk_csv)
        csvl.addWidget(self.lbl_csv, 1)
        left.addWidget(csvbox)
        left.addStretch(1)

        # ---- right: plots + log ----
        right = QVBoxLayout()
        root.addLayout(right, 1)

        self.plot_p = pg.PlotWidget(title="Power (W) + setpoint")
        self.plot_i = pg.PlotWidget(title="Current (A)")
        self.plot_v = pg.PlotWidget(title="Voltage (V)")
        for w in (self.plot_p, self.plot_i, self.plot_v):
            w.showGrid(x=True, y=True, alpha=0.3)
            w.setMouseEnabled(x=True, y=True)
            right.addWidget(w, 1)
        self.plot_i.setXLink(self.plot_p)
        self.plot_v.setXLink(self.plot_p)
        self.curve_p = self.plot_p.plot(pen=pg.mkPen("#c06000", width=2))
        self.curve_sp = self.plot_p.plot(pen=pg.mkPen("#c06000", width=1,
                                                      style=pg.QtCore.Qt.DashLine))
        self.curve_i = self.plot_i.plot(pen=pg.mkPen("#2060c0", width=2))
        self.curve_v = self.plot_v.plot(pen=pg.mkPen("#209040", width=2))
        self.legend = self.plot_p.addLegend(offset=(10, 10))
        self.legend.addItem(self.curve_p, "power")
        self.legend.addItem(self.curve_sp, "setpoint")

        logbox = QGroupBox("Event log")
        ll = QVBoxLayout(logbox)
        self.txt = QPlainTextEdit()
        self.txt.setReadOnly(True)
        self.txt.setMaximumBlockCount(800)
        self.txt.setFont(pg.QtGui.QFont("Consolas", 9))
        ll.addWidget(self.txt)
        right.addWidget(logbox, 1)

    # ---------- helpers ----------

    def log(self, msg):
        self._log.q.put(str(msg))

    def _goto_clicked(self):
        self.run_cmd(f"goto {self.ent_target.text()}{self.cmb_unit.currentText()}")

    def _servo_clicked(self):
        self.run_cmd(f"set {self.ent_target.text()}{self.cmb_unit.currentText()}")

    def _val_clicked(self):
        self.run_cmd(f"val {self.ent_target.text()}{self.cmb_unit.currentText()}")

    def _csv_toggled(self):
        if self.csv_file():
            return
        try:
            self._csv_file = open("dl24m_log.csv", "a", encoding="utf-8")
            if self._csv_file.tell() == 0:
                self._csv_file.write("time_s,voltage_v,current_a,power_w,temp_c\n")
            self.log("CSV logging started -> dl24m_log.csv")
        except Exception as e:
            self.log(f"CSV open failed: {e}")
            self.chk_csv.setChecked(False)

    def csv_file(self):
        """Returns an open file if logging should be active, else None."""
        if self.chk_csv.isChecked() and self.connected:
            return self._csv_file if self._csv_file else None
        return None

    # ---------- connection / commands ----------

    def connect(self):
        if self._cmd_running or self.connected:
            return
        self._cmd_running = True
        self.btn_connect.setEnabled(False)

        async def _c():
            try:
                await self.ui.connect()
                self.connected = True
                self.t0 = time.monotonic()
                self.log("GUI: connected - running state discovery (sync)...")
                try:
                    await self.ui.discover()
                    self.log("GUI: discovery complete - counter, cursor "
                             "and on/off state all known")
                except Exception as e:
                    self.log(f"GUI: discovery failed ({e}) - use 'Declare "
                             f"pos' + 'Home' manually")
            except Exception as e:
                self.log(f"GUI: connect failed: {e}")
            finally:
                self._cmd_running = False
        self.submit(_c())

    def disconnect(self):
        if not self.connected:
            return
        self.chk_csv.setChecked(False)
        async def _d():
            try:
                await self.ui.disconnect()
            except Exception:
                pass
            self.connected = False
            self.log("GUI: disconnected")
        self.submit(_d())

    def run_cmd(self, line):
        if not self.connected or self._cmd_running:
            self.log(f"GUI: busy/offline, ignoring '{line}'")
            return
        self._cmd_running = True

        async def _w():
            try:
                await self.ui.handle(line)
            except core.TimeoutError as e:
                self.log(f"error: {e}")
            except Exception as e:
                self.log(f"error: {type(e).__name__}: {e}")
            finally:
                self._cmd_running = False
        self.submit(_w())

    # ---------- main-thread poll (all widget updates happen here) ----------

    def _poll(self):
        ui = self.ui
        now = time.monotonic()

        # rolling plot data on new frames
        if ui.frames != self._last_frame_seen and ui.V is not None:
            self._last_frame_seen = ui.frames
            t = now - self.t0
            self.t.append(t)
            self.v.append(ui.V)
            self.i.append(ui.I)
            self.p.append(ui.P)
            while self.t and self.t[0] < t - PLOT_WINDOW_S:
                self.t.popleft()
                self.v.popleft()
                self.i.popleft()
                self.p.popleft()
            self.curve_p.setData(self.t, self.p)
            self.curve_i.setData(self.t, self.i)
            self.curve_v.setData(self.t, self.v)
            sp = (ui.setpoint_tenths / 10.0
                  if ui.setpoint_tenths is not None else None)
            if sp is not None:
                self.curve_sp.setData([self.t[0], self.t[-1] or 1], [sp, sp])
            # CSV
            f = self.csv_file()
            if f:
                f.write(f"{time.time():.2f},{ui.V:.1f},{ui.I:.4f},"
                        f"{ui.P:.3f},{ui.temp}\n")
                f.flush()
                self._csv_rows += 1
                self.lbl_csv.setText(f"{self._csv_rows} rows")

        # labels
        self.lbl_v.setText(f"{ui.V:.1f} V" if ui.V is not None else "—")
        self.lbl_i.setText(f"{ui.I:.3f} A" if ui.I is not None else "—")
        self.lbl_p.setText(f"{ui.P:.1f} W" if ui.V is not None else "—")
        self.lbl_p.setStyleSheet(
            "font-weight: bold; font-size: 13pt;" +
            (" color: #c00000;" if (ui.V and ui.P > core.MAX_W_CONT) else ""))
        self.lbl_t.setText(f"{ui.temp} C" if ui.temp is not None else "—")
        inf = ui.last_inference
        self.lbl_mode.setText(f"{inf.get('mode', '-')} ({inf.get('conf', 0):.2f})")
        if self.connected and ui.last_frame_t:
            rate = ui.frames / max(0.001, now - ui.t_connect)
            age = now - ui.last_frame_t
            self.lbl_link2.setText(f"{rate:.2f} Hz · {age:.1f}s ago · "
                                   f"missed~{ui.missed}")
            self.lbl_link.setText("connected | ON" if ui.is_on else
                                  "connected | OFF")
        elif not self.connected:
            self.lbl_link.setText("disconnected")

        if ui.setpoint_tenths is not None and ui.cursor_pos is not None:
            self.lbl_counter.setText(
                f"{ui.setpoint_tenths/10:.1f} @ cursor pos {ui.cursor_pos}")

        # button states (flags read here, never set by the BLE thread)
        ready = self.connected and not self._cmd_running
        for b in (self.btn_on, self.btn_off, self.btn_goto, self.btn_set,
                  self.btn_home, self.btn_pos, self.btn_val):
            b.setEnabled(ready)
        self.chk_csv.setEnabled(self.connected)
        self.btn_disc.setEnabled(self.connected and not self._cmd_running)
        self.btn_connect.setEnabled(not self.connected and not self._cmd_running)

        # log queue -> pane
        try:
            for _ in range(200):
                line = self._log.q.get_nowait()
                self.txt.appendPlainText(line)
        except queue.Empty:
            pass

        if self._force_close_at and now > self._force_close_at:
            self._force_close_at = None
            self.close()

    # ---------- selftest ----------

    async def _selftest(self):
        await asyncio.sleep(1.5)
        self.log("=== SELFTEST START ===")
        try:
            await self.ui.connect()
            self.connected = True
            self.t0 = time.monotonic()
            # known device state: setpoint 200.0W, cursor pos 1
            await self.ui.handle("pos 1")
            await self.ui.handle("val 200.0W")
            await self.ui.handle("goto 120.0W")
            await self.ui.handle("on 120W")
            self.root_set_csv(True)
            await asyncio.sleep(15)
            self.root_set_csv(False)
            await self.ui.handle("off")
            await self.ui.handle("stats")
        except Exception as e:
            self.log(f"SELFTEST ERROR: {type(e).__name__}: {e}")
        finally:
            try:
                await self.ui.disconnect()
            except Exception:
                pass
            self.connected = False
            self.log("=== SELFTEST DONE ===")
            self.root_close_soon()

    def root_set_csv(self, on):
        def _do():
            self.chk_csv.setChecked(on)
        QTimer.singleShot(0, _do)

    def root_close_soon(self):
        QTimer.singleShot(0, self._schedule_close)

    def _schedule_close(self):
        self._force_close_at = time.monotonic() + 2.0

    # ---------- shutdown ----------

    def closeEvent(self, event):
        if self._close_requested:
            event.accept()
            return
        if self.connected:
            event.ignore()
            self._close_requested = True
            self.log("GUI: cutting load and disconnecting before exit...")
            self.submit(self._shutdown())
            self._force_close_at = time.monotonic() + 4.0
        else:
            event.accept()

    async def _shutdown(self):
        try:
            if self.ui.is_on:
                await self.ui.cmd_off()
        except Exception:
            pass
        try:
            await self.ui.disconnect()
        except Exception:
            pass


def main():
    selftest = "--selftest" in sys.argv
    app = QApplication(sys.argv)
    win = MainWindow(selftest=selftest)
    win.show()
    sys.exit(app.exec())


if __name__ == "__main__":
    main()
