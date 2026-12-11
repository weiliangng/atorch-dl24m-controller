"""
dl24m_gui.py - Tkinter GUI for the ATORCH DL24M over BLE.

Layers on top of dl24m_ui.py (same core class, same safety nets):
  - live 1 Hz telemetry panel (V / I / P / temp / mode inference / link stats)
  - state-inferred ON/OFF with the safe-start watchdog
  - deterministic setpoint placement: pos -> home -> goto (BFS, zero
    overshoot), plus the feedback servo ('set') as fallback
  - CSV logging at 1 Hz
  - event log pane capturing all core output

Run:              python dl24m_gui.py
Automated test:   python dl24m_gui.py --selftest
"""

import asyncio
import threading
import time
import tkinter as tk
from tkinter import ttk

import dl24m_ui as core


class LogQueue:
    """Captures print() output (from any thread) into a queue for the GUI."""
    def __init__(self):
        import queue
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


class App:
    def __init__(self, root: tk.Tk, selftest: bool = False):
        self.root = root
        self.selftest = selftest
        self.ui = core.DL24UI()
        self.loop = None
        self.connected = False
        self.busy = False
        self.csv_file = None
        self.csv_rows = 0
        self._log = LogQueue()
        import sys
        self._log._orig = sys.stdout
        sys.stdout = self._log

        root.title("DL24M Load Control")
        root.protocol("WM_DELETE_WINDOW", self._on_close)
        self._build()
        self._poll()

        self._thread = threading.Thread(target=self._run_loop, daemon=True)
        # create the loop HERE, synchronously, so submit() can never race
        # the thread startup (this race silently dropped the first selftest
        # run - coroutine never awaited)
        self.loop = asyncio.new_event_loop()
        asyncio.set_event_loop(self.loop)
        self._thread.start()
        if selftest:
            self.submit(self._selftest())

    # ---------- BLE loop thread ----------

    def _run_loop(self):
        asyncio.set_event_loop(self.loop)
        self.loop.run_forever()

    def submit(self, coro):
        if self.loop:
            asyncio.run_coroutine_threadsafe(coro, self.loop)
        else:
            coro.close()
            self.log("GUI: BLE loop not ready - command dropped")

    # ---------- UI construction ----------

    def _build(self):
        pad = {"padx": 6, "pady": 4}

        top = ttk.Frame(self.root)
        top.pack(fill="x", **pad)
        self.btn_connect = ttk.Button(top, text="Connect", command=self.connect)
        self.btn_connect.pack(side="left")
        self.btn_disc = ttk.Button(top, text="Disconnect", command=self.disconnect,
                                   state="disabled")
        self.btn_disc.pack(side="left", padx=6)
        self.lbl_link = ttk.Label(top, text="disconnected")
        self.lbl_link.pack(side="left", padx=12)

        live = ttk.LabelFrame(self.root, text="Live telemetry")
        live.pack(fill="x", **pad)
        self.lbl_v = self._live_label(live, "Voltage", "— V", 0)
        self.lbl_i = self._live_label(live, "Current", "— A", 1)
        self.lbl_p = self._live_label(live, "Power", "— W", 2)
        self.lbl_t = self._live_label(live, "Temp", "— C", 3)
        self.lbl_mode = self._live_label(live, "Mode guess", "—", 4)
        self.lbl_link2 = self._live_label(live, "Link", "—", 5)

        ctl = ttk.LabelFrame(self.root, text="Load control")
        ctl.pack(fill="x", **pad)
        self.btn_on = ttk.Button(ctl, text="ON", width=8, command=lambda: self.run_cmd("on"),
                                 state="disabled")
        self.btn_on.pack(side="left", **pad)
        self.btn_off = ttk.Button(ctl, text="OFF", width=8, command=lambda: self.run_cmd("off"),
                                  state="disabled")
        self.btn_off.pack(side="left", **pad)

        ttk.Label(ctl, text="Target:").pack(side="left", padx=(16, 2))
        self.ent_target = ttk.Entry(ctl, width=8)
        self.ent_target.insert(0, "50.0")
        self.ent_target.pack(side="left")
        self.cmb_unit = ttk.Combobox(ctl, width=4, values=["W", "A"], state="readonly")
        self.cmb_unit.current(0)
        self.cmb_unit.pack(side="left", padx=(2, 6))
        self.btn_goto = ttk.Button(ctl, text="GoTo (planner)",
                                   command=lambda: self.run_cmd(
                                       f"goto {self.ent_target.get()}{self.cmb_unit.get()}"),
                                   state="disabled")
        self.btn_goto.pack(side="left", **pad)
        self.btn_set = ttk.Button(ctl, text="Servo (set)",
                                  command=lambda: self.run_cmd(
                                      f"set {self.ent_target.get()}{self.cmb_unit.get()}"),
                                  state="disabled")
        self.btn_set.pack(side="left", **pad)

        posf = ttk.Frame(self.root)
        posf.pack(fill="x", **pad)
        ttk.Label(posf, text="Cursor pos (0=1000s .. 4=0.1s):").pack(side="left")
        self.spin_pos = ttk.Spinbox(posf, from_=0, to=4, width=4)
        self.spin_pos.set(4)
        self.spin_pos.pack(side="left", padx=4)
        self.btn_pos = ttk.Button(posf, text="Declare pos",
                                  command=lambda: self.run_cmd(f"pos {self.spin_pos.get()}"),
                                  state="disabled")
        self.btn_pos.pack(side="left", **pad)
        self.btn_home = ttk.Button(posf, text="Home (floor to 0000.0)",
                                   command=lambda: self.run_cmd("home"),
                                   state="disabled")
        self.btn_home.pack(side="left", **pad)
        self.lbl_counter = ttk.Label(posf, text="counter state: unknown")
        self.lbl_counter.pack(side="left", padx=12)

        csvf = ttk.Frame(self.root)
        csvf.pack(fill="x", **pad)
        self.csv_var = tk.BooleanVar(value=False)
        self.chk_csv = ttk.Checkbutton(csvf, text="Log CSV (dl24m_log.csv)",
                                       variable=self.csv_var,
                                       command=self._toggle_csv, state="disabled")
        self.chk_csv.pack(side="left")
        self.lbl_csv = ttk.Label(csvf, text="")
        self.lbl_csv.pack(side="left", padx=8)

        logf = ttk.LabelFrame(self.root, text="Event log")
        logf.pack(fill="both", expand=True, **pad)
        self.txt = tk.Text(logf, height=14, width=110, font=("Consolas", 9))
        self.txt.pack(side="left", fill="both", expand=True)
        sb = ttk.Scrollbar(logf, command=self.txt.yview)
        sb.pack(side="right", fill="y")
        self.txt.config(yscrollcommand=sb.set)

    @staticmethod
    def _live_label(parent, name, initial, col):
        ttk.Label(parent, text=name).grid(row=0, column=col * 2, padx=(10, 2))
        lbl = ttk.Label(parent, text=initial, font=("Consolas", 11, "bold"))
        lbl.grid(row=0, column=col * 2 + 1, padx=(0, 10))
        return lbl

    # ---------- helpers ----------

    def log(self, msg):
        self._log.q.put(str(msg))

    def _set_busy(self, busy):
        # safe to call from the BLE thread (scheduled onto the Tk thread)
        def _do():
            self.busy = busy
            state = "disabled" if busy or not self.connected else "normal"
            for b in (self.btn_on, self.btn_off, self.btn_goto, self.btn_set,
                      self.btn_home, self.btn_pos, self.btn_disc):
                b.config(state=("normal" if (self.connected and not busy) or
                                (b is self.btn_connect and not busy) else "disabled"))
            self.btn_connect.config(state="disabled" if (busy or self.connected)
                                    else "normal")
        self.root.after(0, _do)

    def connect(self):
        if self.busy or self.connected:
            return
        self._set_busy(True)

        async def _c():
            try:
                await self.ui.connect()
                self.connected = True
                asyncio.get_running_loop().create_task(self._telemetry())
                self.root.after(0, lambda: self.btn_disc.config(state="normal"))
                self.log("GUI: connected")
            except Exception as e:
                self.log(f"GUI: connect failed: {e}")
            finally:
                self._set_busy(False)
        self.submit(_c())

    def disconnect(self):
        if not self.connected:
            return
        self._toggle_csv(force=False)
        async def _d():
            try:
                await self.ui.disconnect()
            except Exception:
                pass
            self.connected = False
            self.root.after(0, self._refresh_buttons_after_disconnect)
        self.submit(_d())

    def _refresh_buttons_after_disconnect(self):
        self.lbl_link.config(text="disconnected")
        for b in (self.btn_on, self.btn_off, self.btn_goto, self.btn_set,
                  self.btn_home, self.btn_pos, self.chk_csv, self.btn_disc):
            b.config(state="disabled")
        self.btn_connect.config(state="normal")

    async def _telemetry(self):
        """Keeps wait_frame flowing so ui state stays fresh; nothing else."""
        while self.connected:
            try:
                await self.ui.wait_frame(2.0)
            except Exception:
                await asyncio.sleep(0.2)

    def run_cmd(self, line):
        if not self.connected or self.busy:
            self.log(f"GUI: busy/offline, ignoring '{line}'")
            return
        self._set_busy(True)

        async def _w():
            try:
                await self.ui.handle(line)
            except core.TimeoutError as e:
                self.log(f"error: {e}")
            except Exception as e:
                self.log(f"error: {type(e).__name__}: {e}")
            finally:
                self._set_busy(False)
        self.submit(_w())

    def _toggle_csv(self, force=None):
        if force is False or (self.csv_file and not self.csv_var.get()):
            if self.csv_file:
                self.csv_file.close()
                self.csv_file = None
                self.log(f"GUI: CSV closed ({self.csv_rows} rows)")
            return
        if self.csv_file is None:
            try:
                self.csv_file = open("dl24m_log.csv", "a", encoding="utf-8")
                if self.csv_rows == 0 and self.csv_file.tell() == 0:
                    self.csv_file.write("time_s,voltage_v,current_a,power_w,temp_c\n")
                self.log("GUI: CSV logging started -> dl24m_log.csv")
            except Exception as e:
                self.log(f"GUI: CSV open failed: {e}")
                self.csv_var.set(False)

    # ---------- GUI polling (main thread) ----------

    def _poll(self):
        ui = self.ui
        self.lbl_v.config(text=f"{ui.V:.1f} V" if ui.V is not None else "— V")
        self.lbl_i.config(text=f"{ui.I:.3f} A" if ui.I is not None else "— A")
        self.lbl_p.config(text=f"{ui.P:.1f} W" if ui.V is not None else "— W")
        self.lbl_t.config(text=f"{ui.temp} C" if ui.temp is not None else "— C")
        inf = ui.last_inference
        self.lbl_mode.config(text=f"{inf.get('mode', '-')} ({inf.get('conf', 0):.2f})")
        if self.connected and ui.last_frame_t:
            age = time.monotonic() - ui.last_frame_t
            rate = ui.frames / max(0.001, time.monotonic() - ui.t_connect)
            self.lbl_link2.config(text=f"{rate:.2f} Hz, last {age:.1f}s ago, "
                                       f"missed~{ui.missed}")
            self.lbl_link.config(text="connected  |  ON" if ui.is_on else
                                 "connected  |  OFF")
        # CSV write on new frames
        if self.csv_file and ui.frames and ui.frames != getattr(self, "_csv_last_frame", -1):
            self._csv_last_frame = ui.frames
            if ui.V is not None:
                self.csv_file.write(f"{time.time():.2f},{ui.V:.1f},{ui.I:.4f},"
                                    f"{ui.P:.3f},{ui.temp}\n")
                self.csv_file.flush()
                self.csv_rows += 1
                self.lbl_csv.config(text=f"{self.csv_rows} rows")
        # tracked counter state
        if ui.setpoint_tenths is not None and ui.cursor_pos is not None:
            self.lbl_counter.config(
                text=f"counter: {ui.setpoint_tenths/10:.1f}, cursor pos {ui.cursor_pos}")
        # log queue
        import queue as _q
        try:
            while True:
                line = self._log.q.get_nowait()
                self.txt.insert("end", line + "\n")
                self.txt.see("end")
                if int(self.txt.index("end-1c").split(".")[0]) > 800:
                    self.txt.delete("1.0", "200.0")
        except _q.Empty:
            pass
        self.root.after(400, self._poll)

    # ---------- selftest ----------

    async def _selftest(self):
        await asyncio.sleep(1.5)
        self.log("=== SELFTEST START ===")
        try:
            await self._connect_async()
            # known device state at time of writing: setpoint 50.0W, cursor
            # pos 2 (from the last planner run). Declare, home, place 25W.
            await self.ui.handle("pos 2")
            await self.ui.handle("home")
            await self.ui.handle("goto 25.0W")
            await self.ui.handle("on")
            self.root.after(0, lambda: self.csv_var.set(True))
            self.root.after(0, self._toggle_csv_on)
            await asyncio.sleep(15)
            self.root.after(0, lambda: self.csv_var.set(False))
            await self.ui.handle("off")
            await self.ui.handle("stats")
        except Exception as e:
            self.log(f"SELFTEST ERROR: {type(e).__name__}: {e}")
        finally:
            try:
                await self.ui.disconnect()
            except Exception:
                pass
            self.root.after(0, self._refresh_buttons_after_disconnect)
            self.log("=== SELFTEST DONE ===")
            # automated run: close the window so the test terminates
            self.root.after(2500, self.root.destroy)

    def _toggle_csv_on(self):
        self.chk_csv.config(state="normal")
        self.csv_var.set(True)
        self._toggle_csv()

    async def _connect_async(self):
        await self.ui.connect()
        self.connected = True
        asyncio.get_running_loop().create_task(self._telemetry())
        self.root.after(0, lambda: (self.btn_disc.config(state="normal"),
                                    self.chk_csv.config(state="normal")))
        self.log("GUI: connected")

    def _on_close(self):
        if self.connected:
            self.log("GUI: cutting load and disconnecting before exit...")
            self.submit(self._shutdown())
            self.root.after(4000, self.root.destroy)
        else:
            self.root.destroy()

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
    selftest = "--selftest" in __import__("sys").argv
    root = tk.Tk()
    App(root, selftest=selftest)
    root.mainloop()


if __name__ == "__main__":
    main()
