"""
XYZ Scanner GUI
================
Python + tkinter + matplotlib + pyserial

- 좌측 패널: 시리얼 연결 / 스캔 파라미터 / PI 파라미터 / 제어 버튼
- 우측 패널: 실시간 이미지 (라인별 업데이트)

아두이노 프로토콜:
  PC → MCU :  SCAN:<xmin>,<xmax>,<ymin>,<ymax>,<pts>,<lines>,<ms>
              STOP
              PI:<kp>,<ki>,<setpoint>
  MCU → PC :  LINE:<y_idx>:<v0>,...,<vN>|A2:<a2_0>,...,<a2_N>|A3:<a3_0>,...,<a3_N>
              SCAN_DONE
"""

import tkinter as tk
from tkinter import ttk, messagebox
import threading
import queue
import numpy as np
import matplotlib
matplotlib.use("TkAgg")
import matplotlib.pyplot as plt
from matplotlib.backends.backend_tkagg import FigureCanvasTkAgg
import matplotlib.colorbar
import serial
import serial.tools.list_ports
import time


# ──────────────────────────────────────────────────────────────────────────────
#  SerialManager  –  백그라운드 스레드에서 시리얼 읽기
# ──────────────────────────────────────────────────────────────────────────────

class SerialManager:
    def __init__(self, rx_queue: queue.Queue):
        self._q    = rx_queue
        self._ser  = None
        self._stop = threading.Event()
        self._thread: threading.Thread | None = None

    # ── 연결 ──────────────────────────────────────────────────────────────────
    def connect(self, port: str, baudrate: int = 115200) -> None:
        if self._ser and self._ser.is_open:
            self.disconnect()
        self._ser = serial.Serial(port, baudrate=baudrate, timeout=0.1)
        self._stop.clear()
        self._thread = threading.Thread(target=self._reader, daemon=True)
        self._thread.start()

    def disconnect(self) -> None:
        self._stop.set()
        if self._thread:
            self._thread.join(timeout=1.0)
        if self._ser:
            try:
                self._ser.close()
            except Exception:
                pass
        self._ser    = None
        self._thread = None

    @property
    def is_connected(self) -> bool:
        return self._ser is not None and self._ser.is_open

    # ── 송신 ──────────────────────────────────────────────────────────────────
    def send(self, text: str) -> None:
        if not self.is_connected:
            return
        try:
            self._ser.write((text.strip() + '\n').encode())
        except serial.SerialException:
            pass

    # ── 백그라운드 수신 루프 ──────────────────────────────────────────────────
    def _reader(self) -> None:
        buf = b""
        while not self._stop.is_set():
            try:
                data = self._ser.read(256)
            except serial.SerialException:
                break
            if data:
                buf += data
                while b'\n' in buf:
                    line, buf = buf.split(b'\n', 1)
                    try:
                        self._q.put(line.decode('ascii', errors='ignore').strip())
                    except Exception:
                        pass


# ──────────────────────────────────────────────────────────────────────────────
#  MainApp
# ──────────────────────────────────────────────────────────────────────────────

class MainApp(tk.Tk):
    POLL_INTERVAL_MS = 40   # 큐 폴링 간격

    def __init__(self):
        super().__init__()
        self.title("XYZ Scanner")
        self.resizable(True, True)

        self._rx_q   = queue.Queue()
        self._serial = SerialManager(self._rx_q)

        self._image_data:  np.ndarray | None = None
        self._sensor_a2_data: np.ndarray | None = None
        self._sensor_a3_data: np.ndarray | None = None
        self._n_pts:   int = 128
        self._n_lines: int = 128

        self._scanning = False
        self._running  = True
        self._mode_var = tk.StringVar(value="PI")   # "PI" or "RAW"

        self._poll_after_id: str | None = None

        self._build_ui()
        self._refresh_ports()
        self._poll_queue()   # 주기적 큐 폴링 시작
        self._mode_var.trace_add('write', lambda *_: self._send_mode())

    # ── UI 빌드 ───────────────────────────────────────────────────────────────
    def _build_ui(self) -> None:
        self.columnconfigure(1, weight=1)
        self.rowconfigure(0, weight=1)

        ctrl = ttk.Frame(self, padding=8)
        ctrl.grid(row=0, column=0, sticky="nsew")

        img_frame = ttk.Frame(self, padding=4)
        img_frame.grid(row=0, column=1, sticky="nsew")
        img_frame.rowconfigure(0, weight=1)
        img_frame.columnconfigure(0, weight=1)

        self._build_serial_section(ctrl)
        ttk.Separator(ctrl, orient='horizontal').pack(fill='x', pady=6)
        self._build_scan_section(ctrl)
        ttk.Separator(ctrl, orient='horizontal').pack(fill='x', pady=6)
        self._build_pi_section(ctrl)
        ttk.Separator(ctrl, orient='horizontal').pack(fill='x', pady=6)
        self._build_control_buttons(ctrl)

        self._status_var = tk.StringVar(value="Ready")
        ttk.Label(ctrl, textvariable=self._status_var, foreground='gray',
                  wraplength=220).pack(anchor='w', pady=(6, 0))

        self._build_image_panel(img_frame)

    # ── 시리얼 섹션 ───────────────────────────────────────────────────────────
    def _build_serial_section(self, parent) -> None:
        ttk.Label(parent, text="Serial", font=('', 10, 'bold')).pack(anchor='w')

        row = ttk.Frame(parent)
        row.pack(fill='x', pady=2)
        ttk.Label(row, text="Port:").pack(side='left')
        self._port_var = tk.StringVar()
        self._port_cb  = ttk.Combobox(row, textvariable=self._port_var, width=18,
                                       state='readonly')
        self._port_cb.pack(side='left', padx=4)
        ttk.Button(row, text='↺', width=3,
                   command=self._refresh_ports).pack(side='left')

        self._connect_btn = ttk.Button(parent, text="Connect",
                                       command=self._toggle_connect)
        self._connect_btn.pack(fill='x', pady=2)

    # ── 스캔 파라미터 섹션 ────────────────────────────────────────────────────
    def _build_scan_section(self, parent) -> None:
        ttk.Label(parent, text="Scan Parameters", font=('', 10, 'bold')).pack(anchor='w')

        fields = [
            ("X min (%)",      "x_min",  "-100"),
            ("X max (%)",      "x_max",  "100"),
            ("Y min (%)",      "y_min",  "-100"),
            ("Y max (%)",      "y_max",  "100"),
            ("Points / line",  "n_pts",  "128"),
            ("Lines",          "n_lines","128"),
            ("Line time (ms)", "line_ms","500"),
        ]
        self._scan_vars: dict[str, tk.StringVar] = {}
        for label, key, default in fields:
            row = ttk.Frame(parent)
            row.pack(fill='x', pady=1)
            ttk.Label(row, text=label, width=16, anchor='w').pack(side='left')
            var = tk.StringVar(value=default)
            self._scan_vars[key] = var
            ttk.Entry(row, textvariable=var, width=8).pack(side='left')

    # ── PI 파라미터 섹션 ──────────────────────────────────────────────────────
    def _build_pi_section(self, parent) -> None:
        ttk.Label(parent, text="PI Controller (Z)", font=('', 10, 'bold')).pack(anchor='w')

        # ─ 모드 선택 ──────────────────────────────────────────────────────
        mode_row = ttk.Frame(parent)
        mode_row.pack(fill='x', pady=(2, 4))
        ttk.Label(mode_row, text="Mode:", width=8, anchor='w').pack(side='left')
        ttk.Radiobutton(mode_row, text="PI (Z output)",
                        variable=self._mode_var, value="PI").pack(side='left')
        ttk.Radiobutton(mode_row, text="Raw A1",
                        variable=self._mode_var, value="RAW").pack(side='left', padx=(8, 0))

        pi_fields = [
            ("Kp",           "kp",       "1.0"),
            ("Ki",           "ki",       "0.01"),
            ("Setpoint",     "setpoint", "512"),
        ]
        self._pi_vars: dict[str, tk.StringVar] = {}
        for label, key, default in pi_fields:
            row = ttk.Frame(parent)
            row.pack(fill='x', pady=1)
            ttk.Label(row, text=label, width=16, anchor='w').pack(side='left')
            var = tk.StringVar(value=default)
            self._pi_vars[key] = var
            ttk.Entry(row, textvariable=var, width=8).pack(side='left')

        ttk.Button(parent, text="Update PI",
                   command=self._send_pi).pack(fill='x', pady=3)

    # ── 모드 전송 ─────────────────────────────────────────────────────────────────
    def _send_mode(self) -> None:
        mode = self._mode_var.get()
        if mode == "RAW":
            self._scan_cbar.set_label("A1 (ADC 0-1023)")
            self._scan_im.set_clim(0, 1023)
        else:
            self._scan_cbar.set_label("Z power (%)")
            self._scan_im.set_clim(-100, 100)
        self._canvas.draw_idle()
        self._serial.send(f"MODE:{mode}")

    # ── 제어 버튼 ─────────────────────────────────────────────────────────────
    def _build_control_buttons(self, parent) -> None:
        self._start_btn = ttk.Button(parent, text="▶  START SCAN",
                                     command=self._start_scan)
        self._start_btn.pack(fill='x', pady=2)

        self._stop_btn = ttk.Button(parent, text="■  STOP",
                                    command=self._stop_scan, state='disabled')
        self._stop_btn.pack(fill='x', pady=2)

    # ── 이미지 패널 ───────────────────────────────────────────────────────────
    def _build_image_panel(self, parent) -> None:
        self._fig, axes = plt.subplots(1, 3, figsize=(13, 4), dpi=100)
        self._fig.subplots_adjust(left=0.05, right=0.98, top=0.92, bottom=0.12, wspace=0.35)
        self._scan_ax, self._a2_ax, self._a3_ax = axes

        blank = np.full((128, 128), np.nan)
        extent = [-100, 100, 100, -100]

        self._scan_im = self._scan_ax.imshow(
            blank, origin='upper', aspect='equal',
            extent=extent, cmap='hot', vmin=-100, vmax=100,
            interpolation='nearest'
        )
        self._scan_cbar = self._fig.colorbar(self._scan_im, ax=self._scan_ax, fraction=0.046, pad=0.04)
        self._scan_cbar.set_label("Z power (%)")
        self._scan_ax.set_xlabel("X (%)")
        self._scan_ax.set_ylabel("Y (%)")
        self._scan_ax.set_title("Scan")

        self._a2_im = self._a2_ax.imshow(
            blank, origin='upper', aspect='equal',
            extent=extent, cmap='viridis', vmin=0, vmax=1023,
            interpolation='nearest'
        )
        self._a2_cbar = self._fig.colorbar(self._a2_im, ax=self._a2_ax, fraction=0.046, pad=0.04)
        self._a2_cbar.set_label("A2 (ADC)")
        self._a2_ax.set_xlabel("X (%)")
        self._a2_ax.set_ylabel("Y (%)")
        self._a2_ax.set_title("Sensor A2")

        self._a3_im = self._a3_ax.imshow(
            blank, origin='upper', aspect='equal',
            extent=extent, cmap='viridis', vmin=0, vmax=1023,
            interpolation='nearest'
        )
        self._a3_cbar = self._fig.colorbar(self._a3_im, ax=self._a3_ax, fraction=0.046, pad=0.04)
        self._a3_cbar.set_label("A3 (ADC)")
        self._a3_ax.set_xlabel("X (%)")
        self._a3_ax.set_ylabel("Y (%)")
        self._a3_ax.set_title("Sensor A3")

        self._canvas = FigureCanvasTkAgg(self._fig, master=parent)
        self._canvas.get_tk_widget().grid(row=0, column=0, sticky='nsew')

        self._progress_var = tk.StringVar(value="")
        ttk.Label(parent, textvariable=self._progress_var).grid(
            row=1, column=0, sticky='w')

    # ── 포트 새로고침 ─────────────────────────────────────────────────────────
    def _refresh_ports(self) -> None:
        ports = [p.device for p in serial.tools.list_ports.comports()]
        self._port_cb['values'] = ports
        if ports:
            self._port_var.set(ports[0])

    # ── 연결 토글 ─────────────────────────────────────────────────────────────
    def _toggle_connect(self) -> None:
        if self._serial.is_connected:
            self._serial.disconnect()
            self._connect_btn.config(text="Connect")
            self._set_status("Disconnected")
        else:
            port = self._port_var.get()
            if not port:
                messagebox.showwarning("Port", "Select a serial port first.")
                return
            try:
                self._serial.connect(port)
                self._connect_btn.config(text="Disconnect")
                self._set_status(f"Connected: {port}")
                # 연결 직후 PI 파라미터 전송
                self.after(300, self._send_pi)
            except Exception as e:
                messagebox.showerror("Serial Error", str(e))

    # ── PI 파라미터 전송 ──────────────────────────────────────────────────────
    def _send_pi(self) -> None:
        try:
            kp  = float(self._pi_vars['kp'].get())
            ki  = float(self._pi_vars['ki'].get())
            sp  = int(self._pi_vars['setpoint'].get())
        except ValueError:
            messagebox.showerror("PI Params", "Kp / Ki must be float, Setpoint 0-1023.")
            return
        self._serial.send(f"PI:{kp},{ki},{sp}")
        self._set_status(f"PI updated: Kp={kp} Ki={ki} SP={sp}")

    # ── 스캔 시작 ─────────────────────────────────────────────────────────────
    def _start_scan(self) -> None:
        if not self._serial.is_connected:
            messagebox.showwarning("Not Connected", "Connect to Arduino first.")
            return
        try:
            xmin  = int(self._scan_vars['x_min'].get())
            xmax  = int(self._scan_vars['x_max'].get())
            ymin  = int(self._scan_vars['y_min'].get())
            ymax  = int(self._scan_vars['y_max'].get())
            n_pts = int(self._scan_vars['n_pts'].get())
            n_ln  = int(self._scan_vars['n_lines'].get())
            lms   = int(self._scan_vars['line_ms'].get())
        except ValueError:
            messagebox.showerror("Scan Params", "All scan parameters must be integers.")
            return

        # 범위 검증
        for val, lo, hi, name in [
            (xmin, -100, 100, "X min"), (xmax, -100, 100, "X max"),
            (ymin, -100, 100, "Y min"), (ymax, -100, 100, "Y max"),
            (n_pts, 1, 256, "Points/line"), (n_ln, 1, 256, "Lines"),
            (lms, 10, 60000, "Line time"),
        ]:
            if not (lo <= val <= hi):
                messagebox.showerror("Range", f"{name} must be between {lo} and {hi}.")
                return

        self._n_pts   = n_pts
        self._n_lines = n_ln
        self._xmin, self._xmax = xmin, xmax
        self._ymin, self._ymax = ymin, ymax

        # 이미지 버퍼 초기화 (extent를 실제 스캔 범위로 설정, x/y 동일 스케일)
        self._image_data = np.full((n_ln, n_pts), np.nan)
        self._sensor_a2_data = np.full((n_ln, n_pts), np.nan)
        self._sensor_a3_data = np.full((n_ln, n_pts), np.nan)
        for im in (self._scan_im, self._a2_im, self._a3_im):
            im.set_extent([xmin, xmax, ymax, ymin])
        self._scan_ax.set_xlim(xmin, xmax)
        self._scan_ax.set_ylim(ymax, ymin)
        self._a2_ax.set_xlim(xmin, xmax)
        self._a2_ax.set_ylim(ymax, ymin)
        self._a3_ax.set_xlim(xmin, xmax)
        self._a3_ax.set_ylim(ymax, ymin)
        self._canvas.draw_idle()

        # 모드 먼저 전송 후 스캔 시작
        self._send_mode()
        cmd = f"SCAN:{xmin},{xmax},{ymin},{ymax},{n_pts},{n_ln},{lms}"
        self._serial.send(cmd)

        self._scanning = True
        self._start_btn.config(state='disabled')
        self._stop_btn.config(state='normal')
        self._set_status("Scanning…")
        self._progress_var.set(f"0 / {n_ln} lines")

    # ── 스캔 중지 ─────────────────────────────────────────────────────────────
    def _stop_scan(self) -> None:
        self._serial.send("STOP")
        self._scanning = False
        self._start_btn.config(state='normal')
        self._stop_btn.config(state='disabled')
        self._set_status("Stopped")

    # ── 큐 폴링 (메인 스레드) ─────────────────────────────────────────────────
    def _poll_queue(self) -> None:
        if not self._running:
            return
        try:
            while True:
                msg = self._rx_q.get_nowait()
                self._handle_message(msg)
        except queue.Empty:
            pass
        finally:
            if self._running:
                self._poll_after_id = self.after(self.POLL_INTERVAL_MS, self._poll_queue)

    # ── 수신 메시지 처리 ──────────────────────────────────────────────────────
    def _handle_message(self, msg: str) -> None:
        if not msg:
            return

        # ── LINE:<y_idx>:<v0>,...,<vN>|A2:<...>|A3:<...> ─────────────────────
        if msg.startswith("LINE:"):
            self._process_line(msg)
            return

        # ── SCAN_DONE ─────────────────────────────────────────────────────────
        if msg == "SCAN_DONE":
            self._scanning = False
            self._start_btn.config(state='normal')
            self._stop_btn.config(state='disabled')
            self._set_status("Scan complete")
            self._progress_var.set(f"{self._n_lines} / {self._n_lines} lines  ✓")
            return

        # ── A1=<val> ──────────────────────────────────────────────────────────
        if msg.startswith("A1="):
            self._set_status(f"A1 = {msg[3:]}")
            return

        # 기타 메시지 (OK / ERR)
        if msg.startswith("ERR"):
            self._set_status(f"[ERR] {msg}")
        # OK, 배너 메시지 등은 조용히 무시

    # ── LINE 데이터 처리 ──────────────────────────────────────────────────────
    def _process_line(self, msg: str) -> None:
        # 형식: LINE:<y_idx>:<v0>,...,<vN>|A2:<...>|A3:<...>
        try:
            _, rest  = msg.split(':', 1)
            y_str, payload = rest.split(':', 1)
            y_idx = int(y_str)
        except (ValueError, IndexError):
            return

        if self._image_data is None:
            return
        if y_idx < 0 or y_idx >= self._n_lines:
            return

        # 첫 번째 라인은 스캔 시작 직후 불안정한 데이터가 들어올 수 있으므로 표시하지 않음
        if y_idx == 0:
            return

        segments = payload.split('|')
        scan_vals = self._parse_segment(segments[0])
        a2_vals = self._parse_prefixed_segment(segments[1:], "A2:")
        a3_vals = self._parse_prefixed_segment(segments[1:], "A3:")

        self._store_line(self._image_data, y_idx, scan_vals)
        self._store_line(self._sensor_a2_data, y_idx, a2_vals, scale=4.0)
        self._store_line(self._sensor_a3_data, y_idx, a3_vals, scale=4.0)

        valid = self._image_data[~np.isnan(self._image_data)]
        if valid.size > 0:
            vmin, vmax = valid.min(), valid.max()
            if vmin == vmax:
                vmin -= 1
                vmax += 1
            self._scan_im.set_clim(vmin, vmax)

        self._scan_im.set_data(self._image_data)
        if self._sensor_a2_data is not None:
            self._a2_im.set_data(self._sensor_a2_data)
        if self._sensor_a3_data is not None:
            self._a3_im.set_data(self._sensor_a3_data)
        self._canvas.draw_idle()

        self._progress_var.set(f"{y_idx + 1} / {self._n_lines} lines")

    def _parse_segment(self, segment: str) -> np.ndarray:
        try:
            return np.array([int(v) for v in segment.split(',')], dtype=np.float32)
        except ValueError:
            return np.array([], dtype=np.float32)

    def _parse_prefixed_segment(self, segments: list[str], prefix: str) -> np.ndarray | None:
        for segment in segments:
            if segment.startswith(prefix):
                return self._parse_segment(segment[len(prefix):])
        return None

    def _store_line(self, data: np.ndarray | None, y_idx: int, values: np.ndarray | None, scale: float = 1.0) -> None:
        if data is None or values is None or values.size == 0:
            return
        n = min(len(values), self._n_pts)
        data[y_idx, :n] = values[:n] * scale

    # ── 상태 표시 ─────────────────────────────────────────────────────────────
    def _set_status(self, text: str) -> None:
        self._status_var.set(text)

    # ── 종료 처리 ─────────────────────────────────────────────────────────────
    def on_closing(self) -> None:
        self._running = False
        if self._poll_after_id is not None:
            self.after_cancel(self._poll_after_id)
            self._poll_after_id = None
        if self._scanning:
            self._serial.send("STOP")
        self._serial.disconnect()
        self.destroy()


# ──────────────────────────────────────────────────────────────────────────────

def main() -> None:
    app = MainApp()
    app.protocol("WM_DELETE_WINDOW", app.on_closing)
    app.mainloop()


if __name__ == "__main__":
    main()
