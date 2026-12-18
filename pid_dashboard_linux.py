#!/usr/bin/env python3
import glob
import os
import grp
import pwd
import tkinter as tk
from tkinter import ttk, messagebox, font as tkfont
import serial
import serial.tools.list_ports
import threading
import queue
from collections import deque
from datetime import datetime

import matplotlib
matplotlib.use("TkAgg")
from matplotlib.figure import Figure
from matplotlib.backends.backend_tkagg import FigureCanvasTkAgg


_FONT_CACHE = None

def pick_font(root, candidates, size, weight="normal"):
    global _FONT_CACHE
    if _FONT_CACHE is None:
        _FONT_CACHE = set(tkfont.families(root))
    for name in candidates:
        if name in _FONT_CACHE:
            return (name, size, weight) if weight != "normal" else (name, size)
    return ("TkDefaultFont", size, weight) if weight != "normal" else ("TkDefaultFont", size)


class SmoothSlider(tk.Canvas):
    """Slider bar halus dengan update real-time & event lepas klik."""
    def __init__(self, parent, variable, from_val, to_val, resolution,
                 accent="#6d28d9", track_bg="#e2e8f0", card_bg="#ffffff",
                 on_change=None, on_release=None, height=20):
        super().__init__(parent, height=height, bg=card_bg, highlightthickness=0, bd=0, cursor="hand2")
        self.variable = variable
        self.from_val = float(from_val)
        self.to_val = float(to_val)
        self.resolution = float(resolution)
        self.accent = accent
        self.track_bg = track_bg
        self.on_change = on_change
        self.on_release = on_release
        self.height = height
        self.knob_r = 7
        self._hovered = False

        self.bind("<Configure>", lambda e: self._redraw())
        self.bind("<ButtonPress-1>", self._handle_pointer)
        self.bind("<B1-Motion>", self._handle_pointer)
        self.bind("<ButtonRelease-1>", self._handle_release)
        self.bind("<Enter>", lambda e: self._set_hover(True))
        self.bind("<Leave>", lambda e: self._set_hover(False))

    def _set_hover(self, state):
        self._hovered = state
        self._redraw()

    def _ratio_to_x(self, ratio):
        w = max(self.winfo_width(), 40)
        margin = self.knob_r + 4
        return margin + ratio * max(w - 2 * margin, 1)

    def _x_to_ratio(self, x):
        w = max(self.winfo_width(), 40)
        margin = self.knob_r + 4
        return max(0.0, min(1.0, (x - margin) / max(w - 2 * margin, 1)))

    def _snap(self, val):
        steps = round((val - self.from_val) / self.resolution)
        snapped = self.from_val + steps * self.resolution
        return max(self.from_val, min(self.to_val, round(snapped, 6)))

    def _handle_pointer(self, event):
        ratio = self._x_to_ratio(event.x)
        raw_val = self.from_val + ratio * (self.to_val - self.from_val)
        new_val = self._snap(raw_val)
        if abs(new_val - float(self.variable.get())) > 1e-9:
            self.variable.set(new_val)
            self._redraw()
            if self.on_change:
                self.on_change(new_val)

    def _handle_release(self, event):
        self._handle_pointer(event)
        if self.on_release:
            self.on_release(float(self.variable.get()))

    def _redraw(self):
        self.delete("all")
        w = max(self.winfo_width(), 40)
        cy = self.height // 2
        margin = self.knob_r + 4
        x_start = margin
        x_end = max(w - margin, x_start + 1)

        val = max(self.from_val, min(self.to_val, float(self.variable.get())))
        span = max(self.to_val - self.from_val, 1e-9)
        ratio = (val - self.from_val) / span
        kx = self._ratio_to_x(ratio)

        self.create_line(x_start, cy, x_end, cy, fill=self.track_bg, width=5, capstyle="round")
        if kx > x_start:
            self.create_line(x_start, cy, kx, cy, fill=self.accent, width=5, capstyle="round")
        r = self.knob_r + (1 if self._hovered else 0)
        if self._hovered:
            self.create_oval(kx - r - 3, cy - r - 3, kx + r + 3, cy + r + 3,
                             fill="", outline=self.accent, width=1.5)
        self.create_oval(kx - r, cy - r, kx + r, cy + r, fill=self.accent, outline="#ffffff", width=2)


class PIDMotorDashboardLinux:
    def __init__(self, root):
        self.root = root
        self.root.title("PID Studio · Arduino Due (Linux)")
        self.root.minsize(1160, 760)

        try:
            self.root.attributes("-zoomed", True)
        except tk.TclError:
            sw = self.root.winfo_screenwidth()
            sh = self.root.winfo_screenheight()
            self.root.geometry(f"{sw}x{sh}+0+0")

        # Palet Warna UI
        self.BG_APP = "#eef2f9"
        self.BG_CARD = "#ffffff"
        self.BG_SOFT = "#f8fafc"
        self.HEADER_BG = "#312e81"
        self.HEADER_CARD = "#3e3a9c"
        self.BORDER = "#cbd5e1"
        self.BORDER_SOFT = "#e2e8f0"
        self.INK = "#1e293b"
        self.MUTED = "#475569"
        self.SUBTLE = "#94a3b8"

        # Palet Simulink Light Scope
        self.SCOPE_CHROME = "#f1f5f9"
        self.SCOPE_SIDEBAR = "#f8fafc"
        self.SCOPE_ROW_ACTIVE = "#ffffff"
        self.SCOPE_CANVAS = "#fbfdff"
        self.SCOPE_GRID_MAJ = "#dde5f0"
        self.SCOPE_GRID_MIN = "#eef3fa"
        self.SCOPE_BORDER = "#cbd5e1"

        # Aksen Warna
        self.VIOLET = "#7c3aed"
        self.VIOLET_TINT = "#ede9fe"
        self.SKY = "#0284c7"
        self.SKY_TINT = "#e0f2fe"
        self.TEAL = "#0d9488"
        self.TEAL_TINT = "#ccfbf1"
        self.BLUE = "#2563eb"
        self.BLUE_TINT = "#dbeafe"
        self.AMBER = "#d97706"
        self.AMBER_BG = "#fef3c7"
        self.AMBER_FG = "#b45309"
        self.PINK = "#db2777"
        self.PINK_TINT = "#fce7f3"
        self.RED = "#e11d48"
        self.RED_TINT = "#ffe4e6"
        self.GREEN_BG = "#dcfce7"
        self.GREEN_FG = "#15803d"

        self.root.configure(bg=self.BG_APP)

        # Tipografi Native Linux
        ui_sans = ["Plus Jakarta Sans", "Ubuntu", "Inter", "Noto Sans", "DejaVu Sans"]
        ui_mono = ["JetBrains Mono", "Fira Code", "Ubuntu Mono", "DejaVu Sans Mono"]

        self.F_TITLE = pick_font(self.root, ui_sans, 15, "bold")
        self.F_SUB = pick_font(self.root, ui_sans, 9, "normal")
        self.F_SEC_TITLE = pick_font(self.root, ui_sans, 11, "bold")
        self.F_LABEL = pick_font(self.root, ui_sans, 9, "normal")
        self.F_LABEL_BOLD = pick_font(self.root, ui_sans, 9, "bold")
        self.F_BTN = pick_font(self.root, ui_sans, 9, "bold")
        self.F_KPI = pick_font(self.root, ui_mono, 18, "bold")
        self.F_DETAIL_VAL = pick_font(self.root, ui_mono, 11, "bold")
        self.F_MONO_SM = pick_font(self.root, ui_mono, 9, "bold")
        self.F_MONO_XS = pick_font(self.root, ui_mono, 8, "normal")

        # Serial, Threading & Bounded Queue (Overload Protection)
        self.ser = None
        self.ser_lock = threading.Lock()
        self.reader_thread = None
        self.is_running = False
        self.plot_paused = False
        self.auto_stop_enabled = True
        self.window_start_sec = 0.0

        self.QUEUE_MAX_SIZE = 250
        self.data_queue = queue.Queue(maxsize=self.QUEUE_MAX_SIZE)
        self.thread_error_queue = queue.Queue(maxsize=10)
        self._dropped_frames = 0

        self.logged_rows = []
        self._last_sp_send = 0.0
        self._last_pid_send = 0.0
        self._sp_trailing_job = None
        self._pid_trailing_job = None

        # State Konfirmasi Firmware (ACK) & Kegagalan Pengiriman (TX)
        self._tx_fail_count = 0
        self._last_tx_error = ""
        self._pending_ack = None
        self._ack_timeout_sec = 0.85
        self._unconfirmed_cmd_warn = None

        self._last_rx_time = 0.0
        self._bad_frames = 0
        self._sliders = []
        self._syncing_axis_controls = False

        # State Zoom, Sumbu Y & UI Scope
        self.zoom_factor_x = 1.0
        self.zoom_factor_y = 1.0
        self.custom_ylim1 = None
        self.custom_ylim2 = None
        self.scope_layout_mode = "stacked"

        # Buffer Grafik
        self.max_points = 1000
        self.t_data = deque(maxlen=self.max_points)
        self.series_data = {
            "Setpoint": deque(maxlen=self.max_points),
            "RPM": deque(maxlen=self.max_points),
            "PWM": deque(maxlen=self.max_points),
            "PWM Kotak": deque(maxlen=self.max_points),
            "P": deque(maxlen=self.max_points),
            "I": deque(maxlen=self.max_points),
            "D": deque(maxlen=self.max_points),
            "PID": deque(maxlen=self.max_points),
            "Voltage": deque(maxlen=self.max_points),
            "Error": deque(maxlen=self.max_points),
        }
        self.start_ms = None

        # (nama, warna, linestyle, linewidth, default_on, default_plot_group)
        self.channel_specs = [
            ("Setpoint",  "#7c3aed", "--", 1.1, True,  1),
            ("RPM",       "#0284c7", "-",  1.2, True,  1),
            ("PWM",       "#0d9488", "-",  1.0, True,  2),
            ("PWM Kotak", "#0f766e", "-",  0.9, False, 2),
            ("P",         "#2563eb", "-",  0.9, False, 2),
            ("I",         "#ea580c", "-",  0.9, False, 2),
            ("D",         "#db2777", "-",  0.9, False, 2),
            ("PID",       "#6366f1", "-.", 0.95, False, 2),
            ("Voltage",   "#16a34a", "-",  0.95, False, 2),
            ("Error",     "#e11d48", "-",  1.0, True,  1),
        ]
        self.channel_vars = {}
        self.channel_plot_group = {name: grp for name, _, _, _, _, grp in self.channel_specs}
        self.channel_lines = {}
        self.channel_row_widgets = {}
        self.channel_live_vars = {}

        self._setup_styles()
        self._build_ui()
        self.root.protocol("WM_DELETE_WINDOW", self._on_close)
        self.root.after(80, self._startup_init)
        self._update_gui_loop()

    def _on_close(self):
        self.is_running = False
        self._cancel_trailing_jobs()
        self._close_serial_port()
        self.root.destroy()

    def _cancel_trailing_jobs(self):
        if self._sp_trailing_job is not None:
            try:
                self.root.after_cancel(self._sp_trailing_job)
            except Exception:
                pass
            self._sp_trailing_job = None
        if self._pid_trailing_job is not None:
            try:
                self.root.after_cancel(self._pid_trailing_job)
            except Exception:
                pass
            self._pid_trailing_job = None

    def _close_serial_port(self):
        with self.ser_lock:
            if self.ser is not None:
                try:
                    if self.ser.is_open:
                        self.ser.close()
                except Exception:
                    pass
                self.ser = None

    def _detect_linux_serial_ports(self):
        """Deteksi port serial khusus Linux (/dev/ttyACM*, /dev/ttyUSB*, dan pyserial)."""
        acm_ports = sorted(glob.glob("/dev/ttyACM*"))
        usb_ports = sorted(glob.glob("/dev/ttyUSB*"))
        pyserial_ports = [
            p.device for p in serial.tools.list_ports.comports()
            if p.device.startswith("/dev/ttyACM")
            or p.device.startswith("/dev/ttyUSB")
            or (p.vid is not None)
        ]
        return list(dict.fromkeys(acm_ports + usb_ports + pyserial_ports))

    def _check_dialout_permission(self, port_path):
        """Cek apakah user Linux memiliki izin baca/tulis pada device serial."""
        if os.access(port_path, os.R_OK | os.W_OK):
            return True, ""
        user_name = pwd.getpwuid(os.getuid()).pw_name
        try:
            dialout_members = grp.getgrnam("dialout").gr_mem
            in_dialout = user_name in dialout_members
        except KeyError:
            in_dialout = False

        if not in_dialout:
            hint = (
                f"Izin ditolak untuk {port_path}.\n"
                f"User '{user_name}' belum tergabung di grup 'dialout'.\n\n"
                f"Jalankan di terminal Linux:\n"
                f"  sudo usermod -aG dialout {user_name}\n"
                f"Lalu logout & login ulang (atau reboot)."
            )
        else:
            hint = (
                f"Izin ditolak untuk {port_path}.\n"
                f"Pastikan Anda sudah logout/login ulang setelah ditambahkan ke grup dialout,\n"
                f"atau jalankan sementara: sudo chmod 666 {port_path}"
            )
        return False, hint

    def _startup_init(self):
        self.root.update_idletasks()
        self._sync_canvas_to_frame()
        self._seed_initial_plot()

        def scan_and_connect():
            merged = self._detect_linux_serial_ports()
            self.root.after(0, lambda: self._finish_startup_ports(merged))

        threading.Thread(target=scan_and_connect, daemon=True).start()

    def _finish_startup_ports(self, merged):
        self.port_combo["values"] = merged
        if not merged:
            self.port_var.set("")
            return
        self.port_var.set(merged[0])
        if not self.is_running and os.access(merged[0], os.R_OK | os.W_OK):
            self._toggle_connection(skip_refresh=True)

    def _setup_styles(self):
        style = ttk.Style()
        style.theme_use("clam")
        style.configure("TCombobox",
                        fieldbackground=self.BG_CARD,
                        background=self.BG_CARD,
                        foreground=self.INK,
                        bordercolor=self.BORDER,
                        arrowcolor=self.VIOLET,
                        font=self.F_LABEL_BOLD)

    def _make_card(self, parent, padx=12, pady=10, bg=None, accent_top=None):
        card_bg = bg or self.BG_CARD
        outer = tk.Frame(parent, bg=self.BORDER, padx=1, pady=1)
        if accent_top:
            tk.Frame(outer, bg=accent_top, height=3).pack(fill="x", side="top")
        inner = tk.Frame(outer, bg=card_bg, padx=padx, pady=pady)
        inner.pack(fill="both", expand=True)
        return outer, inner

    def _make_btn(self, parent, text, command, bg=None, fg=None, font_spec=None, padx=10, pady=3, border=None):
        btn_bg = bg or self.BG_CARD
        btn_fg = fg or self.INK
        return tk.Button(
            parent,
            text=text,
            command=command,
            bg=btn_bg,
            fg=btn_fg,
            activebackground=btn_bg,
            activeforeground=btn_fg,
            font=font_spec or self.F_BTN,
            relief="flat",
            bd=0,
            highlightbackground=border or self.BORDER,
            highlightthickness=1,
            padx=padx,
            pady=pady,
            cursor="hand2"
        )

    def _build_pwm_square_wave(self, t_list, pwm_list):
        if not t_list or not pwm_list:
            return [], []
        sq_t = []
        sq_y = []
        n = len(t_list)
        for i in range(n):
            t0 = t_list[i]
            t1 = t_list[i + 1] if i + 1 < n else t0 + 0.05
            dt = max(t1 - t0, 0.01)
            pwm_val = pwm_list[i]
            duty = min(1.0, abs(pwm_val) / 255.0)
            amp = float(pwm_val) if pwm_val != 0 else 0.0
            t_high_end = t0 + dt * duty

            if amp == 0.0 or duty <= 0.0:
                sq_t.extend([t0, t1])
                sq_y.extend([0.0, 0.0])
            elif duty >= 0.999:
                sq_t.extend([t0, t1])
                sq_y.extend([amp, amp])
            else:
                sq_t.extend([t0, t0, t_high_end, t_high_end, t1])
                sq_y.extend([0.0, amp, amp, 0.0, 0.0])
        return sq_t, sq_y

    def _seed_initial_plot(self):
        self.t_data.clear()
        for dq in self.series_data.values():
            dq.clear()
        self.window_start_sec = 0.0
        sp_init = float(self.sp_slider_var.get()) if hasattr(self, "sp_slider_var") else 750.0
        for sec in (0.0, 0.05):
            self.t_data.append(sec)
            self.series_data["Setpoint"].append(sp_init)
            self.series_data["RPM"].append(0.0)
            self.series_data["PWM"].append(0.0)
            self.series_data["PWM Kotak"].append(0.0)
            self.series_data["P"].append(0.0)
            self.series_data["I"].append(0.0)
            self.series_data["D"].append(0.0)
            self.series_data["PID"].append(0.0)
            self.series_data["Voltage"].append(0.0)
            self.series_data["Error"].append(sp_init)
        self._redraw_plot(force_draw=True)

    def _sync_canvas_to_frame(self):
        if not hasattr(self, "chart_frame"):
            return
        w = self.chart_frame.winfo_width() - 12
        h = self.chart_frame.winfo_height() - 12
        if w > 100 and h > 100:
            dpi = self.fig.get_dpi()
            self.fig.set_size_inches(w / dpi, h / dpi, forward=True)
            self.canvas.get_tk_widget().config(width=w, height=h)

    def _build_ui(self):
        banner = tk.Frame(self.root, bg=self.HEADER_BG, padx=16, pady=10)
        banner.pack(fill="x", side="top")

        brand_row = tk.Frame(banner, bg=self.HEADER_BG)
        brand_row.pack(fill="x")

        icon_box = tk.Frame(brand_row, bg=self.VIOLET, width=38, height=38)
        icon_box.pack(side="left", padx=(0, 10))
        icon_box.pack_propagate(False)
        tk.Label(icon_box, text="◈", bg=self.VIOLET, fg="#ffffff",
                 font=pick_font(self.root, ["DejaVu Sans", "Ubuntu"], 18, "bold")).pack(expand=True)

        title_col = tk.Frame(brand_row, bg=self.HEADER_BG)
        title_col.pack(side="left", fill="x", expand=True)
        tk.Label(title_col, text="PID Studio · Arduino Due Closed-Loop Control (Linux)",
                 bg=self.HEADER_BG, fg="#ffffff", font=self.F_TITLE).pack(anchor="w")
        tk.Label(title_col, text="Real-Time DC Motor Velocity Control, Multi-Channel Telemetry & Serial Diagnostics",
                 bg=self.HEADER_BG, fg="#e0e7ff", font=self.F_SUB).pack(anchor="w")

        ctrl_bar = tk.Frame(brand_row, bg=self.HEADER_CARD, padx=10, pady=5)
        ctrl_bar.pack(side="right")

        tk.Label(ctrl_bar, text="Port:", bg=self.HEADER_CARD, fg="#c7d2fe",
                 font=self.F_LABEL_BOLD).pack(side="left", padx=(0, 5))

        self.port_var = tk.StringVar()
        self.port_combo = ttk.Combobox(ctrl_bar, textvariable=self.port_var, width=16, state="readonly", font=self.F_LABEL_BOLD)
        self.port_combo.pack(side="left", padx=(0, 5), ipady=1)

        self._make_btn(ctrl_bar, "↻", self._refresh_ports,
                       bg="#4f46e5", fg="#ffffff", padx=8, pady=2, border="#6366f1").pack(side="left", padx=(0, 5))

        self.btn_connect = self._make_btn(
            ctrl_bar, "⚡ Connect", self._toggle_connection,
            bg="#10b981", fg="#ffffff", padx=10, pady=2, border="#059669"
        )
        self.btn_connect.pack(side="left", padx=(0, 6))

        self.lbl_status_pill = tk.Label(
            ctrl_bar, text="● Disconnected · 115200",
            bg=self.AMBER_BG, fg=self.AMBER_FG,
            font=self.F_LABEL_BOLD, padx=8, pady=2
        )
        self.lbl_status_pill.pack(side="left", padx=(0, 5))

        # Indikator TX / Konfirmasi Firmware (ACK)
        self.lbl_tx_ack_pill = tk.Label(
            ctrl_bar, text="TX/ACK: Idle",
            bg="#e2e8f0", fg=self.MUTED,
            font=self.F_MONO_SM, padx=8, pady=2
        )
        self.lbl_tx_ack_pill.pack(side="left", padx=(0, 5))

        self.lbl_event_pill = tk.Label(
            ctrl_bar, text="Ready",
            bg="#eef2ff", fg=self.VIOLET,
            font=self.F_MONO_SM, padx=8, pady=2
        )
        self.lbl_event_pill.pack(side="left")

        # Main Page Container
        page = tk.Frame(self.root, bg=self.BG_APP, padx=16, pady=8)
        page.pack(fill="both", expand=True)

        # ================= SETPOINT & PID TUNING =================
        tune_outer, tune_card = self._make_card(page, padx=12, pady=8, accent_top=self.VIOLET)
        tune_outer.pack(fill="x", pady=(0, 8))

        t_head = tk.Frame(tune_card, bg=self.BG_CARD)
        t_head.pack(fill="x", pady=(0, 5))
        tk.Label(t_head, text="◈ Setpoint & PID Tuning", bg=self.BG_CARD,
                 fg=self.INK, font=self.F_SEC_TITLE).pack(side="left")

        t_right_ctrl = tk.Frame(t_head, bg=self.BG_CARD)
        t_right_ctrl.pack(side="right")

        self.auto_send_var = tk.BooleanVar(value=True)
        tk.Checkbutton(
            t_right_ctrl,
            text="Auto-send while sliding",
            variable=self.auto_send_var,
            bg=self.BG_CARD,
            fg=self.INK,
            selectcolor=self.VIOLET_TINT,
            activebackground=self.BG_CARD,
            activeforeground=self.VIOLET,
            font=self.F_LABEL_BOLD,
            cursor="hand2"
        ).pack(side="left", padx=(0, 8))

        self._make_btn(t_right_ctrl, "▷ Kirim SP & PID", self._send_sp_and_pid,
                       bg=self.VIOLET, fg="#ffffff", padx=10, pady=2).pack(side="left", padx=(0, 5))
        self._make_btn(t_right_ctrl, "≋ Mode Halus", self._apply_smooth_preset,
                       bg=self.SKY_TINT, fg=self.SKY, padx=9, pady=2).pack(side="left", padx=(0, 5))
        self._make_btn(t_right_ctrl, "⊗ Stop Motor (SP = 0)", self._send_stop,
                       bg=self.RED, fg="#ffffff", padx=10, pady=2).pack(side="left")

        tune_grid = tk.Frame(tune_card, bg=self.BG_CARD)
        tune_grid.pack(fill="x", pady=(0, 5))
        for col_i in range(4):
            tune_grid.columnconfigure(col_i, weight=1, uniform="sliders")

        self.sp_slider_var = tk.DoubleVar(value=750.0)
        self.kp_var = tk.DoubleVar(value=1.85)
        self.ki_var = tk.DoubleVar(value=0.62)
        self.kd_var = tk.DoubleVar(value=0.085)

        self._add_compact_slider(
            tune_grid, "Setpoint RPM", self.sp_slider_var, -1000.0, 1000.0, 10.0,
            "-1000", "1000", "{:.0f}", 0, 0, self.VIOLET, self.VIOLET_TINT,
            self._on_sp_slider_change, self._on_sp_slider_release
        )
        self._add_compact_slider(
            tune_grid, "Kp (Proportional)", self.kp_var, 0.00, 5.00, 0.01,
            "0.00", "5.00", "{:.2f}", 0, 1, self.BLUE, self.BLUE_TINT,
            self._on_pid_slider_change, self._on_pid_slider_release
        )
        self._add_compact_slider(
            tune_grid, "Ki (Integral)", self.ki_var, 0.00, 5.00, 0.01,
            "0.00", "5.00", "{:.2f}", 0, 2, self.AMBER, self.AMBER_BG,
            self._on_pid_slider_change, self._on_pid_slider_release
        )
        self._add_compact_slider(
            tune_grid, "Kd (Derivative)", self.kd_var, 0.000, 0.500, 0.005,
            "0.000", "0.500", "{:.3f}", 0, 3, self.PINK, self.PINK_TINT,
            self._on_pid_slider_change, self._on_pid_slider_release
        )

        preset_row = tk.Frame(tune_card, bg=self.BG_SOFT, padx=10, pady=4,
                              highlightbackground=self.BORDER_SOFT, highlightthickness=1)
        preset_row.pack(fill="x")
        tk.Label(preset_row, text="Preset Setpoint:", bg=self.BG_SOFT,
                 fg=self.MUTED, font=self.F_LABEL_BOLD).pack(side="left", padx=(0, 8))

        self.preset_btns = {}
        for val in [-1000, -500, 500, 750, 1000]:
            is_def = (val == 750)
            b = self._make_btn(
                preset_row, f"{val} RPM", lambda v=val: self._send_sp_preset(v),
                bg=self.VIOLET if is_def else self.BG_CARD,
                fg="#ffffff" if is_def else self.INK,
                font_spec=self.F_MONO_SM, padx=9, pady=2
            )
            b.pack(side="left", padx=(0, 5))
            self.preset_btns[val] = b

        # ================= LIVE DIAGNOSTIC & PROBLEM ANALYZER BAR =================
        diag_outer = tk.Frame(page, bg=self.BORDER, padx=1, pady=1)
        diag_outer.pack(fill="x", pady=(0, 8))
        self.diag_bar = tk.Frame(diag_outer, bg=self.AMBER_BG, padx=12, pady=6)
        self.diag_bar.pack(fill="x")

        self.lbl_diag_badge = tk.Label(
            self.diag_bar, text="⚠ PERHATIAN", bg="#f59e0b", fg="#ffffff",
            font=self.F_MONO_SM, padx=8, pady=2
        )
        self.lbl_diag_badge.pack(side="left", padx=(0, 10))

        self.var_diag_summary = tk.StringVar(
            value="Port belum terhubung (Disconnected) — klik Connect atau periksa kabel USB Arduino Due (/dev/ttyACM*)."
        )
        self.lbl_diag_text = tk.Label(
            self.diag_bar, textvariable=self.var_diag_summary,
            bg=self.AMBER_BG, fg=self.AMBER_FG, font=self.F_LABEL_BOLD, anchor="w"
        )
        self.lbl_diag_text.pack(side="left", fill="x", expand=True)

        self._make_btn(
            self.diag_bar, "🔍 Analisa Masalah Lengkap", self._open_problem_analyzer,
            bg=self.VIOLET, fg="#ffffff", font_spec=self.F_LABEL_BOLD, padx=10, pady=2, border="#6d28d9"
        ).pack(side="right")

        # ================= SIMULINK LIGHT SCOPE TELEMETRY SECTION =================
        scope_outer = tk.Frame(page, bg=self.SCOPE_BORDER, padx=1, pady=1)
        scope_outer.pack(fill="both", expand=True, pady=(0, 8))
        tk.Frame(scope_outer, bg=self.SKY, height=3).pack(fill="x", side="top")

        scope_shell = tk.Frame(scope_outer, bg=self.SCOPE_CHROME)
        scope_shell.pack(fill="both", expand=True)

        # 1. Simulink Scope Top Toolbar
        s_toolbar = tk.Frame(scope_shell, bg=self.SCOPE_CHROME, padx=12, pady=5)
        s_toolbar.pack(fill="x")

        title_badge = tk.Frame(s_toolbar, bg=self.SKY_TINT, padx=7, pady=2)
        title_badge.pack(side="left", padx=(0, 7))
        tk.Label(title_badge, text="Scope", bg=self.SKY_TINT, fg=self.SKY, font=self.F_LABEL_BOLD).pack()

        tk.Label(s_toolbar, text="Real-Time Multi-Channel Telemetry",
                 bg=self.SCOPE_CHROME, fg=self.INK, font=self.F_SEC_TITLE).pack(side="left")

        r_btns = tk.Frame(s_toolbar, bg=self.SCOPE_CHROME)
        r_btns.pack(side="right")

        self.btn_layout_mode = self._make_btn(
            r_btns, "▤ Layout: 2 Subplots", self._toggle_scope_layout,
            bg=self.VIOLET_TINT, fg=self.VIOLET, font_spec=self.F_LABEL_BOLD, padx=9, pady=2, border="#ddd6fe"
        )
        self.btn_layout_mode.pack(side="left", padx=(0, 8))

        self.btn_auto_stop = self._make_btn(
            r_btns, "⏹ Auto Stop: ON", self._toggle_auto_stop,
            bg=self.VIOLET_TINT, fg=self.VIOLET, font_spec=self.F_LABEL_BOLD, padx=9, pady=2, border="#ddd6fe"
        )
        self.btn_auto_stop.pack(side="left", padx=(0, 5))

        self.btn_stop_plot = self._make_btn(
            r_btns, "⏸ Stop Grafik", self._toggle_plot_pause,
            bg=self.AMBER_BG, fg=self.AMBER_FG, font_spec=self.F_LABEL_BOLD, padx=9, pady=2, border="#fde68a"
        )
        self.btn_stop_plot.pack(side="left", padx=(0, 5))

        self._make_btn(r_btns, "↻ Clear Plot", self._clear_plots,
                       bg=self.RED_TINT, fg=self.RED, font_spec=self.F_LABEL_BOLD, padx=9, pady=2, border="#fecdd3").pack(side="left")

        # 2. Simulink Axis & Zoom Ribbon
        axis_bar = tk.Frame(scope_shell, bg=self.BG_CARD, padx=12, pady=4,
                            highlightbackground=self.BORDER_SOFT, highlightthickness=1)
        axis_bar.pack(fill="x")

        tk.Label(axis_bar, text="Window (s):", bg=self.BG_CARD,
                 fg=self.INK, font=self.F_LABEL_BOLD).pack(side="left", padx=(0, 4))
        self.time_win_var = tk.StringVar(value="10.0")
        self.time_win_combo = ttk.Combobox(
            axis_bar, textvariable=self.time_win_var, width=5, state="readonly",
            values=["1.0", "2.0", "5.0", "10.0", "20.0", "30.0", "Full"],
            font=self.F_LABEL_BOLD
        )
        self.time_win_combo.pack(side="left", padx=(0, 8), ipady=1)
        self.time_win_combo.bind("<<ComboboxSelected>>", lambda _e: self._on_time_win_changed())

        # Kontrol Y Plot 1
        tk.Label(axis_bar, text="Y1:", bg=self.BG_CARD,
                 fg=self.VIOLET, font=self.F_LABEL_BOLD).pack(side="left", padx=(0, 3))
        self.ymin1_var = tk.StringVar(value="Auto")
        self.ymax1_var = tk.StringVar(value="Auto")
        self.entry_ymin1 = tk.Entry(axis_bar, textvariable=self.ymin1_var, width=6,
                                    font=self.F_MONO_SM, bg=self.BG_SOFT, fg=self.INK,
                                    relief="flat", highlightbackground=self.BORDER, highlightthickness=1)
        self.entry_ymin1.pack(side="left", ipady=2)
        tk.Label(axis_bar, text="–", bg=self.BG_CARD, fg=self.MUTED, font=self.F_MONO_SM).pack(side="left", padx=1)
        self.entry_ymax1 = tk.Entry(axis_bar, textvariable=self.ymax1_var, width=6,
                                    font=self.F_MONO_SM, bg=self.BG_SOFT, fg=self.INK,
                                    relief="flat", highlightbackground=self.BORDER, highlightthickness=1)
        self.entry_ymax1.pack(side="left", padx=(0, 6), ipady=2)

        # Kontrol Y Plot 2
        tk.Label(axis_bar, text="Y2:", bg=self.BG_CARD,
                 fg=self.TEAL, font=self.F_LABEL_BOLD).pack(side="left", padx=(0, 3))
        self.ymin2_var = tk.StringVar(value="Auto")
        self.ymax2_var = tk.StringVar(value="Auto")
        self.entry_ymin2 = tk.Entry(axis_bar, textvariable=self.ymin2_var, width=6,
                                    font=self.F_MONO_SM, bg=self.BG_SOFT, fg=self.INK,
                                    relief="flat", highlightbackground=self.BORDER, highlightthickness=1)
        self.entry_ymin2.pack(side="left", ipady=2)
        tk.Label(axis_bar, text="–", bg=self.BG_CARD, fg=self.MUTED, font=self.F_MONO_SM).pack(side="left", padx=1)
        self.entry_ymax2 = tk.Entry(axis_bar, textvariable=self.ymax2_var, width=6,
                                    font=self.F_MONO_SM, bg=self.BG_SOFT, fg=self.INK,
                                    relief="flat", highlightbackground=self.BORDER, highlightthickness=1)
        self.entry_ymax2.pack(side="left", padx=(0, 4), ipady=2)

        self._make_btn(axis_bar, "Set Y", self._apply_manual_y,
                       bg=self.BLUE_TINT, fg=self.BLUE, padx=7, pady=2, border="#bfdbfe").pack(side="left", padx=(0, 8))

        self._make_btn(axis_bar, "Zoom +", lambda: self._step_zoom(0.75),
                       bg=self.BG_SOFT, fg=self.INK, padx=6, pady=2).pack(side="left", padx=(0, 2))
        self._make_btn(axis_bar, "Zoom -", lambda: self._step_zoom(1.35),
                       bg=self.BG_SOFT, fg=self.INK, padx=6, pady=2).pack(side="left", padx=(0, 4))
        self._make_btn(axis_bar, "⛶ Reset", self._reset_chart_view,
                       bg=self.VIOLET_TINT, fg=self.VIOLET, padx=7, pady=2, border="#ddd6fe").pack(side="left")

        for ent in (self.entry_ymin1, self.entry_ymax1, self.entry_ymin2, self.entry_ymax2):
            ent.bind("<Return>", lambda _e: self._apply_manual_y())

        # 3. Main Scope Workspace
        workspace = tk.Frame(scope_shell, bg=self.SCOPE_CANVAS)
        workspace.pack(fill="both", expand=True)
        workspace.columnconfigure(0, weight=0, minsize=305)
        workspace.columnconfigure(1, weight=1)
        workspace.rowconfigure(0, weight=1)

        sig_panel = tk.Frame(workspace, bg=self.SCOPE_SIDEBAR, width=305,
                             highlightbackground=self.BORDER_SOFT, highlightthickness=1)
        sig_panel.grid(row=0, column=0, sticky="nsew")
        sig_panel.grid_propagate(False)

        sp_head = tk.Frame(sig_panel, bg=self.SCOPE_CHROME, padx=8, pady=4)
        sp_head.pack(fill="x")
        tk.Label(sp_head, text="Signals (Klik P1/P2 pindah plot)", bg=self.SCOPE_CHROME,
                 fg=self.MUTED, font=self.F_LABEL_BOLD).pack(side="left")

        quick_sel = tk.Frame(sp_head, bg=self.SCOPE_CHROME)
        quick_sel.pack(side="right")
        tk.Button(quick_sel, text="Def", command=self._set_default_channels,
                  bg=self.VIOLET_TINT, fg=self.VIOLET, font=self.F_MONO_XS,
                  relief="flat", bd=0, padx=5, pady=1, cursor="hand2").pack(side="left", padx=(0, 2))
        tk.Button(quick_sel, text="Off", command=self._set_all_channels_off,
                  bg="#e2e8f0", fg=self.MUTED, font=self.F_MONO_XS,
                  relief="flat", bd=0, padx=5, pady=1, cursor="hand2").pack(side="left")

        sig_list_wrap = tk.Frame(sig_panel, bg=self.SCOPE_SIDEBAR, padx=6, pady=2)
        sig_list_wrap.pack(fill="both", expand=True)

        for name, color, _, _, default_on, grp in self.channel_specs:
            var = tk.BooleanVar(value=default_on)
            self.channel_vars[name] = var
            live_var = tk.StringVar(value="0.00")
            self.channel_live_vars[name] = live_var

            row = tk.Frame(
                sig_list_wrap,
                bg=self.SCOPE_ROW_ACTIVE if default_on else self.SCOPE_SIDEBAR,
                padx=7, pady=2, cursor="hand2",
                highlightbackground=color if default_on else self.BORDER_SOFT,
                highlightthickness=1
            )
            row.pack(fill="x", pady=1)

            swatch = tk.Frame(row, bg=color if default_on else "#cbd5e1", width=9, height=9)
            swatch.pack(side="left", padx=(0, 5))

            p_bg = self.VIOLET_TINT if grp == 1 else self.TEAL_TINT
            p_fg = self.VIOLET if grp == 1 else self.TEAL
            plot_btn = tk.Label(
                row, text=f"P{grp}", bg=p_bg, fg=p_fg,
                font=self.F_MONO_XS, padx=5, pady=0, cursor="hand2"
            )
            plot_btn.pack(side="left", padx=(0, 6))
            plot_btn.bind("<Button-1>", lambda _e, n=name: self._cycle_channel_plot(n))

            name_lbl = tk.Label(
                row, text=name,
                bg=row["bg"],
                fg=self.INK if default_on else self.SUBTLE,
                font=self.F_LABEL_BOLD
            )
            name_lbl.pack(side="left")

            val_lbl = tk.Label(
                row, textvariable=live_var,
                bg=row["bg"],
                fg=color if default_on else self.SUBTLE,
                font=self.F_MONO_SM
            )
            val_lbl.pack(side="right")

            for widget in (row, swatch, name_lbl, val_lbl):
                widget.bind("<Button-1>", lambda _e, n=name: self._toggle_channel(n))

            self.channel_row_widgets[name] = (row, swatch, plot_btn, name_lbl, val_lbl, color)

        tk.Label(sig_panel, text="P1: Plot Atas · P2: Plot Bawah · Klik nama: ON/OFF",
                 bg=self.SCOPE_CHROME, fg=self.MUTED, font=self.F_MONO_XS, pady=2).pack(fill="x", side="bottom")

        self.chart_frame = tk.Frame(workspace, bg=self.SCOPE_CANVAS, padx=6, pady=6)
        self.chart_frame.grid(row=0, column=1, sticky="nsew")

        self.fig = Figure(figsize=(10.5, 3.4), dpi=100, facecolor=self.SCOPE_CANVAS)
        self.canvas = FigureCanvasTkAgg(self.fig, master=self.chart_frame)
        self.canvas.get_tk_widget().configure(bg=self.SCOPE_CANVAS, highlightthickness=0)
        self.canvas.get_tk_widget().pack(fill="both", expand=True)
        self._last_canvas_size = (0, 0)

        def _on_frame_configure(event):
            w = event.width - 12
            h = event.height - 12
            if w > 100 and h > 100:
                if abs(w - self._last_canvas_size[0]) > 4 or abs(h - self._last_canvas_size[1]) > 4:
                    self._last_canvas_size = (w, h)
                    dpi = self.fig.get_dpi()
                    self.fig.set_size_inches(w / dpi, h / dpi, forward=True)
                    self.canvas.get_tk_widget().config(width=w, height=h)
                    self._redraw_plot(force_draw=True)

        self.chart_frame.bind("<Configure>", _on_frame_configure)

        self._init_scope_axes()

        # 4. Scope Footer
        c_foot = tk.Frame(scope_shell, bg=self.SCOPE_CHROME, padx=12, pady=4,
                          highlightbackground=self.BORDER_SOFT, highlightthickness=1)
        c_foot.pack(fill="x")

        self.legend_bar = tk.Frame(c_foot, bg=self.SCOPE_CHROME)
        self.legend_bar.pack(side="left", fill="x", expand=True)
        self._rebuild_footer_legend()

        foot_right = tk.Frame(c_foot, bg=self.SCOPE_CHROME)
        foot_right.pack(side="right")
        self.lbl_live_badge = tk.Label(foot_right, text="Live · Auto-Scroll", bg=self.GREEN_BG, fg=self.GREEN_FG,
                                       font=self.F_LABEL_BOLD, padx=8, pady=2)
        self.lbl_live_badge.pack(side="left", padx=(0, 8))
        self.lbl_window_info = tk.Label(foot_right, text="Window: 10.0 s · 0 pts",
                                        bg=self.SCOPE_CHROME, fg=self.MUTED, font=self.F_MONO_SM)
        self.lbl_window_info.pack(side="left", padx=(0, 6))
        self.lbl_mcu_stamp = tk.Label(foot_right, text="· MCU: 0 ms",
                                      bg=self.SCOPE_CHROME, fg=self.INK, font=self.F_MONO_SM)
        self.lbl_mcu_stamp.pack(side="left")

        # ================= LOWER SECTIONS =================
        self.var_sp = tk.StringVar(value="0.0")
        self.var_rpm = tk.StringVar(value="0.0")
        self.var_err = tk.StringVar(value="0.0")
        self.var_pwm_pct = tk.StringVar(value="0.0%")
        self.var_pwm_raw = tk.StringVar(value="0 / 255")

        self.var_p_term = tk.StringVar(value="0.00")
        self.var_i_term = tk.StringVar(value="0.00")
        self.var_d_term = tk.StringVar(value="0.00")
        self.var_pid_sum = tk.StringVar(value="0.00")
        self.var_volt = tk.StringVar(value="0.00 V")

        self.var_kp_val = tk.StringVar(value="1.85")
        self.var_ki_val = tk.StringVar(value="0.62")
        self.var_kd_val = tk.StringVar(value="0.085")
        self.var_pid_summary = tk.StringVar(value="1.85 / 0.62 / 0.085")
        self.var_last_event = tk.StringVar(value="READY")

        kpi_strip = tk.Frame(page, bg=self.BG_APP)
        kpi_strip.pack(fill="x", pady=(0, 8))
        for col_i in range(4):
            kpi_strip.columnconfigure(col_i, weight=1, uniform="kpi")

        self._add_kpi_card(kpi_strip, "Setpoint Target", self.var_sp, "RPM",
                           "Commanded target speed", self.VIOLET, self.VIOLET_TINT, 0)
        self._add_kpi_card(kpi_strip, "Actual RPM", self.var_rpm, "RPM",
                           "Encoder feedback speed", self.SKY, self.SKY_TINT, 1)
        self._add_kpi_card(kpi_strip, "RPM Error (SP - ACT)", self.var_err, "RPM",
                           "Steady-state tracking delta", self.RED, self.RED_TINT, 2)
        self._add_pwm_kpi_card(kpi_strip, 3)

        det_outer, det_card = self._make_card(page, padx=12, pady=8, accent_top=self.TEAL)
        det_outer.pack(fill="x")

        d_head = tk.Frame(det_card, bg=self.BG_CARD)
        d_head.pack(fill="x", pady=(0, 6))
        tk.Label(d_head, text="◈ Detailed Telemetry", bg=self.BG_CARD,
                 fg=self.INK, font=self.F_SEC_TITLE).pack(side="left")
        tk.Label(d_head, text="Live controller internals & serial diagnostics",
                 bg=self.BG_CARD, fg=self.MUTED, font=self.F_SUB).pack(side="right")

        det_grid = tk.Frame(det_card, bg=self.BG_CARD)
        det_grid.pack(fill="x")
        for col_i in range(5):
            det_grid.columnconfigure(col_i, weight=1, uniform="detail")

        detail_cards = [
            ("P Term", self.var_p_term, self.BLUE, self.BLUE_TINT, 0, 0),
            ("I Term", self.var_i_term, self.AMBER, self.AMBER_BG, 0, 1),
            ("D Term", self.var_d_term, self.PINK, self.PINK_TINT, 0, 2),
            ("Total PID (P+I+D)", self.var_pid_sum, self.VIOLET, self.VIOLET_TINT, 0, 3),
            ("Motor Voltage", self.var_volt, "#16a34a", self.GREEN_BG, 0, 4),

            ("Active Kp", self.var_kp_val, self.INK, self.BG_SOFT, 1, 0),
            ("Active Ki", self.var_ki_val, self.INK, self.BG_SOFT, 1, 1),
            ("Active Kd", self.var_kd_val, self.INK, self.BG_SOFT, 1, 2),
            ("Kp / Ki / Kd", self.var_pid_summary, self.INK, self.BG_SOFT, 1, 3),
            ("Last Event", self.var_last_event, self.SKY, self.SKY_TINT, 1, 4),
        ]

        for label, tvar, dot_color, tile_bg, r, c in detail_cards:
            self._add_detail_tile(det_grid, label, tvar, dot_color, tile_bg, r, c, total_cols=5)

    # ================= ANALISA MASALAH & DIAGNOSTIK (PRIORITAS KEPARAHAN) =================
    def _run_diagnostics(self):
        issues = []
        metrics = {
            "samples": len(self.logged_rows),
            "bad_frames": self._bad_frames,
            "dropped_frames": self._dropped_frames,
            "tx_fails": self._tx_fail_count,
            "overshoot_pct": 0.0,
            "rms_error": 0.0,
            "steady_error": 0.0,
            "oscillations": 0,
            "pwm_sat_pct": 0.0,
        }

        if not self.is_running:
            issues.append((
                "PERHATIAN",
                "Koneksi Serial Terputus",
                "Dashboard belum terhubung ke Arduino Due.",
                "Pilih port /dev/ttyACM* atau /dev/ttyUSB* lalu klik tombol Connect."
            ))
            return "PERHATIAN", issues, metrics

        if self._tx_fail_count > 0:
            issues.append((
                "KRITIS",
                f"Kegagalan Pengiriman Perintah ({self._tx_fail_count}x TX Error)",
                f"Gagal menulis ke port serial: {self._last_tx_error or 'Write timeout / I/O error'}.",
                "Periksa koneksi kabel USB dan pastikan port serial tidak terkunci proses lain."
            ))

        if self._unconfirmed_cmd_warn:
            issues.append((
                "PERHATIAN",
                "Perintah Belum Dikonfirmasi Firmware (No ACK)",
                self._unconfirmed_cmd_warn,
                "Pastikan firmware Arduino Due memproses perintah SP:/PID:/STOP dan memantulkan nilai/event di telemetri."
            ))

        now_ts = datetime.now().timestamp()
        if self._last_rx_time > 0 and (now_ts - self._last_rx_time) > 1.5:
            issues.append((
                "KRITIS",
                "Data Serial Macet (Timeout > 1.5 detik)",
                "Port terbuka tetapi Arduino Due berhenti mengirim paket telemetri 13-kolom.",
                "Periksa apakah MCU hang, baudrate bukan 115200, atau kabel USB longgar."
            ))

        if self._dropped_frames > 0:
            issues.append((
                "PERHATIAN",
                f"Antrean Serial Overload ({self._dropped_frames} paket lama dibuang)",
                f"Laju data masuk melebihi kapasitas antrean ({self.QUEUE_MAX_SIZE} slot); strategi drop-oldest aktif.",
                "Naikkan interval pengiriman Serial.println() di Arduino Due (misal 20–50 ms)."
            ))

        if self._bad_frames >= 5:
            issues.append((
                "PERHATIAN",
                f"Paket Serial Korup ({self._bad_frames} baris)",
                "Ditemukan baris serial yang tidak sesuai format 13 kolom CSV.",
                "Pastikan firmware Arduino mencetak tepat 13 nilai dipisah koma dan akhiri dengan println()."
            ))

        n = len(self.t_data)
        if n >= 10 and len(self.logged_rows) >= 5:
            tail = min(n, 150)
            sp_arr = list(self.series_data["Setpoint"])[-tail:]
            rpm_arr = list(self.series_data["RPM"])[-tail:]
            err_arr = list(self.series_data["Error"])[-tail:]
            pwm_arr = list(self.series_data["PWM"])[-tail:]

            latest_sp = sp_arr[-1]
            latest_rpm = rpm_arr[-1]

            rms_err = (sum(e * e for e in err_arr) / len(err_arr)) ** 0.5
            steady_err = sum(err_arr[-min(20, len(err_arr)):]) / min(20, len(err_arr))
            sat_count = sum(1 for p in pwm_arr if abs(p) >= 250)
            sat_pct = (sat_count / len(pwm_arr)) * 100.0

            metrics["rms_error"] = rms_err
            metrics["steady_error"] = steady_err
            metrics["pwm_sat_pct"] = sat_pct

            recent_n = min(25, tail)
            avg_abs_pwm = sum(abs(p) for p in pwm_arr[-recent_n:]) / recent_n
            avg_abs_rpm = sum(abs(r) for r in rpm_arr[-recent_n:]) / recent_n
            if abs(latest_sp) >= 100 and avg_abs_pwm >= 80 and avg_abs_rpm < 5.0:
                issues.append((
                    "KRITIS",
                    "Motor Stall atau Sensor Encoder Tidak Terbaca",
                    f"PWM tinggi (rata-rata {avg_abs_pwm:.0f}/255) untuk target {latest_sp:.0f} RPM, namun pembacaan RPM tetap ~0.",
                    "Periksa catu daya motor driver (H-bridge), kabel fasa motor, dan pin interupsi encoder A/B."
                ))

            if abs(latest_sp) >= 150 and abs(latest_rpm) >= 50 and (latest_sp * latest_rpm) < 0:
                issues.append((
                    "KRITIS",
                    "Polaritas Motor atau Arah Encoder Terbalik (Positive Feedback)",
                    f"Setpoint {latest_sp:.0f} RPM tetapi motor berputar berlawanan arah ({latest_rpm:.0f} RPM).",
                    "Tukar kabel motor (+ / -) atau balik logika pembacaan channel A/B encoder pada Arduino Due."
                ))

            zero_crossings = 0
            for i in range(1, len(err_arr)):
                if abs(err_arr[i]) > 15 and abs(err_arr[i - 1]) > 15:
                    if (err_arr[i] > 0 > err_arr[i - 1]) or (err_arr[i] < 0 < err_arr[i - 1]):
                        zero_crossings += 1
            metrics["oscillations"] = zero_crossings
            if zero_crossings >= 8:
                issues.append((
                    "PERHATIAN",
                    f"Osilasi / Hunting Terdeteksi ({zero_crossings}x lintasan error)",
                    "Kecepatan motor berayun melewati Setpoint berulang kali.",
                    "Turunkan nilai Kp sebesar 25-40% atau naikkan sedikit Kd untuk meredam ayunan."
                ))

            if abs(latest_sp) >= 100:
                if latest_sp > 0:
                    peak_rpm = max(rpm_arr)
                    os_pct = max(0.0, ((peak_rpm - latest_sp) / latest_sp) * 100.0)
                else:
                    peak_rpm = min(rpm_arr)
                    os_pct = max(0.0, ((abs(peak_rpm) - abs(latest_sp)) / abs(latest_sp)) * 100.0)
                metrics["overshoot_pct"] = os_pct
                if os_pct > 20.0:
                    issues.append((
                        "PERHATIAN",
                        f"Overshoot Tinggi ({os_pct:.1f}%)",
                        f"Lonjakan kecepatan mencapai {peak_rpm:.1f} RPM saat target {latest_sp:.1f} RPM.",
                        "Kurangi Ki (mencegah integral windup) dan tambahkan sedikit Kd."
                    ))

            if sat_pct > 60.0 and abs(steady_err) > 40.0:
                issues.append((
                    "PERHATIAN",
                    f"Saturasi PWM ({sat_pct:.0f}% waktu di batas ±255)",
                    f"Output PWM mentok namun masih tersisa error {steady_err:+.1f} RPM.",
                    "Target Setpoint melebihi kapasitas tegangan suplai motor saat ini atau beban mekanik terlalu berat."
                ))
            elif abs(latest_sp) >= 50 and abs(steady_err) > max(25.0, abs(latest_sp) * 0.08) and sat_pct < 30.0:
                issues.append((
                    "PERHATIAN",
                    f"Steady-State Error Besar ({steady_err:+.1f} RPM)",
                    "Kecepatan motor berhenti stabil tetapi belum mencapai target Setpoint.",
                    "Naikkan nilai Ki secara bertahap (misal +0.10) untuk menghilangkan selisih tunak."
                ))
        else:
            issues.append((
                "INFO",
                "Menunggu Sampel Data",
                "Jumlah sampel masih sedikit untuk analisa respons transien.",
                "Biarkan sistem berjalan beberapa detik dengan Setpoint aktif."
            ))

        if not issues:
            return "NORMAL", [], metrics

        severity_order = {"KRITIS": 3, "PERHATIAN": 2, "INFO": 1}
        issues.sort(key=lambda x: severity_order.get(x[0], 0), reverse=True)
        top_sev = issues[0][0]
        return top_sev, issues, metrics

    def _refresh_diagnostic_banner(self):
        status, issues, metrics = self._run_diagnostics()
        if status == "KRITIS":
            bg, fg, badge_bg = self.RED_TINT, self.RED, self.RED
            badge_txt = "✖ KRITIS"
            msg = f"{issues[0][1]} — {issues[0][2]}"
        elif status == "PERHATIAN":
            bg, fg, badge_bg = self.AMBER_BG, self.AMBER_FG, "#f59e0b"
            badge_txt = "⚠ PERHATIAN"
            msg = f"{issues[0][1]} — {issues[0][2]}"
        elif status == "INFO":
            bg, fg, badge_bg = self.SKY_TINT, self.SKY, self.SKY
            badge_txt = "ℹ INFO"
            msg = f"{issues[0][1]} — {issues[0][2]}"
        else:
            bg, fg, badge_bg = self.GREEN_BG, self.GREEN_FG, "#16a34a"
            badge_txt = "✔ NORMAL"
            msg = (
                f"Sistem PID stabil · RMS Error: {metrics['rms_error']:.1f} RPM · "
                f"Overshoot: {metrics['overshoot_pct']:.1f}% · Saturasi PWM: {metrics['pwm_sat_pct']:.0f}%"
            )

        self.diag_bar.config(bg=bg)
        self.lbl_diag_badge.config(text=badge_txt, bg=badge_bg)
        self.lbl_diag_text.config(bg=bg, fg=fg)
        self.var_diag_summary.set(msg)

    def _open_problem_analyzer(self):
        status, issues, metrics = self._run_diagnostics()

        win = tk.Toplevel(self.root)
        win.title("Analisa Masalah & Diagnostik PID")
        win.geometry("700x540")
        win.configure(bg=self.BG_APP)
        win.transient(self.root)

        head = tk.Frame(win, bg=self.HEADER_BG, padx=16, pady=12)
        head.pack(fill="x")
        tk.Label(head, text="🔍 Laporan Analisa Masalah & Performa PID",
                 bg=self.HEADER_BG, fg="#ffffff", font=self.F_SEC_TITLE).pack(anchor="w")
        tk.Label(head, text=f"Status Tertinggi: {status} · Total Sampel: {metrics['samples']}",
                 bg=self.HEADER_BG, fg="#c7d2fe", font=self.F_SUB).pack(anchor="w")

        body = tk.Frame(win, bg=self.BG_APP, padx=14, pady=12)
        body.pack(fill="both", expand=True)

        m_frame = tk.Frame(body, bg=self.BG_CARD, padx=12, pady=10,
                           highlightbackground=self.BORDER, highlightthickness=1)
        m_frame.pack(fill="x", pady=(0, 10))
        tk.Label(m_frame, text="Ringkasan Metrik Transien, Antrean & Komunikasi",
                 bg=self.BG_CARD, fg=self.INK, font=self.F_LABEL_BOLD).pack(anchor="w", pady=(0, 6))

        m_text = (
            f"• RMS Error          : {metrics['rms_error']:.2f} RPM\n"
            f"• Steady-State Error : {metrics['steady_error']:+.2f} RPM\n"
            f"• Estimasi Overshoot : {metrics['overshoot_pct']:.1f} %\n"
            f"• Osilasi Lintasan   : {metrics['oscillations']} kali\n"
            f"• Saturasi PWM       : {metrics['pwm_sat_pct']:.1f} %\n"
            f"• Paket Korup / Drop : {metrics['bad_frames']} korup / {metrics['dropped_frames']} overload\n"
            f"• Kegagalan TX       : {metrics['tx_fails']} kali"
        )
        tk.Label(m_frame, text=m_text, justify="left", bg=self.BG_CARD,
                 fg=self.MUTED, font=self.F_MONO_SM).pack(anchor="w")

        txt_wrap = tk.Frame(body, bg=self.BG_CARD, highlightbackground=self.BORDER, highlightthickness=1)
        txt_wrap.pack(fill="both", expand=True)

        report_box = tk.Text(txt_wrap, wrap="word", bg=self.BG_CARD, fg=self.INK,
                             font=self.F_LABEL, padx=12, pady=10, relief="flat", bd=0)
        report_box.pack(fill="both", expand=True)

        if not issues:
            report_box.insert("end", "✔ TIDAK ADA MASALAH TERDETEKSI\n\n", "ok")
            report_box.insert(
                "end",
                "Respon motor mengikuti Setpoint dengan baik, tidak ditemukan tanda stall, "
                "polaritas terbalik, osilasi berlebih, kegagalan TX, maupun saturasi PWM berkepanjangan."
            )
        else:
            for idx, (sev, title, desc, fix) in enumerate(issues, 1):
                tag = "crit" if sev == "KRITIS" else ("warn" if sev == "PERHATIAN" else "info")
                report_box.insert("end", f"{idx}. [{sev}] {title}\n", tag)
                report_box.insert("end", f"   Penyebab : {desc}\n")
                report_box.insert("end", f"   Solusi   : {fix}\n\n")

        report_box.tag_config("crit", foreground=self.RED, font=self.F_LABEL_BOLD)
        report_box.tag_config("warn", foreground=self.AMBER_FG, font=self.F_LABEL_BOLD)
        report_box.tag_config("info", foreground=self.SKY, font=self.F_LABEL_BOLD)
        report_box.tag_config("ok", foreground=self.GREEN_FG, font=self.F_SEC_TITLE)
        report_box.config(state="disabled")

        foot = tk.Frame(body, bg=self.BG_APP)
        foot.pack(fill="x", pady=(10, 0))
        self._make_btn(foot, "Tutup", win.destroy, bg=self.VIOLET, fg="#ffffff", padx=14, pady=4).pack(side="right")

    # ================= SIMULINK LIGHT SCOPE HELPERS =================
    def _style_simulink_axis(self, ax, ylabel_text="", show_xlabel=True):
        ax.set_facecolor(self.SCOPE_CANVAS)
        ax.tick_params(colors=self.MUTED, labelsize=9.0)
        ax.grid(True, which="major", color=self.SCOPE_GRID_MAJ, linestyle="-", linewidth=0.5)
        ax.axhline(0, color="#94a3b8", linewidth=0.6, linestyle="-", alpha=0.6)
        ax.spines["top"].set_visible(False)
        ax.spines["right"].set_visible(False)
        ax.spines["left"].set_color(self.BORDER)
        ax.spines["bottom"].set_color(self.BORDER)
        if ylabel_text:
            ax.set_ylabel(ylabel_text, color=self.MUTED, fontsize=9.0, fontfamily=self.F_LABEL[0])
        if show_xlabel:
            ax.set_xlabel("Time (s)", color=self.MUTED, fontsize=9.0, fontfamily=self.F_LABEL[0])

    def _init_scope_axes(self):
        self.fig.clear()
        self.channel_lines.clear()

        if self.scope_layout_mode == "stacked":
            self.fig.subplots_adjust(left=0.055, right=0.985, top=0.95, bottom=0.12, hspace=0.18)
            self.ax = self.fig.add_subplot(2, 1, 1)
            self.ax2 = self.fig.add_subplot(2, 1, 2)
            self._style_simulink_axis(self.ax, "Plot 1 (P1)", show_xlabel=False)
            self._style_simulink_axis(self.ax2, "Plot 2 (P2)", show_xlabel=True)
            self.ax.tick_params(labelbottom=False)

            for name, color, linestyle, lw, default_on, _default_grp in self.channel_specs:
                is_on = self.channel_vars[name].get() if name in self.channel_vars else default_on
                grp = self.channel_plot_group.get(name, 1)
                target_ax = self.ax if grp == 1 else self.ax2
                line, = target_ax.plot([], [], linestyle, color=color, linewidth=lw,
                                       label=name, visible=is_on)
                self.channel_lines[name] = line
        else:
            self.fig.subplots_adjust(left=0.055, right=0.985, top=0.95, bottom=0.13)
            self.ax = self.fig.add_subplot(1, 1, 1)
            self.ax2 = None
            self._style_simulink_axis(self.ax, "Amplitude (Semua Plot)", show_xlabel=True)

            for name, color, linestyle, lw, default_on, _grp in self.channel_specs:
                is_on = self.channel_vars[name].get() if name in self.channel_vars else default_on
                line, = self.ax.plot([], [], linestyle, color=color, linewidth=lw,
                                     label=name, visible=is_on)
                self.channel_lines[name] = line

    def _toggle_scope_layout(self):
        if self.scope_layout_mode == "single":
            self.scope_layout_mode = "stacked"
            self.btn_layout_mode.config(text="▤ Layout: 2 Subplots", bg=self.VIOLET_TINT, fg=self.VIOLET)
        else:
            self.scope_layout_mode = "single"
            self.btn_layout_mode.config(text="▤ Layout: 1 Plot", bg=self.SKY_TINT, fg=self.SKY)
        self._init_scope_axes()
        self._redraw_plot(force_draw=True)

    def _cycle_channel_plot(self, name):
        cur_grp = self.channel_plot_group.get(name, 1)
        new_grp = 2 if cur_grp == 1 else 1
        self.channel_plot_group[name] = new_grp
        self.channel_vars[name].set(True)

        if new_grp == 2 and self.scope_layout_mode == "single":
            self.scope_layout_mode = "stacked"
            self.btn_layout_mode.config(text="▤ Layout: 2 Subplots", bg=self.VIOLET_TINT, fg=self.VIOLET)

        self._init_scope_axes()
        self._sync_channel_btns()
        self._rebuild_footer_legend()
        self._redraw_plot(force_draw=True)

    # ================= KONTROL AXIS & ZOOM =================
    def _sync_y_inputs(self, ymin1, ymax1, ymin2=None, ymax2=None):
        if self._syncing_axis_controls:
            return
        self._syncing_axis_controls = True
        try:
            if self.custom_ylim1 is None:
                self.ymin1_var.set(f"{ymin1:.1f}")
                self.ymax1_var.set(f"{ymax1:.1f}")
            if self.custom_ylim2 is None and ymin2 is not None and ymax2 is not None:
                self.ymin2_var.set(f"{ymin2:.1f}")
                self.ymax2_var.set(f"{ymax2:.1f}")
        finally:
            self._syncing_axis_controls = False

    def _on_time_win_changed(self):
        if self.t_data:
            self.window_start_sec = float(self.t_data[-1])
        else:
            self.window_start_sec = 0.0
        self._redraw_plot(force_draw=True)

    def _parse_y_pair(self, ymin_txt, ymax_txt, label_name):
        if ymin_txt.lower() == "auto" or ymax_txt.lower() == "auto":
            return None
        ymin = float(ymin_txt)
        ymax = float(ymax_txt)
        if ymax <= ymin:
            raise ValueError(f"Nilai atas ({label_name} Max) harus lebih besar dari nilai bawah ({label_name} Min).")
        return (ymin, ymax)

    def _apply_manual_y(self):
        try:
            lim1 = self._parse_y_pair(self.ymin1_var.get().strip(), self.ymax1_var.get().strip(), "Y1")
            lim2 = self._parse_y_pair(self.ymin2_var.get().strip(), self.ymax2_var.get().strip(), "Y2")
            self.custom_ylim1 = lim1
            self.custom_ylim2 = lim2
            if lim1 is None:
                self.ymin1_var.set("Auto")
                self.ymax1_var.set("Auto")
            if lim2 is None:
                self.ymin2_var.set("Auto")
                self.ymax2_var.set("Auto")
            if lim1 is None and lim2 is None:
                self.zoom_factor_y = 1.0
            self._redraw_plot(force_draw=True)
        except ValueError as e:
            messagebox.showwarning("Input Y Salah", str(e) if "Nilai atas" in str(e) else "Masukkan angka valid atau 'Auto' untuk Y1 dan Y2.")

    def _step_zoom(self, factor):
        self.zoom_factor_x = max(0.1, min(10.0, self.zoom_factor_x * factor))
        self.zoom_factor_y = max(0.1, min(10.0, self.zoom_factor_y * factor))
        if self.custom_ylim1 is not None:
            y0, y1 = self.custom_ylim1
            mid = 0.5 * (y0 + y1)
            half = max(0.5 * (y1 - y0) * factor, 0.5)
            self.custom_ylim1 = (mid - half, mid + half)
        if self.custom_ylim2 is not None:
            y0, y1 = self.custom_ylim2
            mid = 0.5 * (y0 + y1)
            half = max(0.5 * (y1 - y0) * factor, 0.5)
            self.custom_ylim2 = (mid - half, mid + half)
        self._redraw_plot(force_draw=True)

    def _reset_chart_view(self):
        self.zoom_factor_x = 1.0
        self.zoom_factor_y = 1.0
        self.custom_ylim1 = None
        self.custom_ylim2 = None
        if self.t_data:
            self.window_start_sec = float(self.t_data[-1])
        self._syncing_axis_controls = True
        try:
            self.ymin1_var.set("Auto")
            self.ymax1_var.set("Auto")
            self.ymin2_var.set("Auto")
            self.ymax2_var.set("Auto")
        finally:
            self._syncing_axis_controls = False
        self._redraw_plot(force_draw=True)

    def _toggle_auto_stop(self):
        self.auto_stop_enabled = not self.auto_stop_enabled
        if self.auto_stop_enabled:
            self.btn_auto_stop.config(text="⏹ Auto Stop: ON", bg=self.VIOLET_TINT, fg=self.VIOLET)
            if self.t_data:
                self.window_start_sec = float(self.t_data[-1])
        else:
            self.btn_auto_stop.config(text="⏹ Auto Stop: OFF", bg=self.BG_CARD, fg=self.MUTED)

    def _add_compact_slider(self, parent, title, variable, from_val, to_val, res,
                            min_txt, max_txt, fmt, r, c, accent, tint_bg,
                            on_live_change=None, on_release_change=None):
        box = tk.Frame(parent, bg=self.BG_CARD, highlightbackground=accent,
                       highlightthickness=1, padx=9, pady=5)
        box.grid(row=r, column=c, sticky="nsew", padx=(0, 8 if c < 3 else 0))

        top = tk.Frame(box, bg=self.BG_CARD)
        top.pack(fill="x")
        tk.Label(top, text=f"● {title}", bg=self.BG_CARD, fg=accent, font=self.F_LABEL_BOLD).pack(side="left")

        ctrl_grp = tk.Frame(top, bg=self.BG_CARD)
        ctrl_grp.pack(side="right")

        entry_var = tk.StringVar(value=fmt.format(variable.get()))

        def apply_value(val):
            clamped = max(from_val, min(to_val, round(val, 6)))
            variable.set(clamped)
            entry_var.set(fmt.format(clamped))
            slider._redraw()
            if on_live_change:
                on_live_change(clamped)
            if on_release_change:
                on_release_change(clamped)

        def step_val(delta):
            apply_value(float(variable.get()) + delta)

        def on_entry_commit(_event=None):
            try:
                typed = float(entry_var.get().strip())
                apply_value(typed)
            except ValueError:
                entry_var.set(fmt.format(variable.get()))

        tk.Button(
            ctrl_grp, text="-", command=lambda: step_val(-res),
            bg=tint_bg, fg=accent, font=self.F_MONO_SM, relief="flat",
            bd=0, width=2, cursor="hand2"
        ).pack(side="left", padx=(0, 2))

        val_entry = tk.Entry(
            ctrl_grp, textvariable=entry_var, width=6, justify="center",
            bg=tint_bg, fg=accent, font=self.F_MONO_SM, relief="flat", bd=1
        )
        val_entry.pack(side="left", ipady=1)
        val_entry.bind("<Return>", on_entry_commit)
        val_entry.bind("<FocusOut>", on_entry_commit)

        tk.Button(
            ctrl_grp, text="+", command=lambda: step_val(res),
            bg=tint_bg, fg=accent, font=self.F_MONO_SM, relief="flat",
            bd=0, width=2, cursor="hand2"
        ).pack(side="left", padx=(2, 0))

        def on_change(new_val):
            entry_var.set(fmt.format(variable.get()))
            if on_live_change:
                on_live_change(new_val)

        def on_release(final_val):
            entry_var.set(fmt.format(variable.get()))
            if on_release_change:
                on_release_change(final_val)

        slider = SmoothSlider(
            box, variable=variable, from_val=from_val, to_val=to_val,
            resolution=res, accent=accent, track_bg="#e2e8f0",
            card_bg=self.BG_CARD, on_change=on_change, on_release=on_release, height=18
        )
        slider.pack(fill="x", pady=(3, 1))

        minmax = tk.Frame(box, bg=self.BG_CARD)
        minmax.pack(fill="x")
        tk.Label(minmax, text=min_txt, bg=self.BG_CARD, fg=self.SUBTLE, font=self.F_MONO_XS).pack(side="left")
        tk.Label(minmax, text=max_txt, bg=self.BG_CARD, fg=self.SUBTLE, font=self.F_MONO_XS).pack(side="right")

        self._sliders.append((slider, entry_var, fmt))

    def _refresh_sliders_visual(self):
        for slider, entry_var, fmt in self._sliders:
            entry_var.set(fmt.format(slider.variable.get()))
            slider._redraw()

    # ================= TRAILING UPDATE SLIDER =================
    def _on_sp_slider_change(self, new_val):
        self._highlight_preset(int(round(new_val)) if abs(new_val - round(new_val)) < 1e-6 else None)
        if not self.auto_send_var.get():
            return

        now_ts = datetime.now().timestamp()
        if now_ts - self._last_sp_send >= 0.08:
            self._last_sp_send = now_ts
            self._dispatch_sp_command(float(new_val))

        if self._sp_trailing_job is not None:
            try:
                self.root.after_cancel(self._sp_trailing_job)
            except Exception:
                pass
        self._sp_trailing_job = self.root.after(120, self._flush_sp_trailing)

    def _on_sp_slider_release(self, final_val):
        if self._sp_trailing_job is not None:
            try:
                self.root.after_cancel(self._sp_trailing_job)
            except Exception:
                pass
            self._sp_trailing_job = None
        if self.auto_send_var.get():
            self._dispatch_sp_command(float(final_val))

    def _flush_sp_trailing(self):
        self._sp_trailing_job = None
        if self.auto_send_var.get():
            self._dispatch_sp_command(float(self.sp_slider_var.get()))

    def _on_pid_slider_change(self, _new_val):
        if not self.auto_send_var.get():
            return

        now_ts = datetime.now().timestamp()
        if now_ts - self._last_pid_send >= 0.10:
            self._last_pid_send = now_ts
            self._send_pid()

        if self._pid_trailing_job is not None:
            try:
                self.root.after_cancel(self._pid_trailing_job)
            except Exception:
                pass
        self._pid_trailing_job = self.root.after(120, self._flush_pid_trailing)

    def _on_pid_slider_release(self, _final_val):
        if self._pid_trailing_job is not None:
            try:
                self.root.after_cancel(self._pid_trailing_job)
            except Exception:
                pass
            self._pid_trailing_job = None
        if self.auto_send_var.get():
            self._send_pid()

    def _flush_pid_trailing(self):
        self._pid_trailing_job = None
        if self.auto_send_var.get():
            self._send_pid()

    def _toggle_channel(self, name):
        var = self.channel_vars[name]
        var.set(not var.get())
        self._refresh_visible_lines()

    def _sync_channel_btns(self):
        for name, (row, swatch, plot_btn, name_lbl, val_lbl, color) in self.channel_row_widgets.items():
            is_on = self.channel_vars[name].get()
            grp = self.channel_plot_group.get(name, 1)
            bg_now = self.SCOPE_ROW_ACTIVE if is_on else self.SCOPE_SIDEBAR
            row.config(bg=bg_now, highlightbackground=color if is_on else self.BORDER_SOFT)
            swatch.config(bg=color if is_on else "#cbd5e1")
            p_bg = self.VIOLET_TINT if grp == 1 else self.TEAL_TINT
            p_fg = self.VIOLET if grp == 1 else self.TEAL
            plot_btn.config(text=f"P{grp}", bg=p_bg, fg=p_fg)
            name_lbl.config(bg=bg_now, fg=self.INK if is_on else self.SUBTLE)
            val_lbl.config(bg=bg_now, fg=color if is_on else self.SUBTLE)

    def _rebuild_footer_legend(self):
        for child in self.legend_bar.winfo_children():
            child.destroy()
        for name, color, _, _, _, _ in self.channel_specs:
            if self.channel_vars[name].get():
                grp = self.channel_plot_group.get(name, 1)
                item = tk.Frame(self.legend_bar, bg=self.SCOPE_CHROME)
                item.pack(side="left", padx=(0, 10))
                tk.Label(item, text="▬", bg=self.SCOPE_CHROME, fg=color, font=self.F_MONO_SM).pack(side="left", padx=(0, 3))
                tk.Label(item, text=f"{name} [P{grp}]", bg=self.SCOPE_CHROME, fg=self.MUTED, font=self.F_LABEL).pack(side="left")

    def _refresh_visible_lines(self):
        self._sync_channel_btns()
        for name, var in self.channel_vars.items():
            if name in self.channel_lines:
                self.channel_lines[name].set_visible(var.get())
        self._rebuild_footer_legend()
        if len(self.t_data) >= 1:
            self._redraw_plot(force_draw=True)
        else:
            self.canvas.draw_idle()

    def _set_default_channels(self):
        for name, _, _, _, default_on, default_grp in self.channel_specs:
            self.channel_vars[name].set(default_on)
            self.channel_plot_group[name] = default_grp
        self._init_scope_axes()
        self._refresh_visible_lines()

    def _set_all_channels_off(self):
        for var in self.channel_vars.values():
            var.set(False)
        self._refresh_visible_lines()

    def _set_paused_ui(self, paused, reason="Paused"):
        self.plot_paused = paused
        if paused:
            self.btn_stop_plot.config(text="▶ Lanjut Grafik", bg=self.GREEN_BG, fg=self.GREEN_FG)
            self.lbl_live_badge.config(text=reason, bg=self.AMBER_BG, fg=self.AMBER_FG)
        else:
            self.btn_stop_plot.config(text="⏸ Stop Grafik", bg=self.AMBER_BG, fg=self.AMBER_FG)
            self.lbl_live_badge.config(text="Live · Auto-Scroll", bg=self.GREEN_BG, fg=self.GREEN_FG)

    def _toggle_plot_pause(self):
        if self.plot_paused:
            if self.t_data:
                self.window_start_sec = float(self.t_data[-1])
            self._set_paused_ui(False)
            self._redraw_plot(force_draw=True)
        else:
            self._set_paused_ui(True, "Paused")

    def _add_kpi_card(self, parent, title, tvar, unit, subtitle, accent_color, soft_tint, col_idx):
        outer, card = self._make_card(parent, padx=12, pady=7, accent_top=accent_color)
        outer.grid(row=0, column=col_idx, sticky="nsew", padx=(0, 10 if col_idx < 3 else 0))

        top = tk.Frame(card, bg=self.BG_CARD)
        top.pack(fill="x")
        tk.Label(top, text=title, bg=self.BG_CARD, fg=self.MUTED, font=self.F_LABEL_BOLD).pack(side="left")
        tk.Label(top, text=unit, bg=soft_tint, fg=accent_color, font=self.F_MONO_XS, padx=6, pady=1).pack(side="right")

        mid = tk.Frame(card, bg=self.BG_CARD)
        mid.pack(fill="x", pady=(2, 1))
        tk.Label(mid, textvariable=tvar, bg=self.BG_CARD, fg=accent_color, font=self.F_KPI).pack(side="left")

        tk.Label(card, text=subtitle, bg=self.BG_CARD, fg=self.SUBTLE, font=self.F_LABEL).pack(anchor="w")

    def _add_pwm_kpi_card(self, parent, col_idx):
        outer, card = self._make_card(parent, padx=12, pady=7, accent_top=self.TEAL)
        outer.grid(row=0, column=col_idx, sticky="nsew", padx=(0, 10 if col_idx < 3 else 0))

        top = tk.Frame(card, bg=self.BG_CARD)
        top.pack(fill="x")
        tk.Label(top, text="PWM Output & Duty (%)", bg=self.BG_CARD, fg=self.MUTED, font=self.F_LABEL_BOLD).pack(side="left")
        tk.Label(top, text="8-bit", bg=self.TEAL_TINT, fg=self.TEAL, font=self.F_MONO_XS, padx=6, pady=1).pack(side="right")

        mid = tk.Frame(card, bg=self.BG_CARD)
        mid.pack(fill="x", pady=(2, 1))
        tk.Label(mid, textvariable=self.var_pwm_pct, bg=self.BG_CARD, fg=self.TEAL, font=self.F_KPI).pack(side="left")
        tk.Label(mid, textvariable=self.var_pwm_raw, bg=self.BG_CARD, fg=self.MUTED, font=self.F_MONO_SM).pack(side="left", anchor="s", padx=(8, 0), pady=(0, 2))

        tk.Label(card, text="8-bit H-bridge drive signal", bg=self.BG_CARD, fg=self.SUBTLE, font=self.F_LABEL).pack(anchor="w")

    def _add_detail_tile(self, parent, title, tvar, dot_color, tile_bg, r, c, total_cols=5):
        box = tk.Frame(parent, bg=tile_bg, highlightbackground=self.BORDER_SOFT,
                       highlightthickness=1, padx=9, pady=5)
        box.grid(row=r, column=c, sticky="nsew", padx=(0, 8 if c < (total_cols - 1) else 0), pady=(0, 5 if r == 0 else 0))

        top = tk.Frame(box, bg=tile_bg)
        top.pack(fill="x")
        tk.Label(top, text=title, bg=tile_bg, fg=self.MUTED, font=self.F_LABEL_BOLD).pack(side="left")
        tk.Label(top, text="●", bg=tile_bg, fg=dot_color, font=self.F_MONO_XS).pack(side="right")

        tk.Label(box, textvariable=tvar, bg=tile_bg, fg=self.INK,
                 font=self.F_DETAIL_VAL).pack(anchor="w", pady=(2, 0))

    def _highlight_preset(self, selected_val):
        for val, btn in self.preset_btns.items():
            active = (val == selected_val)
            btn.config(
                bg=self.VIOLET if active else self.BG_CARD,
                fg="#ffffff" if active else self.INK
            )

    def _apply_smooth_preset(self):
        self.kp_var.set(0.35)
        self.ki_var.set(0.40)
        self.kd_var.set(0.000)
        self._refresh_sliders_visual()
        self._send_pid()

    def _refresh_ports(self):
        merged = self._detect_linux_serial_ports()
        self.port_combo["values"] = merged
        if not merged:
            self.port_var.set("")
            return
        self.port_combo.current(0)

    # ================= KONEKSI & MANAJEMEN KEGAGALAN THREAD =================
    def _set_disconnected_ui(self, status_text="● Disconnected · 115200"):
        self.is_running = False
        self._cancel_trailing_jobs()
        self._close_serial_port()
        self._pending_ack = None
        self.btn_connect.config(text="⚡ Connect", bg="#10b981", fg="#ffffff")
        self.lbl_status_pill.config(text=status_text, bg=self.AMBER_BG, fg=self.AMBER_FG)
        self.lbl_tx_ack_pill.config(text="TX/ACK: Offline", bg="#e2e8f0", fg=self.MUTED)

    def _handle_serial_disconnect(self, reason_msg):
        """Dipanggil eksklusif di main thread Tkinter ketika thread serial gagal atau terputus."""
        if not self.is_running and self.ser is None:
            return
        self._set_disconnected_ui("● Disconnected (Error) · 115200")
        self.var_last_event.set("LINK_LOST")
        self.lbl_event_pill.config(text="LINK_LOST", bg=self.RED_TINT, fg=self.RED)
        self._refresh_diagnostic_banner()

    def _toggle_connection(self, skip_refresh=False):
        if not self.is_running:
            if not skip_refresh:
                self._refresh_ports()
            port = self.port_var.get()
            if not port:
                messagebox.showwarning(
                    "Port Kosong",
                    "Port serial Arduino Due (/dev/ttyACM* atau /dev/ttyUSB*) tidak ditemukan.\n"
                    "Pastikan kabel USB terpasang dan cek dengan perintah: ls /dev/ttyACM* /dev/ttyUSB*"
                )
                return

            has_perm, perm_msg = self._check_dialout_permission(port)
            if not has_perm:
                messagebox.showerror("Izin Akses Serial Linux", perm_msg)
                return

            try:
                ser_obj = serial.Serial(port, 115200, timeout=0.05, write_timeout=0.3)
                try:
                    ser_obj.reset_input_buffer()
                except Exception:
                    pass

                while not self.data_queue.empty():
                    try:
                        self.data_queue.get_nowait()
                    except queue.Empty:
                        break
                while not self.thread_error_queue.empty():
                    try:
                        self.thread_error_queue.get_nowait()
                    except queue.Empty:
                        break

                with self.ser_lock:
                    self.ser = ser_obj

                self.is_running = True
                self.start_ms = None
                self._bad_frames = 0
                self._dropped_frames = 0
                self._tx_fail_count = 0
                self._last_tx_error = ""
                self._pending_ack = None
                self._unconfirmed_cmd_warn = None
                self._last_rx_time = datetime.now().timestamp()

                self._set_paused_ui(False)
                self._seed_initial_plot()
                self.btn_connect.config(text="⚡ Disconnect", bg=self.RED, fg="#ffffff")
                self.lbl_status_pill.config(text=f"● Connected · 115200 ({port})", bg=self.GREEN_BG, fg=self.GREEN_FG)
                self.lbl_tx_ack_pill.config(text="TX/ACK: Ready", bg=self.SKY_TINT, fg=self.SKY)
                self.lbl_event_pill.config(text="CONNECTED", bg="#eef2ff", fg=self.VIOLET)

                self.reader_thread = threading.Thread(
                    target=self._serial_reader_thread,
                    name="ArduinoSerialReader",
                    daemon=True
                )
                self.reader_thread.start()
                self.root.after(300, self._send_sp_and_pid)
            except Exception as e:
                self._set_disconnected_ui()
                messagebox.showerror("Gagal Koneksi", f"Gagal membuka {port}:\n{e}")
        else:
            self._set_disconnected_ui("● Disconnected · 115200")
        self._refresh_diagnostic_banner()

    def _enqueue_telemetry_drop_oldest(self, parts):
        """Strategi overload: jika antrean penuh, buang sampel tertua agar UI tetap real-time."""
        try:
            self.data_queue.put_nowait(parts)
        except queue.Full:
            try:
                self.data_queue.get_nowait()
                self._dropped_frames += 1
            except queue.Empty:
                pass
            try:
                self.data_queue.put_nowait(parts)
            except queue.Full:
                self._dropped_frames += 1

    def _report_thread_failure(self, err_msg):
        try:
            self.thread_error_queue.put_nowait(err_msg)
        except queue.Full:
            pass

    def _serial_reader_thread(self):
        try:
            while self.is_running:
                with self.ser_lock:
                    ser_ref = self.ser
                if ser_ref is None or not ser_ref.is_open:
                    if self.is_running:
                        self._report_thread_failure("Port serial tertutup secara tidak terduga.")
                    break

                line = ser_ref.readline().decode("utf-8", errors="ignore").strip()
                if not line:
                    continue

                if line.startswith("ACK:"):
                    self._enqueue_telemetry_drop_oldest(["__ACK__", line])
                    continue

                parts = line.split(",")
                if len(parts) == 13:
                    self._enqueue_telemetry_drop_oldest(parts)
                else:
                    self._bad_frames += 1
        except (serial.SerialException, OSError) as e:
            if self.is_running:
                self._report_thread_failure(f"Koneksi serial terputus: {e}")
        except Exception as e:
            if self.is_running:
                self._report_thread_failure(f"Kesalahan thread serial: {e}")

    # ================= PENGIRIMAN PERINTAH & KONFIRMASI FIRMWARE =================
    def _send_command(self, text, ack_meta=None):
        with self.ser_lock:
            ser_ref = self.ser
            if ser_ref is None or not ser_ref.is_open:
                self._tx_fail_count += 1
                self._last_tx_error = "Port serial tidak terbuka saat mengirim perintah."
                self.lbl_tx_ack_pill.config(text="✖ TX Gagal (Offline)", bg=self.RED_TINT, fg=self.RED)
                return False

            try:
                ser_ref.write((text + "\n").encode("utf-8"))
                ser_ref.flush()
            except Exception as e:
                self._tx_fail_count += 1
                self._last_tx_error = str(e)
                self.lbl_tx_ack_pill.config(text="✖ TX Gagal", bg=self.RED_TINT, fg=self.RED)
                self._report_thread_failure(f"Gagal mengirim perintah ({text}): {e}")
                return False

        if ack_meta is not None:
            ack_meta["cmd"] = text
            ack_meta["sent_ts"] = datetime.now().timestamp()
            self._pending_ack = ack_meta
            self._unconfirmed_cmd_warn = None
            self.lbl_tx_ack_pill.config(text=f"⏳ Menunggu ACK ({ack_meta['type']})", bg=self.AMBER_BG, fg=self.AMBER_FG)
        return True

    def _verify_firmware_ack(self, sp, kp_act, ki_act, kd_act, event_str):
        """Verifikasi konfirmasi firmware melalui pantulan nilai telemetri atau event."""
        if self._pending_ack is None:
            return

        req = self._pending_ack
        rtype = req.get("type")
        ev_upper = event_str.upper()
        confirmed = False

        if rtype == "SP":
            target_sp = float(req.get("target_sp", 0.0))
            if abs(sp - target_sp) <= 0.6 or "SP" in ev_upper or "ACK" in ev_upper:
                confirmed = True
        elif rtype == "PID":
            tkp, tki, tkd = req.get("target_pid", (0.0, 0.0, 0.0))
            if (
                (abs(kp_act - tkp) <= 0.015 and abs(ki_act - tki) <= 0.015 and abs(kd_act - tkd) <= 0.005)
                or "PID" in ev_upper
                or "ACK" in ev_upper
            ):
                confirmed = True
        elif rtype == "STOP":
            if abs(sp) <= 0.6 or "STOP" in ev_upper or "ACK" in ev_upper:
                confirmed = True
        elif rtype == "ALL":
            target_sp = float(req.get("target_sp", 0.0))
            tkp, tki, tkd = req.get("target_pid", (0.0, 0.0, 0.0))
            sp_ok = abs(sp - target_sp) <= 0.6
            pid_ok = (abs(kp_act - tkp) <= 0.015 and abs(ki_act - tki) <= 0.015 and abs(kd_act - tkd) <= 0.005)
            if (sp_ok and pid_ok) or "ACK" in ev_upper:
                confirmed = True

        if confirmed:
            self._pending_ack = None
            self._unconfirmed_cmd_warn = None
            self.lbl_tx_ack_pill.config(text=f"✔ ACK ({rtype})", bg=self.GREEN_BG, fg=self.GREEN_FG)

    def _dispatch_sp_command(self, sp_val):
        val = round(float(sp_val), 1)
        self._send_command(f"SP:{val}", ack_meta={"type": "SP", "target_sp": val})

    def _send_sp_preset(self, val):
        self.sp_slider_var.set(float(val))
        self._refresh_sliders_visual()
        self._highlight_preset(val)
        self._dispatch_sp_command(float(val))

    def _send_pid(self):
        kp = round(float(self.kp_var.get()), 4)
        ki = round(float(self.ki_var.get()), 4)
        kd = round(float(self.kd_var.get()), 4)
        self._send_command(
            f"PID:{kp},{ki},{kd}",
            ack_meta={"type": "PID", "target_pid": (kp, ki, kd)}
        )

    def _send_sp_and_pid(self):
        sp_val = round(float(self.sp_slider_var.get()), 1)
        kp = round(float(self.kp_var.get()), 4)
        ki = round(float(self.ki_var.get()), 4)
        kd = round(float(self.kd_var.get()), 4)
        ok_sp = self._send_command(f"SP:{sp_val}")
        if ok_sp:
            self._send_command(
                f"PID:{kp},{ki},{kd}",
                ack_meta={"type": "ALL", "target_sp": sp_val, "target_pid": (kp, ki, kd)}
            )

    def _send_stop(self):
        self._cancel_trailing_jobs()
        self.sp_slider_var.set(0.0)
        self._refresh_sliders_visual()
        self._highlight_preset(0)
        self._send_command("STOP", ack_meta={"type": "STOP", "target_sp": 0.0})

    def _clear_plots(self):
        self.logged_rows.clear()
        self.start_ms = None
        self._bad_frames = 0
        self._dropped_frames = 0
        self._tx_fail_count = 0
        self._last_tx_error = ""
        self._unconfirmed_cmd_warn = None
        self.zoom_factor_x = 1.0
        self.zoom_factor_y = 1.0
        self.custom_ylim1 = None
        self.custom_ylim2 = None
        self._syncing_axis_controls = True
        try:
            self.ymin1_var.set("Auto")
            self.ymax1_var.set("Auto")
            self.ymin2_var.set("Auto")
            self.ymax2_var.set("Auto")
        finally:
            self._syncing_axis_controls = False
        self._set_paused_ui(False)
        self._seed_initial_plot()
        self._refresh_diagnostic_banner()
        self.lbl_window_info.config(text="Window: 10.0 s · 2 pts")
        self.lbl_mcu_stamp.config(text="· MCU: 0 ms")

    def _redraw_plot(self, force_draw=False):
        t_list = list(self.t_data)
        visible_vals = []
        visible_vals_ax2 = []

        for name, _, _, _, _, _default_grp in self.channel_specs:
            is_on = self.channel_vars[name].get()
            grp = self.channel_plot_group.get(name, 1)
            line = self.channel_lines[name]
            line.set_visible(is_on)
            if not t_list:
                line.set_data([], [])
            elif is_on:
                if name == "PWM Kotak":
                    sq_t, sq_y = self._build_pwm_square_wave(t_list, list(self.series_data["PWM"]))
                    line.set_data(sq_t, sq_y)
                    y_vals = sq_y
                else:
                    y_vals = list(self.series_data[name])
                    line.set_data(t_list, y_vals)

                if self.scope_layout_mode == "stacked" and grp == 2:
                    visible_vals_ax2.extend(y_vals)
                else:
                    visible_vals.extend(y_vals)

        sel = self.time_win_var.get()
        if not t_list:
            try:
                win_sec = float(sel) if sel != "Full" else 10.0
            except ValueError:
                win_sec = 10.0
            x_min, x_max = 0.0, max(0.5, win_sec * self.zoom_factor_x)
            win_label = f"{win_sec:.1f} s"
        else:
            latest_t = t_list[-1]
            if sel == "Full":
                base_span = max(latest_t - t_list[0], 0.5)
                span_x = max(0.1, base_span * self.zoom_factor_x)
                x_max = latest_t
                x_min = x_max - span_x
                win_label = f"{base_span:.1f} s (Full)"
            else:
                try:
                    base_win = float(sel)
                except ValueError:
                    base_win = 10.0
                span_x = max(0.1, base_win * self.zoom_factor_x)
                x_max = max(latest_t, t_list[0] + span_x)
                x_min = x_max - span_x
                win_label = f"{span_x:.1f} s"

        self.ax.set_xlim(x_min, x_max)
        if self.ax2 is not None and self.scope_layout_mode == "stacked":
            self.ax2.set_xlim(x_min, x_max)

        if self.custom_ylim1 is not None:
            y_low, y_high = self.custom_ylim1
        elif visible_vals:
            ymin, ymax = min(visible_vals), max(visible_vals)
            center = 0.5 * (ymin + ymax)
            half = max((ymax - ymin) * 0.56, 5.0) * self.zoom_factor_y
            y_low, y_high = center - half, center + half
        else:
            y_low, y_high = -50.0 * self.zoom_factor_y, 1050.0 * self.zoom_factor_y

        self.ax.set_ylim(y_low, y_high)

        y2_low, y2_high = None, None
        if self.scope_layout_mode == "stacked" and self.ax2 is not None:
            if self.custom_ylim2 is not None:
                y2_low, y2_high = self.custom_ylim2
            elif visible_vals_ax2:
                ymin2, ymax2 = min(visible_vals_ax2), max(visible_vals_ax2)
                center2 = 0.5 * (ymin2 + ymax2)
                half2 = max((ymax2 - ymin2) * 0.56, 2.0) * self.zoom_factor_y
                y2_low, y2_high = center2 - half2, center2 + half2
            else:
                y2_low, y2_high = -260.0 * self.zoom_factor_y, 260.0 * self.zoom_factor_y
            self.ax2.set_ylim(y2_low, y2_high)

        self._sync_y_inputs(y_low, y_high, y2_low, y2_high)

        self.lbl_window_info.config(text=f"Window: {win_label} · {len(t_list)} pts")
        if force_draw or len(t_list) <= 2:
            self.canvas.draw()
        else:
            self.canvas.draw_idle()

    def _update_gui_loop(self):
        # 1. Periksa laporan kegagalan thread serial & kesehatan thread di main thread Tkinter
        thread_err = None
        while not self.thread_error_queue.empty():
            try:
                thread_err = self.thread_error_queue.get_nowait()
            except queue.Empty:
                break

        if thread_err is not None:
            self._handle_serial_disconnect(thread_err)
        elif self.is_running and (self.reader_thread is None or not self.reader_thread.is_alive()):
            self._handle_serial_disconnect("Thread pembaca serial berhenti secara tidak terduga.")

        # 2. Periksa timeout konfirmasi firmware (ACK)
        now_ts = datetime.now().timestamp()
        if self._pending_ack is not None:
            elapsed = now_ts - self._pending_ack.get("sent_ts", now_ts)
            if elapsed > self._ack_timeout_sec:
                cmd_str = self._pending_ack.get("cmd", "")
                rtype = self._pending_ack.get("type", "CMD")
                self._pending_ack = None
                self._unconfirmed_cmd_warn = f"Perintah '{cmd_str}' tidak dikonfirmasi oleh firmware dalam {self._ack_timeout_sec:.1f}s."
                self.lbl_tx_ack_pill.config(text=f"⚠ No ACK ({rtype})", bg=self.AMBER_BG, fg=self.AMBER_FG)

        # 3. Proses antrean data telemetri (maksimal satu siklus queue per tick)
        updated = False
        processed_in_tick = 0
        while not self.data_queue.empty() and processed_in_tick < self.QUEUE_MAX_SIZE:
            try:
                parts = self.data_queue.get_nowait()
            except queue.Empty:
                break
            processed_in_tick += 1

            if len(parts) == 2 and parts[0] == "__ACK__":
                self._last_rx_time = datetime.now().timestamp()
                if self._pending_ack is not None:
                    rtype = self._pending_ack.get("type", "CMD")
                    self._pending_ack = None
                    self._unconfirmed_cmd_warn = None
                    self.lbl_tx_ack_pill.config(text=f"✔ ACK ({rtype})", bg=self.GREEN_BG, fg=self.GREEN_FG)
                continue

            try:
                t_ms = float(parts[0])
                sp = float(parts[1])
                rpm = float(parts[2])
                err = float(parts[3])
                pwm = int(parts[4])
                p_val = float(parts[5])
                i_val = float(parts[6])
                d_val = float(parts[7])
                kp_act = float(parts[8])
                ki_act = float(parts[9])
                kd_act = float(parts[10])
                volt = float(parts[11])
                event = parts[12]
                pid_total = p_val + i_val + d_val

                self._last_rx_time = datetime.now().timestamp()
                self._verify_firmware_ack(sp, kp_act, ki_act, kd_act, event)

                if self.start_ms is None:
                    self.start_ms = t_ms
                    self.t_data.clear()
                    for dq in self.series_data.values():
                        dq.clear()

                t_sec = (t_ms - self.start_ms) / 1000.0
                if len(self.t_data) == 0:
                    self.window_start_sec = t_sec

                self.t_data.append(t_sec)
                self.series_data["Setpoint"].append(sp)
                self.series_data["RPM"].append(rpm)
                self.series_data["PWM"].append(pwm)
                self.series_data["PWM Kotak"].append(pwm)
                self.series_data["P"].append(p_val)
                self.series_data["I"].append(i_val)
                self.series_data["D"].append(d_val)
                self.series_data["PID"].append(pid_total)
                self.series_data["Voltage"].append(volt)
                self.series_data["Error"].append(err)
                self.logged_rows.append(parts)

                self.channel_live_vars["Setpoint"].set(f"{sp:.1f}")
                self.channel_live_vars["RPM"].set(f"{rpm:.1f}")
                self.channel_live_vars["Error"].set(f"{err:+.1f}")
                self.channel_live_vars["PWM"].set(f"{pwm}")
                self.channel_live_vars["PWM Kotak"].set(f"{pwm}")
                self.channel_live_vars["P"].set(f"{p_val:+.2f}")
                self.channel_live_vars["I"].set(f"{i_val:+.2f}")
                self.channel_live_vars["D"].set(f"{d_val:+.2f}")
                self.channel_live_vars["PID"].set(f"{pid_total:.2f}")
                self.channel_live_vars["Voltage"].set(f"{volt:.2f}V")

                duty_pct = (abs(pwm) / 255.0) * 100.0
                self.var_sp.set(f"{sp:.1f}")
                self.var_rpm.set(f"{rpm:.1f}")
                self.var_err.set(f"{err:+.1f}")
                self.var_pwm_pct.set(f"{duty_pct:.1f}%")
                self.var_pwm_raw.set(f"{pwm} / 255")

                self.var_p_term.set(f"{p_val:+.2f}")
                self.var_i_term.set(f"{i_val:+.2f}")
                self.var_d_term.set(f"{d_val:+.2f}")
                self.var_pid_sum.set(f"{pid_total:+.2f}")
                self.var_volt.set(f"{volt:.2f} V")

                self.var_kp_val.set(f"{kp_act:.2f}")
                self.var_ki_val.set(f"{ki_act:.2f}")
                self.var_kd_val.set(f"{kd_act:.3f}")
                self.var_pid_summary.set(f"{kp_act:.2f} / {ki_act:.2f} / {kd_act:.3f}")
                self.var_last_event.set(event)

                self.lbl_mcu_stamp.config(text=f"· MCU: {int(t_ms):,} ms")
                self.lbl_event_pill.config(text=event, bg="#eef2ff", fg=self.VIOLET)

                updated = True

                if (
                    self.auto_stop_enabled
                    and not self.plot_paused
                    and self.time_win_var.get() != "Full"
                    and (t_sec - self.window_start_sec) > 0.2
                ):
                    try:
                        win_sec = max(0.2, float(self.time_win_var.get()) * self.zoom_factor_x)
                    except ValueError:
                        win_sec = 10.0
                    if (t_sec - self.window_start_sec) >= win_sec:
                        self._set_paused_ui(True, "Auto Stopped")
                        break
            except ValueError:
                self._bad_frames += 1
                continue

        self._refresh_diagnostic_banner()

        if updated and not self.plot_paused and len(self.t_data) >= 1:
            self._redraw_plot(force_draw=(len(self.t_data) <= 10))

        self.root.after(40, self._update_gui_loop)


if __name__ == "__main__":
    root = tk.Tk()
    app = PIDMotorDashboardLinux(root)
    root.mainloop()
