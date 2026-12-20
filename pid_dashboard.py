import glob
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


def pick_font(root, candidates, size, weight="normal"):
    available = set(tkfont.families(root))
    for name in candidates:
        if name in available:
            return (name, size, weight) if weight != "normal" else (name, size)
    return ("TkDefaultFont", size, weight) if weight != "normal" else ("TkDefaultFont", size)


class SmoothSlider(tk.Canvas):
    """Slider bar halus dengan update real-time saat digeser."""
    def __init__(self, parent, variable, from_val, to_val, resolution,
                 accent="#6d28d9", track_bg="#e5e7eb", card_bg="#ffffff",
                 on_change=None, height=22):
        super().__init__(parent, height=height, bg=card_bg, highlightthickness=0, bd=0, cursor="hand2")
        self.variable = variable
        self.from_val = float(from_val)
        self.to_val = float(to_val)
        self.resolution = float(resolution)
        self.accent = accent
        self.track_bg = track_bg
        self.on_change = on_change
        self.height = height
        self.knob_r = 6

        self.bind("<Configure>", lambda e: self._redraw())
        self.bind("<ButtonPress-1>", self._handle_pointer)
        self.bind("<B1-Motion>", self._handle_pointer)

    def _ratio_to_x(self, ratio):
        w = max(self.winfo_width(), 40)
        margin = self.knob_r + 3
        return margin + ratio * max(w - 2 * margin, 1)

    def _x_to_ratio(self, x):
        w = max(self.winfo_width(), 40)
        margin = self.knob_r + 3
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

    def _redraw(self):
        self.delete("all")
        w = max(self.winfo_width(), 40)
        cy = self.height // 2
        margin = self.knob_r + 3
        x_start = margin
        x_end = max(w - margin, x_start + 1)

        val = max(self.from_val, min(self.to_val, float(self.variable.get())))
        span = max(self.to_val - self.from_val, 1e-9)
        ratio = (val - self.from_val) / span
        kx = self._ratio_to_x(ratio)

        self.create_line(x_start, cy, x_end, cy, fill=self.track_bg, width=4)
        if kx > x_start:
            self.create_line(x_start, cy, kx, cy, fill=self.accent, width=4)
        r = self.knob_r
        self.create_oval(kx - r, cy - r, kx + r, cy + r, fill=self.accent, outline="#ffffff", width=1.5)


class PIDMotorDashboard:
    def __init__(self, root):
        self.root = root
        self.root.title("PID Studio · Arduino Due")
        self.root.geometry("1440x980")

        self.BG_APP = "#f4f5f8"
        self.BG_CARD = "#ffffff"
        self.BG_SOFT = "#f9fafb"
        self.BORDER = "#e5e7eb"
        self.BORDER_SOFT = "#edf0f5"
        self.INK = "#111827"
        self.MUTED = "#6b7280"
        self.SUBTLE = "#9ca3af"
        self.VIOLET = "#6d28d9"
        self.VIOLET_TINT = "#ede9fe"
        self.RED = "#dc2626"
        self.GREEN_BG = "#dcfce7"
        self.GREEN_FG = "#15803d"
        self.AMBER_BG = "#fef3c7"
        self.AMBER_FG = "#b45309"

        self.root.configure(bg=self.BG_APP)

        ui_sans = ["Inter", "Noto Sans", "Ubuntu", "Liberation Sans", "DejaVu Sans"]
        ui_mono = ["JetBrains Mono", "Fira Code", "Ubuntu Mono", "DejaVu Sans Mono", "Consolas"]
        self.F_TITLE = pick_font(self.root, ui_sans, 24, "bold")
        self.F_SUB = pick_font(self.root, ui_sans, 10, "normal")
        self.F_SEC_TITLE = pick_font(self.root, ui_sans, 12, "bold")
        self.F_LABEL = pick_font(self.root, ui_sans, 9, "normal")
        self.F_LABEL_BOLD = pick_font(self.root, ui_sans, 9, "bold")
        self.F_BTN = pick_font(self.root, ui_sans, 9, "bold")
        self.F_KPI = pick_font(self.root, ui_mono, 20, "bold")
        self.F_KPI_UNIT = pick_font(self.root, ui_sans, 9, "bold")
        self.F_DETAIL_VAL = pick_font(self.root, ui_mono, 12, "bold")
        self.F_MONO_SM = pick_font(self.root, ui_mono, 9, "bold")

        # Serial & State
        self.ser = None
        self.is_running = False
        self.plot_paused = False
        self.auto_stop_enabled = True
        self.window_start_sec = 0.0
        self.data_queue = queue.Queue()
        self.logged_rows = []
        self._last_sp_send = 0.0
        self._last_pid_send = 0.0
        self._sliders = []
        self._scroll_canvas = None
        self._syncing_axis_controls = False

        # State Zoom & Sumbu Y
        self.zoom_factor_x = 1.0
        self.zoom_factor_y = 1.0
        self.custom_ylim = None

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

        self.channel_specs = [
            ("Setpoint",  "#7c3aed", "--", 1.8, True),
            ("RPM",       "#0284c7", "-",  2.0, True),
            ("PWM",       "#0d9488", "-",  1.8, True),
            ("PWM Kotak", "#0f766e", "-",  1.6, False),
            ("P",         "#2563eb", "-",  1.5, False),
            ("I",         "#d97706", "-",  1.5, False),
            ("D",         "#db2777", "-",  1.5, False),
            ("PID",       "#6366f1", "-.", 1.7, False),
            ("Voltage",   "#16a34a", "-",  1.6, False),
            ("Error",     "#dc2626", "-",  1.7, True),
        ]
        self.channel_vars = {}
        self.channel_lines = {}
        self.channel_btns = {}

        self._setup_styles()
        self._build_ui()
        self._bind_global_mousewheel()
        self._refresh_ports()
        self.root.after(120, self._seed_initial_plot)
        self.root.after(250, self._auto_connect_due)
        self._update_gui_loop()

    def _setup_styles(self):
        style = ttk.Style()
        style.theme_use("clam")
        style.configure("TCombobox",
                        fieldbackground=self.BG_CARD,
                        background=self.BG_CARD,
                        foreground=self.INK,
                        bordercolor=self.BORDER,
                        arrowcolor=self.INK,
                        font=self.F_LABEL_BOLD)

    def _make_card(self, parent, padx=16, pady=14, bg=None):
        card_bg = bg or self.BG_CARD
        outer = tk.Frame(parent, bg=self.BORDER, padx=1, pady=1)
        inner = tk.Frame(outer, bg=card_bg, padx=padx, pady=pady)
        inner.pack(fill="both", expand=True)
        return outer, inner

    def _make_btn(self, parent, text, command, bg=None, fg=None, font_spec=None, padx=12, pady=6):
        return tk.Button(
            parent,
            text=text,
            command=command,
            bg=bg or self.BG_CARD,
            fg=fg or self.INK,
            activebackground=self.BG_SOFT,
            activeforeground=fg or self.INK,
            font=font_spec or self.F_BTN,
            relief="solid",
            bd=1,
            padx=padx,
            pady=pady,
            cursor="hand2"
        )

    def _build_scrollable_container(self, parent):
        wrap = tk.Frame(parent, bg=self.BG_APP)
        wrap.pack(fill="both", expand=True)

        canvas = tk.Canvas(wrap, bg=self.BG_APP, highlightthickness=0, bd=0)
        scrollbar = ttk.Scrollbar(wrap, orient="vertical", command=canvas.yview)
        inner = tk.Frame(canvas, bg=self.BG_APP)

        win_id = canvas.create_window((0, 0), window=inner, anchor="nw")

        def on_inner_configure(_event):
            canvas.configure(scrollregion=canvas.bbox("all"))

        def on_canvas_configure(event):
            canvas.itemconfig(win_id, width=event.width)

        inner.bind("<Configure>", on_inner_configure)
        canvas.bind("<Configure>", on_canvas_configure)
        canvas.configure(yscrollcommand=scrollbar.set)

        canvas.pack(side="left", fill="both", expand=True)
        scrollbar.pack(side="right", fill="y")
        self._scroll_canvas = canvas
        return inner

    def _bind_global_mousewheel(self):
        """Scroll wheel menggulir halaman saja (tidak dipakai untuk zoom grafik)."""
        if not self._scroll_canvas:
            return

        def on_wheel(event):
            if isinstance(event.widget, SmoothSlider):
                return
            x, y = event.x_root, event.y_root
            rx, ry = self.root.winfo_rootx(), self.root.winfo_rooty()
            rw, rh = self.root.winfo_width(), self.root.winfo_height()
            if not (rx <= x <= rx + rw and ry <= y <= ry + rh):
                return
            if event.num == 4:
                self._scroll_canvas.yview_scroll(-4, "units")
            elif event.num == 5:
                self._scroll_canvas.yview_scroll(4, "units")
            elif event.delta:
                self._scroll_canvas.yview_scroll(int(-1 * (event.delta / 120) * 4), "units")

        self.root.bind_all("<Button-4>", on_wheel, add="+")
        self.root.bind_all("<Button-5>", on_wheel, add="+")
        self.root.bind_all("<MouseWheel>", on_wheel, add="+")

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

    def _build_ui(self):
        scroll_root = self._build_scrollable_container(self.root)
        page = tk.Frame(scroll_root, bg=self.BG_APP, padx=22, pady=14)
        page.pack(fill="both", expand=True)

        # ================= TOP HEADER & PORT BAR =================
        header_wrap = tk.Frame(page, bg=self.BG_APP)
        header_wrap.pack(fill="x", pady=(0, 12))

        brand_row = tk.Frame(header_wrap, bg=self.BG_APP)
        brand_row.pack(fill="x")

        icon_box = tk.Frame(brand_row, bg=self.BG_CARD, width=48, height=48,
                            highlightbackground=self.BORDER, highlightthickness=1)
        icon_box.pack(side="left", padx=(0, 12))
        icon_box.pack_propagate(False)
        tk.Label(icon_box, text="◈", bg=self.BG_CARD, fg=self.VIOLET,
                 font=("DejaVu Sans", 20, "bold")).pack(expand=True)

        title_col = tk.Frame(brand_row, bg=self.BG_APP)
        title_col.pack(side="left", fill="x", expand=True)
        tk.Label(title_col, text="PID Studio · Arduino Due Closed-Loop Control",
                 bg=self.BG_APP, fg=self.INK, font=self.F_TITLE).pack(anchor="w")
        tk.Label(title_col, text="Real-Time DC Motor Velocity Control, Multi-Channel Telemetry & Serial Diagnostics",
                 bg=self.BG_APP, fg=self.MUTED, font=self.F_SUB).pack(anchor="w")

        ctrl_bar = tk.Frame(header_wrap, bg=self.BG_APP)
        ctrl_bar.pack(fill="x", pady=(10, 0))

        self.port_var = tk.StringVar()
        self.port_combo = ttk.Combobox(ctrl_bar, textvariable=self.port_var, width=24, state="readonly")
        self.port_combo.pack(side="left", padx=(0, 6), ipady=3)

        self._make_btn(ctrl_bar, "↻", self._refresh_ports, padx=10, pady=5).pack(side="left", padx=(0, 6))

        self.btn_connect = self._make_btn(
            ctrl_bar, "⚡ Connect", self._toggle_connection,
            bg=self.VIOLET, fg="#ffffff", padx=14, pady=5
        )
        self.btn_connect.pack(side="left", padx=(0, 8))

        self.lbl_status_pill = tk.Label(
            ctrl_bar, text="● Disconnected · 115200",
            bg=self.AMBER_BG, fg=self.AMBER_FG,
            font=self.F_LABEL_BOLD, padx=12, pady=6
        )
        self.lbl_status_pill.pack(side="left", padx=(0, 8))

        self.lbl_event_pill = tk.Label(
            ctrl_bar, text="READY",
            bg=self.BG_CARD, fg=self.MUTED,
            font=self.F_MONO_SM, padx=10, pady=6,
            highlightbackground=self.BORDER, highlightthickness=1
        )
        self.lbl_event_pill.pack(side="left")

        # ================= SETPOINT & PID TUNING =================
        tune_outer, tune_card = self._make_card(page, padx=16, pady=14)
        tune_outer.pack(fill="x", pady=(0, 14))

        t_head = tk.Frame(tune_card, bg=self.BG_CARD)
        t_head.pack(fill="x", pady=(0, 10))
        tk.Label(t_head, text="⚙ Setpoint & PID Tuning", bg=self.BG_CARD,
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
            selectcolor=self.BG_CARD,
            activebackground=self.BG_CARD,
            activeforeground=self.INK,
            font=self.F_LABEL_BOLD
        ).pack(side="left", padx=(0, 10))

        self._make_btn(t_right_ctrl, "▷ Kirim SP & PID", self._send_sp_and_pid,
                       bg=self.VIOLET, fg="#ffffff", padx=10, pady=4).pack(side="left", padx=(0, 6))
        self._make_btn(t_right_ctrl, "≋ Mode Halus", self._apply_smooth_preset,
                       padx=10, pady=4).pack(side="left", padx=(0, 6))
        self._make_btn(t_right_ctrl, "⊗ STOP MOTOR (SP = 0)", self._send_stop,
                       bg=self.RED, fg="#ffffff", padx=12, pady=4).pack(side="left")

        tune_grid = tk.Frame(tune_card, bg=self.BG_CARD)
        tune_grid.pack(fill="x", pady=(0, 8))

        self.sp_slider_var = tk.DoubleVar(value=750.0)
        self.kp_var = tk.DoubleVar(value=1.85)
        self.ki_var = tk.DoubleVar(value=0.62)
        self.kd_var = tk.DoubleVar(value=0.085)

        self._add_compact_slider(tune_grid, "Setpoint RPM", self.sp_slider_var, -1000.0, 1000.0, 10.0, "-1000", "1000", "{:.0f} RPM", 0, 0, self._on_sp_slider_change)
        self._add_compact_slider(tune_grid, "Kp (Proportional)", self.kp_var, 0.00, 5.00, 0.01, "0.00", "5.00", "{:.2f}", 0, 1, self._on_pid_slider_change)
        self._add_compact_slider(tune_grid, "Ki (Integral)", self.ki_var, 0.00, 5.00, 0.01, "0.00", "5.00", "{:.2f}", 0, 2, self._on_pid_slider_change)
        self._add_compact_slider(tune_grid, "Kd (Derivative)", self.kd_var, 0.000, 0.500, 0.005, "0.000", "0.500", "{:.3f}", 0, 3, self._on_pid_slider_change)

        preset_row = tk.Frame(tune_card, bg=self.BG_CARD)
        preset_row.pack(fill="x")
        tk.Label(preset_row, text="Preset Setpoint:", bg=self.BG_CARD,
                 fg=self.MUTED, font=self.F_LABEL).pack(side="left", padx=(0, 8))

        self.preset_btns = {}
        for val in [-1000, -500, 500, 750, 1000]:
            is_def = (val == 750)
            b = self._make_btn(
                preset_row, f"{val} RPM", lambda v=val: self._send_sp_preset(v),
                bg=self.VIOLET_TINT if is_def else self.BG_CARD,
                fg=self.VIOLET if is_def else self.INK,
                font_spec=self.F_MONO_SM, padx=10, pady=4
            )
            b.pack(side="left", padx=(0, 6))
            self.preset_btns[val] = b

        # ================= GRAFIK PUTIH + AUTO-SCROLL + AUTO-STOP + ZOOM TOMBOL =================
        plot_outer, right_card = self._make_card(page, padx=18, pady=16)
        plot_outer.pack(fill="x", pady=(0, 14))

        r_head = tk.Frame(right_card, bg=self.BG_CARD)
        r_head.pack(fill="x", pady=(0, 2))
        tk.Label(r_head, text="Real-Time Multi-Channel Telemetry", bg=self.BG_CARD,
                 fg=self.INK, font=self.F_SEC_TITLE).pack(side="left")

        r_btns = tk.Frame(r_head, bg=self.BG_CARD)
        r_btns.pack(side="right")

        self.btn_auto_stop = self._make_btn(
            r_btns, "⏹ Auto Stop: ON", self._toggle_auto_stop,
            bg=self.VIOLET_TINT, fg=self.VIOLET, font_spec=self.F_LABEL_BOLD, padx=10, pady=4
        )
        self.btn_auto_stop.pack(side="left", padx=(0, 6))

        self.btn_stop_plot = self._make_btn(
            r_btns, "⏸ Stop Grafik", self._toggle_plot_pause,
            bg=self.AMBER_BG, fg=self.AMBER_FG, font_spec=self.F_LABEL_BOLD, padx=10, pady=4
        )
        self.btn_stop_plot.pack(side="left", padx=(0, 6))

        self._make_btn(r_btns, "↻ Clear Plot", self._clear_plots,
                       font_spec=self.F_LABEL_BOLD, padx=10, pady=4).pack(side="left", padx=(0, 10))

        self._make_btn(r_btns, "Default ON", self._set_default_channels,
                       bg=self.VIOLET_TINT, fg=self.VIOLET, font_spec=self.F_LABEL_BOLD, padx=10, pady=4).pack(side="left", padx=(0, 6))

        self._make_btn(r_btns, "Semua OFF", self._set_all_channels_off,
                       font_spec=self.F_LABEL_BOLD, padx=10, pady=4).pack(side="left")

        tk.Label(right_card, text="Time (s) vs Measured Value · Otomatis bergerak & Auto Stop di akhir window · Zoom via tombol",
                 bg=self.BG_CARD, fg=self.MUTED, font=self.F_SUB).pack(anchor="w", pady=(0, 8))

        axis_bar = tk.Frame(right_card, bg=self.BG_SOFT, highlightbackground=self.BORDER,
                            highlightthickness=1, padx=10, pady=7)
        axis_bar.pack(fill="x", pady=(0, 10))

        tk.Label(axis_bar, text="Time Window (s):", bg=self.BG_SOFT,
                 fg=self.INK, font=self.F_LABEL_BOLD).pack(side="left", padx=(0, 4))
        self.time_win_var = tk.StringVar(value="10.0")
        self.time_win_combo = ttk.Combobox(
            axis_bar, textvariable=self.time_win_var, width=7, state="readonly",
            values=["1.0", "2.0", "5.0", "10.0", "20.0", "30.0", "Full"]
        )
        self.time_win_combo.pack(side="left", padx=(0, 12), ipady=1)
        self.time_win_combo.bind("<<ComboboxSelected>>", lambda _e: self._on_time_win_changed())

        tk.Label(axis_bar, text="Nilai Kiri (Y):", bg=self.BG_SOFT,
                 fg=self.INK, font=self.F_LABEL_BOLD).pack(side="left", padx=(0, 4))
        self.ymin_var = tk.StringVar(value="Auto")
        self.ymax_var = tk.StringVar(value="Auto")
        self.entry_ymin = tk.Entry(axis_bar, textvariable=self.ymin_var, width=7,
                                   font=self.F_MONO_SM, bg=self.BG_CARD, fg=self.INK, relief="solid", bd=1)
        self.entry_ymin.pack(side="left", ipady=2)
        tk.Label(axis_bar, text="–", bg=self.BG_SOFT, fg=self.MUTED, font=self.F_MONO_SM).pack(side="left", padx=2)
        self.entry_ymax = tk.Entry(axis_bar, textvariable=self.ymax_var, width=7,
                                   font=self.F_MONO_SM, bg=self.BG_CARD, fg=self.INK, relief="solid", bd=1)
        self.entry_ymax.pack(side="left", padx=(0, 4), ipady=2)
        self._make_btn(axis_bar, "Set Y", self._apply_manual_y, padx=7, pady=2).pack(side="left", padx=(0, 12))

        tk.Label(axis_bar, text="Zoom:", bg=self.BG_SOFT,
                 fg=self.INK, font=self.F_LABEL_BOLD).pack(side="left", padx=(0, 4))
        self._make_btn(axis_bar, "Zoom +", lambda: self._step_zoom(0.75), padx=8, pady=2).pack(side="left", padx=(0, 4))
        self._make_btn(axis_bar, "Zoom -", lambda: self._step_zoom(1.35), padx=8, pady=2).pack(side="left", padx=(0, 6))
        self._make_btn(axis_bar, "⛶ Reset View", self._reset_chart_view,
                       bg=self.VIOLET_TINT, fg=self.VIOLET, padx=9, pady=2).pack(side="left")

        for ent in (self.entry_ymin, self.entry_ymax):
            ent.bind("<Return>", lambda _e: self._apply_manual_y())

        pill_bar = tk.Frame(right_card, bg=self.BG_CARD)
        pill_bar.pack(fill="x", pady=(0, 10))

        for name, color, _, _, default_on in self.channel_specs:
            var = tk.BooleanVar(value=default_on)
            self.channel_vars[name] = var
            btn = tk.Button(
                pill_bar,
                text=f"● {name}" if default_on else name,
                command=lambda n=name: self._toggle_channel(n),
                bg=color if default_on else self.BG_CARD,
                fg="#ffffff" if default_on else self.INK,
                activebackground=color,
                activeforeground="#ffffff",
                font=self.F_LABEL_BOLD,
                relief="solid",
                bd=1,
                padx=10,
                pady=4,
                cursor="hand2"
            )
            btn.pack(side="left", padx=(0, 6), pady=2)
            self.channel_btns[name] = (btn, color)

        chart_frame = tk.Frame(right_card, bg=self.BG_CARD, highlightbackground=self.BORDER_SOFT,
                               highlightthickness=1, padx=6, pady=6)
        chart_frame.pack(fill="both", expand=True)

        self.fig = Figure(figsize=(12, 5.5), dpi=100, facecolor=self.BG_CARD)
        self.fig.subplots_adjust(left=0.06, right=0.985, top=0.94, bottom=0.12)

        self.ax = self.fig.add_subplot(111)
        self.ax.set_facecolor(self.BG_CARD)
        self.ax.set_xlabel("Time (s)", color=self.MUTED, fontsize=8, fontfamily=self.F_LABEL[0])
        self.ax.tick_params(colors=self.MUTED, labelsize=8)
        self.ax.grid(True, color="#eef0f4", linestyle="-", linewidth=0.7)
        self.ax.spines["top"].set_visible(False)
        self.ax.spines["right"].set_visible(False)
        self.ax.spines["left"].set_color(self.BORDER)
        self.ax.spines["bottom"].set_color(self.BORDER)

        for name, color, linestyle, lw, default_on in self.channel_specs:
            line, = self.ax.plot([], [], linestyle, color=color, linewidth=lw,
                                 label=name, visible=default_on)
            self.channel_lines[name] = line

        self.canvas = FigureCanvasTkAgg(self.fig, master=chart_frame)
        self.canvas.get_tk_widget().configure(height=500)
        self.canvas.get_tk_widget().pack(fill="both", expand=True)

        c_foot = tk.Frame(right_card, bg=self.BG_CARD)
        c_foot.pack(fill="x", pady=(8, 0))
        self.legend_bar = tk.Frame(c_foot, bg=self.BG_CARD)
        self.legend_bar.pack(side="left", fill="x", expand=True)
        self._rebuild_footer_legend()

        foot_right = tk.Frame(c_foot, bg=self.BG_CARD)
        foot_right.pack(side="right")
        self.lbl_live_badge = tk.Label(foot_right, text="Live · Auto-Scroll", bg=self.GREEN_BG, fg=self.GREEN_FG,
                                       font=self.F_LABEL_BOLD, padx=8, pady=2)
        self.lbl_live_badge.pack(side="left", padx=(0, 6))
        self.lbl_window_info = tk.Label(foot_right, text="Window: 10.0 s · 0 pts",
                                        bg=self.BG_CARD, fg=self.MUTED, font=self.F_MONO_SM)
        self.lbl_window_info.pack(side="left")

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
        self.var_kp_val = tk.StringVar(value="1.85")
        self.var_ki_val = tk.StringVar(value="0.62")
        self.var_kd_val = tk.StringVar(value="0.085")
        self.var_volt = tk.StringVar(value="0.00 V")
        self.var_time_ms = tk.StringVar(value="0 ms")
        self.var_samples = tk.StringVar(value="0")
        self.var_pid_summary = tk.StringVar(value="1.85 / 0.62 / 0.085")
        self.var_last_event = tk.StringVar(value="READY")

        kpi_strip = tk.Frame(page, bg=self.BG_APP)
        kpi_strip.pack(fill="x", pady=(0, 14))

        self._add_kpi_card(kpi_strip, "Setpoint Target", self.var_sp, "RPM",
                           "Commanded target speed", self.VIOLET, 0)
        self._add_kpi_card(kpi_strip, "Actual RPM", self.var_rpm, "RPM",
                           "Encoder feedback speed", "#0284c7", 1)
        self._add_kpi_card(kpi_strip, "RPM Error (SP - ACT)", self.var_err, "RPM",
                           "Steady-state tracking delta", self.RED, 2)
        self._add_pwm_kpi_card(kpi_strip, 3)

        det_outer, det_card = self._make_card(page, padx=16, pady=16)
        det_outer.pack(fill="x", pady=(0, 16))

        d_head = tk.Frame(det_card, bg=self.BG_CARD)
        d_head.pack(fill="x", pady=(0, 12))
        tk.Label(d_head, text="Detailed Telemetry", bg=self.BG_CARD,
                 fg=self.INK, font=self.F_SEC_TITLE).pack(side="left")
        tk.Label(d_head, text="Live controller internals & serial diagnostics",
                 bg=self.BG_CARD, fg=self.MUTED, font=self.F_SUB).pack(side="right")

        det_grid = tk.Frame(det_card, bg=self.BG_CARD)
        det_grid.pack(fill="x")

        detail_cards = [
            ("P Term", self.var_p_term, "#2563eb", 0, 0),
            ("I Term", self.var_i_term, "#d97706", 0, 1),
            ("D Term", self.var_d_term, "#db2777", 0, 2),
            ("Total PID (P+I+D)", self.var_pid_sum, self.VIOLET, 0, 3),
            ("Active Kp", self.var_kp_val, self.INK, 0, 4),
            ("Active Ki", self.var_ki_val, self.INK, 0, 5),

            ("Active Kd", self.var_kd_val, self.INK, 1, 0),
            ("Motor Voltage", self.var_volt, "#16a34a", 1, 1),
            ("MCU Timestamp", self.var_time_ms, self.INK, 1, 2),
            ("CSV Sample Count", self.var_samples, self.INK, 1, 3),
            ("Kp / Ki / Kd", self.var_pid_summary, self.INK, 1, 4),
            ("Last Event", self.var_last_event, self.INK, 1, 5),
        ]

        for label, tvar, dot_color, r, c in detail_cards:
            self._add_detail_tile(det_grid, label, tvar, dot_color, r, c)

    def _sync_y_inputs(self, ymin, ymax):
        if self._syncing_axis_controls or self.custom_ylim is not None:
            return
        self._syncing_axis_controls = True
        try:
            self.ymin_var.set(f"{ymin:.1f}")
            self.ymax_var.set(f"{ymax:.1f}")
        finally:
            self._syncing_axis_controls = False

    def _on_time_win_changed(self):
        if self.t_data:
            self.window_start_sec = float(self.t_data[-1])
        else:
            self.window_start_sec = 0.0
        self._redraw_plot(force_draw=True)

    def _apply_manual_y(self):
        try:
            ymin_txt = self.ymin_var.get().strip()
            ymax_txt = self.ymax_var.get().strip()
            if ymin_txt.lower() == "auto" or ymax_txt.lower() == "auto":
                self.custom_ylim = None
                self.zoom_factor_y = 1.0
                self.ymin_var.set("Auto")
                self.ymax_var.set("Auto")
                self._redraw_plot(force_draw=True)
                return
            ymin = float(ymin_txt)
            ymax = float(ymax_txt)
            if ymax <= ymin:
                messagebox.showwarning("Rentang Nilai Salah", "Nilai atas (Y Max) harus lebih besar dari nilai bawah (Y Min).")
                return
            self.custom_ylim = (ymin, ymax)
            self._redraw_plot(force_draw=True)
        except ValueError:
            messagebox.showwarning("Input Salah", "Masukkan angka valid atau 'Auto' untuk nilai sumbu Y.")

    def _step_zoom(self, factor):
        self.zoom_factor_x = max(0.1, min(10.0, self.zoom_factor_x * factor))
        self.zoom_factor_y = max(0.1, min(10.0, self.zoom_factor_y * factor))
        if self.custom_ylim is not None:
            y0, y1 = self.custom_ylim
            mid = 0.5 * (y0 + y1)
            half = max(0.5 * (y1 - y0) * factor, 0.5)
            self.custom_ylim = (mid - half, mid + half)
        self._redraw_plot(force_draw=True)

    def _reset_chart_view(self):
        self.zoom_factor_x = 1.0
        self.zoom_factor_y = 1.0
        self.custom_ylim = None
        if self.t_data:
            self.window_start_sec = float(self.t_data[-1])
        self._syncing_axis_controls = True
        try:
            self.ymin_var.set("Auto")
            self.ymax_var.set("Auto")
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

    def _add_compact_slider(self, parent, title, variable, from_val, to_val, res, min_txt, max_txt, fmt, r, c, on_live_change=None):
        box = tk.Frame(parent, bg=self.BG_CARD, highlightbackground=self.BORDER,
                       highlightthickness=1, padx=10, pady=8)
        box.grid(row=r, column=c, sticky="nsew", padx=(0, 8 if c < 3 else 0))
        parent.columnconfigure(c, weight=1)

        top = tk.Frame(box, bg=self.BG_CARD)
        top.pack(fill="x")
        tk.Label(top, text=title, bg=self.BG_CARD, fg=self.INK, font=self.F_LABEL_BOLD).pack(side="left")
        val_badge = tk.Label(top, text=fmt.format(variable.get()),
                             bg=self.VIOLET_TINT, fg=self.VIOLET,
                             font=self.F_MONO_SM, padx=6, pady=1)
        val_badge.pack(side="right")

        def on_change(new_val):
            val_badge.config(text=fmt.format(variable.get()))
            if on_live_change:
                on_live_change(new_val)

        slider = SmoothSlider(
            box, variable=variable, from_val=from_val, to_val=to_val,
            resolution=res, accent=self.VIOLET, track_bg="#e5e7eb",
            card_bg=self.BG_CARD, on_change=on_change, height=20
        )
        slider.pack(fill="x", pady=(4, 2))

        minmax = tk.Frame(box, bg=self.BG_CARD)
        minmax.pack(fill="x")
        tk.Label(minmax, text=min_txt, bg=self.BG_CARD, fg=self.SUBTLE, font=self.F_MONO_SM).pack(side="left")
        tk.Label(minmax, text=max_txt, bg=self.BG_CARD, fg=self.SUBTLE, font=self.F_MONO_SM).pack(side="right")

        self._sliders.append((slider, val_badge, fmt))

    def _refresh_sliders_visual(self):
        for slider, badge, fmt in self._sliders:
            badge.config(text=fmt.format(slider.variable.get()))
            slider._redraw()

    def _on_sp_slider_change(self, new_val):
        self._highlight_preset(int(round(new_val)) if abs(new_val - round(new_val)) < 1e-6 else None)
        if self.auto_send_var.get():
            now_ts = datetime.now().timestamp()
            if now_ts - self._last_sp_send >= 0.08:
                self._last_sp_send = now_ts
                self._send_command(f"SP:{round(float(new_val), 1)}")

    def _on_pid_slider_change(self, _new_val):
        if self.auto_send_var.get():
            now_ts = datetime.now().timestamp()
            if now_ts - self._last_pid_send >= 0.10:
                self._last_pid_send = now_ts
                self._send_pid()

    def _toggle_channel(self, name):
        var = self.channel_vars[name]
        var.set(not var.get())
        self._refresh_visible_lines()

    def _sync_channel_btns(self):
        for name, (btn, color) in self.channel_btns.items():
            is_on = self.channel_vars[name].get()
            btn.config(
                text=f"● {name}" if is_on else name,
                bg=color if is_on else self.BG_CARD,
                fg="#ffffff" if is_on else self.INK
            )

    def _rebuild_footer_legend(self):
        for child in self.legend_bar.winfo_children():
            child.destroy()
        for name, color, _, _, _ in self.channel_specs:
            if self.channel_vars[name].get():
                item = tk.Frame(self.legend_bar, bg=self.BG_CARD)
                item.pack(side="left", padx=(0, 12))
                tk.Label(item, text="—", bg=self.BG_CARD, fg=color, font=self.F_MONO_SM).pack(side="left", padx=(0, 3))
                tk.Label(item, text=name, bg=self.BG_CARD, fg=self.MUTED, font=self.F_LABEL).pack(side="left")

    def _refresh_visible_lines(self):
        self._sync_channel_btns()
        for name, var in self.channel_vars.items():
            self.channel_lines[name].set_visible(var.get())
        self._rebuild_footer_legend()
        if len(self.t_data) >= 1:
            self._redraw_plot(force_draw=True)
        else:
            self.canvas.draw_idle()

    def _set_default_channels(self):
        for name, _, _, _, default_on in self.channel_specs:
            self.channel_vars[name].set(default_on)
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

    def _add_kpi_card(self, parent, title, tvar, unit, subtitle, dot_color, col_idx):
        outer, card = self._make_card(parent, padx=16, pady=14)
        outer.pack(side="left", fill="both", expand=True, padx=(0, 12 if col_idx < 3 else 0))

        top = tk.Frame(card, bg=self.BG_CARD)
        top.pack(fill="x")
        tk.Label(top, text=title, bg=self.BG_CARD, fg=self.MUTED, font=self.F_LABEL).pack(side="left")
        tk.Label(top, text="●", bg=self.BG_CARD, fg=dot_color, font=("DejaVu Sans", 8)).pack(side="right")

        mid = tk.Frame(card, bg=self.BG_CARD)
        mid.pack(fill="x", pady=(8, 4))
        tk.Label(mid, textvariable=tvar, bg=self.BG_CARD, fg=self.INK, font=self.F_KPI).pack(side="left")
        tk.Label(mid, text=f" {unit}", bg=self.BG_CARD, fg=self.MUTED, font=self.F_KPI_UNIT).pack(side="left", anchor="s", pady=(0, 3))

        tk.Label(card, text=subtitle, bg=self.BG_CARD, fg=self.SUBTLE, font=self.F_SUB).pack(anchor="w")

    def _add_pwm_kpi_card(self, parent, col_idx):
        outer, card = self._make_card(parent, padx=16, pady=14)
        outer.pack(side="left", fill="both", expand=True, padx=(0, 12 if col_idx < 3 else 0))

        top = tk.Frame(card, bg=self.BG_CARD)
        top.pack(fill="x")
        tk.Label(top, text="PWM Output & Duty (%)", bg=self.BG_CARD, fg=self.MUTED, font=self.F_LABEL).pack(side="left")
        tk.Label(top, text="●", bg=self.BG_CARD, fg="#0d9488", font=("DejaVu Sans", 8)).pack(side="right")

        mid = tk.Frame(card, bg=self.BG_CARD)
        mid.pack(fill="x", pady=(8, 4))
        tk.Label(mid, textvariable=self.var_pwm_pct, bg=self.BG_CARD, fg=self.INK, font=self.F_KPI).pack(side="left")
        tk.Label(mid, textvariable=self.var_pwm_raw, bg=self.BG_CARD, fg=self.MUTED, font=self.F_MONO_SM).pack(side="left", anchor="s", padx=(8, 0), pady=(0, 3))

        tk.Label(card, text="8-bit H-bridge drive signal", bg=self.BG_CARD, fg=self.SUBTLE, font=self.F_SUB).pack(anchor="w")

    def _add_detail_tile(self, parent, title, tvar, dot_color, r, c):
        box = tk.Frame(parent, bg=self.BG_CARD, highlightbackground=self.BORDER,
                       highlightthickness=1, padx=12, pady=10)
        box.grid(row=r, column=c, sticky="nsew", padx=(0, 10 if c < 5 else 0), pady=(0, 10 if r == 0 else 0))
        parent.columnconfigure(c, weight=1)

        top = tk.Frame(box, bg=self.BG_CARD)
        top.pack(fill="x")
        tk.Label(top, text=title, bg=self.BG_CARD, fg=self.MUTED, font=self.F_LABEL).pack(side="left")
        tk.Label(top, text="●", bg=self.BG_CARD, fg=dot_color, font=("DejaVu Sans", 7)).pack(side="right")

        tk.Label(box, textvariable=tvar, bg=self.BG_CARD, fg=self.INK,
                 font=self.F_DETAIL_VAL).pack(anchor="w", pady=(6, 0))

    def _highlight_preset(self, selected_val):
        for val, btn in self.preset_btns.items():
            active = (val == selected_val)
            btn.config(
                bg=self.VIOLET_TINT if active else self.BG_CARD,
                fg=self.VIOLET if active else self.INK
            )

    def _apply_smooth_preset(self):
        self.kp_var.set(0.35)
        self.ki_var.set(0.40)
        self.kd_var.set(0.000)
        self._refresh_sliders_visual()
        self._send_pid()

    def _refresh_ports(self):
        detected = [p.device for p in serial.tools.list_ports.comports()]
        by_glob = sorted(glob.glob("/dev/ttyACM*") + glob.glob("/dev/ttyUSB*"))
        merged = []
        for dev in by_glob + detected:
            if dev not in merged:
                merged.append(dev)

        self.port_combo["values"] = merged
        if not merged:
            self.port_var.set("")
            return

        usb_ports = [d for d in merged if "ACM" in d or "USB" in d]
        if usb_ports:
            self.port_combo.current(merged.index(usb_ports[0]))
        else:
            self.port_combo.current(0)

    def _auto_connect_due(self):
        self._refresh_ports()
        ports = list(self.port_combo["values"])
        due_ports = [p for p in ports if "ACM" in p or "USB" in p]
        if due_ports and not self.is_running:
            self.port_var.set(due_ports[0])
            self._toggle_connection()

    def _toggle_connection(self):
        if not self.is_running:
            self._refresh_ports()
            port = self.port_var.get()
            if not port:
                messagebox.showwarning("Port Kosong", "Port serial Arduino Due (/dev/ttyACM* atau /dev/ttyUSB*) tidak ditemukan.")
                return
            try:
                self.ser = serial.Serial(port, 115200, timeout=0.05)
                try:
                    self.ser.reset_input_buffer()
                except Exception:
                    pass
                self.is_running = True
                self.start_ms = None
                self._set_paused_ui(False)
                self._seed_initial_plot()
                self.btn_connect.config(text="⚡ Disconnect", bg=self.RED, fg="#ffffff")
                self.lbl_status_pill.config(text=f"● Connected · 115200 ({port})", bg=self.GREEN_BG, fg=self.GREEN_FG)
                threading.Thread(target=self._serial_reader_thread, daemon=True).start()
                self.root.after(300, self._send_sp_and_pid)
            except Exception as e:
                messagebox.showerror("Gagal Koneksi", f"Gagal membuka {port}:\n{e}")
        else:
            self.is_running = False
            if self.ser and self.ser.is_open:
                try:
                    self.ser.close()
                except Exception:
                    pass
            self.ser = None
            self.btn_connect.config(text="⚡ Connect", bg=self.VIOLET, fg="#ffffff")
            self.lbl_status_pill.config(text="● Disconnected · 115200", bg=self.AMBER_BG, fg=self.AMBER_FG)

    def _serial_reader_thread(self):
        while self.is_running and self.ser and self.ser.is_open:
            try:
                line = self.ser.readline().decode("utf-8", errors="ignore").strip()
                if not line:
                    continue
                parts = line.split(",")
                if len(parts) == 13:
                    self.data_queue.put(parts)
            except Exception:
                break

    def _send_command(self, text):
        if self.ser and self.ser.is_open:
            try:
                self.ser.write((text + "\n").encode("utf-8"))
            except Exception:
                pass

    def _send_sp_preset(self, val):
        self.sp_slider_var.set(float(val))
        self._refresh_sliders_visual()
        self._highlight_preset(val)
        self._send_command(f"SP:{float(val)}")

    def _send_pid(self):
        kp = round(float(self.kp_var.get()), 4)
        ki = round(float(self.ki_var.get()), 4)
        kd = round(float(self.kd_var.get()), 4)
        self._send_command(f"PID:{kp},{ki},{kd}")

    def _send_sp_and_pid(self):
        sp_val = round(float(self.sp_slider_var.get()), 1)
        self._send_command(f"SP:{sp_val}")
        self._send_pid()

    def _send_stop(self):
        self.sp_slider_var.set(0.0)
        self._refresh_sliders_visual()
        self._highlight_preset(0)
        self._send_command("STOP")

    def _clear_plots(self):
        self.logged_rows.clear()
        self.start_ms = None
        self.zoom_factor_x = 1.0
        self.zoom_factor_y = 1.0
        self.custom_ylim = None
        self._syncing_axis_controls = True
        try:
            self.ymin_var.set("Auto")
            self.ymax_var.set("Auto")
        finally:
            self._syncing_axis_controls = False
        self.var_samples.set("0")
        self._set_paused_ui(False)
        self._seed_initial_plot()
        self.lbl_window_info.config(text="Window: 10.0 s · 2 pts")

    def _redraw_plot(self, force_draw=False):
        t_list = list(self.t_data)
        visible_vals = []

        for name, var in self.channel_vars.items():
            is_on = var.get()
            line = self.channel_lines[name]
            line.set_visible(is_on)
            if not t_list:
                line.set_data([], [])
            elif is_on:
                if name == "PWM Kotak":
                    sq_t, sq_y = self._build_pwm_square_wave(t_list, list(self.series_data["PWM"]))
                    line.set_data(sq_t, sq_y)
                    visible_vals.extend(sq_y)
                else:
                    y_list = list(self.series_data[name])
                    line.set_data(t_list, y_list)
                    visible_vals.extend(y_list)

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

        if self.custom_ylim is not None:
            y_low, y_high = self.custom_ylim
        elif visible_vals:
            ymin, ymax = min(visible_vals), max(visible_vals)
            center = 0.5 * (ymin + ymax)
            half = max((ymax - ymin) * 0.56, 5.0) * self.zoom_factor_y
            y_low, y_high = center - half, center + half
        else:
            y_low, y_high = -50.0 * self.zoom_factor_y, 1050.0 * self.zoom_factor_y

        self.ax.set_ylim(y_low, y_high)
        self._sync_y_inputs(y_low, y_high)

        self.lbl_window_info.config(text=f"Window: {win_label} · {len(t_list)} pts")
        if force_draw or len(t_list) <= 2:
            self.canvas.draw()
        else:
            self.canvas.draw_idle()

    def _update_gui_loop(self):
        updated = False
        while not self.data_queue.empty():
            parts = self.data_queue.get()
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

                duty_pct = (abs(pwm) / 255.0) * 100.0
                self.var_sp.set(f"{sp:.1f}")
                self.var_rpm.set(f"{rpm:.1f}")
                self.var_err.set(f"{err:+.1f}")
                self.var_pwm_pct.set(f"{duty_pct:.1f}%")
                self.var_pwm_raw.set(f"{pwm} / 255")

                self.var_p_term.set(f"{p_val:+.2f}")
                self.var_i_term.set(f"{i_val:+.2f}")
                self.var_d_term.set(f"{d_val:+.2f}")
                self.var_pid_sum.set(f"{pid_total:.2f}")
                self.var_kp_val.set(f"{kp_act:.2f}")
                self.var_ki_val.set(f"{ki_act:.2f}")
                self.var_kd_val.set(f"{kd_act:.3f}")
                self.var_volt.set(f"{volt:.2f} V")
                self.var_time_ms.set(f"{int(t_ms):,} ms")
                self.var_samples.set(f"{len(self.logged_rows):,}")
                self.var_pid_summary.set(f"{kp_act:.2f} / {ki_act:.2f} / {kd_act:.3f}")
                self.var_last_event.set(event)
                self.lbl_event_pill.config(text=event)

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
                continue

        if updated and not self.plot_paused and len(self.t_data) >= 1:
            self._redraw_plot()

        self.root.after(40, self._update_gui_loop)


if __name__ == "__main__":
    root = tk.Tk()
    app = PIDMotorDashboard(root)
    root.mainloop()
