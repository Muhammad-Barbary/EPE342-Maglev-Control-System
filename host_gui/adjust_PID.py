import csv
import json
import math
import os
import re
import sys
import threading
import queue
import time
from collections import deque
from dataclasses import dataclass
import tkinter as tk
from tkinter import ttk, filedialog, messagebox, scrolledtext

try:
    import serial
    import serial.tools.list_ports
except ImportError:
    print("Missing dependency: pyserial. Install it with:  pip install pyserial")
    sys.exit(1)


KV_RE = re.compile(r"([A-Za-z_]+)=(-?\d+(?:\.\d+)?)")
TX_INTERVAL_S = 0.040          # Minimum spacing between commands (40 ms)
DEBOUNCE_MS = 60               # Smooth dragging without flooding Arduino
PLOT_MAX_PTS = 220             # ~11 s at 50 ms log rate
PLOT_REFRESH_MS = 50           # 20 FPS canvas refresh
ADC_TO_VOLTS = 5.0 / 1023.0
V_SUPPLY = 24.0
NOMINAL_COIL_LUT4 = 112.1      # Default 100% coil counts for 10 Hz loop-gain estimate


@dataclass
class ParamSpec:
    key: str            # Internal key & CFG2 label
    label: str          # Display name
    group: str          # UI section
    cmd: str            # Arduino Serial command letter (extended CFG2)
    min_val: float
    max_val: float
    step: float
    default: float
    decimals: int
    legacy: bool = False
    is_int: bool = False
    cpp_name: str = ""
    cpp_expr: str = ""  # Optional custom formatting for Copy C++
    legacy_key: str = ""


PARAMS = [
    # Core PID & Hover (active on both Legacy & CFG2 firmware)
    ParamSpec("Kp", "Kp (V/V)",          "Core PID & Hover", "p", 0.0, 150.0, 0.5, 35.0, 1, legacy=True, cpp_name="Kp"),
    ParamSpec("Ki", "Ki (V/V·s)",        "Core PID & Hover", "i", 0.0,  25.0, 0.1,  0.0, 2, legacy=True, cpp_name="Ki"),
    ParamSpec("Kd", "Kd (V·s/V)",        "Core PID & Hover", "d", 0.0,  15.0, 0.05, 3.0, 2, legacy=True, cpp_name="Kd"),
    ParamSpec("FF", "vFeedforward (V)",  "Core PID & Hover", "f", 0.0,  24.0, 0.1,  7.5, 1, legacy=True, cpp_name="vFeedforward"),
    ParamSpec("CS", "coilScale",         "Core PID & Hover", "k", 0.30, 1.20, 0.01, 0.72, 2, legacy=True, cpp_name="coilScale"),
    ParamSpec("SP", "Setpoint (counts)", "Core PID & Hover", "a", 20.0, 150.0, 0.5, 69.5, 1, legacy=True, cpp_name="setpointCounts"),

    # Derivative Filter & Output Limits (CFG2)
    ParamSpec("TF", "TAU_F (ms)",          "Filter & Limits", "t", 1.0,  50.0, 0.5, 16.7, 1, cpp_expr="float TAU_F = {v:.4f}f / 1000.0f;"),
    ParamSpec("DL", "D_OUT_LIMIT (V)",     "Filter & Limits", "g", 0.5,  24.0, 0.5,  9.0, 1, cpp_name="D_OUT_LIMIT"),
    ParamSpec("IL", "INTEGRAL_LIMIT (V)",  "Filter & Limits", "m", 0.0,  12.0, 0.2,  4.0, 1, cpp_name="INTEGRAL_LIMIT"),

    # Coil Dynamics (CFG2)
    ParamSpec("AR", "coilAlphaRise", "Coil Dynamics", "e", 0.01, 0.35, 0.005, 0.060, 3, cpp_name="coilAlphaRise", legacy_key="A_R"),
    ParamSpec("AF", "coilAlphaFall", "Coil Dynamics", "w", 0.01, 0.35, 0.005, 0.080, 3, cpp_name="coilAlphaFall", legacy_key="A_F"),

    # Safety Hysteresis & Diagnostics (CFG2)
    ParamSpec("PL", "POS_OFF_LOW",         "Safety & Diagnostics", "l",  0.0,  40.0, 0.5,   8.0, 1, cpp_name="POS_OFF_LOW"),
    ParamSpec("NL", "POS_ON_LOW",          "Safety & Diagnostics", "n", 20.0,  90.0, 0.5,  45.0, 1, cpp_name="POS_ON_LOW"),
    ParamSpec("OH", "POS_OFF_HIGH_MARGIN", "Safety & Diagnostics", "h", 10.0,  90.0, 0.5,  45.0, 1, cpp_name="POS_OFF_HIGH_MARGIN"),
    ParamSpec("NH", "POS_ON_HIGH_MARGIN",  "Safety & Diagnostics", "u",  0.0,  70.0, 0.5,  25.0, 1, cpp_name="POS_ON_HIGH_MARGIN"),
    ParamSpec("TT", "TRIP_TICKS (ms)",     "Safety & Diagnostics", "b",  1.0,  15.0, 1.0,   2.0, 0, is_int=True, cpp_name="TRIP_TICKS"),
    ParamSpec("TS", "TRIP_LOW_SAFE (ms)",  "Safety & Diagnostics", "j", 10.0, 250.0, 5.0, 150.0, 0, is_int=True, cpp_name="TRIP_TICKS_LOW_SAFE"),
    ParamSpec("SK", "SPIKE_THRESH",        "Safety & Diagnostics", "x",  5.0,  40.0, 0.5,  15.0, 1, cpp_name="SPIKE_THRESH"),
    ParamSpec("LM", "ON_LOG_MS (ms)",      "Safety & Diagnostics", "y", 10.0, 200.0, 5.0,  50.0, 0, is_int=True, cpp_name="ON_LOG_MS"),
]

PARAM_BY_KEY = {p.key: p for p in PARAMS}


def _median(vals):
    s = sorted(vals)
    n = len(s)
    if n == 0:
        return 0.0
    m = n // 2
    return s[m] if (n % 2 == 1) else 0.5 * (s[m - 1] + s[m])


class MaglevTunerApp:
    def __init__(self, root: tk.Tk):
        self.root = root
        self.root.title("Maglev Live PID, Auto-Calibrator & Constants Tuner")
        self.root.geometry("1320x870")
        self.root.minsize(1060, 720)

        # Serial state
        self.ser = None
        self.reader_thread = None
        self.stop_event = threading.Event()
        self.rx_queue = queue.Queue()
        self.priority_queue = deque()
        self.pending_params = {}       # key -> target float (latest value wins)
        self.last_tx_time = 0.0
        self.extended_mode = False
        self.arduino_sp = 69.5         # Tracked for Legacy relative 's' commands

        # Slider widget state
        self.scale_vars = {}
        self.entry_vars = {}
        self.scales = {}
        self.entries = {}
        self.debounce_jobs = {}
        self.suppress_send = False
        self.param_values = {p.key: p.default for p in PARAMS}

        # Telemetry & plotting buffers
        self.plot_paused = tk.BooleanVar(value=False)
        self.show_rc = tk.BooleanVar(value=True)
        self.auto_scroll = tk.BooleanVar(value=True)
        self.plot_dirty = False
        self.hist_p = deque(maxlen=PLOT_MAX_PTS)
        self.hist_sp = deque(maxlen=PLOT_MAX_PTS)
        self.hist_r = deque(maxlen=PLOT_MAX_PTS)
        self.hist_c = deque(maxlen=PLOT_MAX_PTS)
        self.hist_u = deque(maxlen=PLOT_MAX_PTS)
        self.hist_d = deque(maxlen=PLOT_MAX_PTS)
        self.analysis_buf = deque(maxlen=1500) # ~30 s @ 20 ms log rate; persists when scope paused
        self.last_plot_draw = 0.0

        # Auto-calibration state machine
        self.cal_mode = None           # None | "AUTO_SP" | "AUTO_CS"
        self.cal_phase = ""
        self.cal_phase_t0 = 0.0
        self.cal_samples = []
        self.cal_stage_data = {}
        self.cal_backup = {}
        self.suggested_updates = {}    # key -> float from Analyze

        self._build_ui()
        self._refresh_ports()
        self._update_slider_states()
        self._update_tau_readout()

        self.root.bind("<Escape>", lambda e: self.emergency_stop())
        self.root.protocol("WM_DELETE_WINDOW", self.on_close)
        self.root.after(20, self.poll_queues)

    # ---------------- UI Construction ----------------
    def _build_ui(self):
        # Top connection bar
        conn_bar = ttk.Frame(self.root, padding=(10, 8, 10, 4))
        conn_bar.pack(fill=tk.X)

        ttk.Label(conn_bar, text="Port:").pack(side=tk.LEFT)
        self.port_var = tk.StringVar()
        self.port_combo = ttk.Combobox(conn_bar, textvariable=self.port_var, width=28, state="readonly")
        self.port_combo.pack(side=tk.LEFT, padx=(4, 4))
        ttk.Button(conn_bar, text="Refresh", command=self._refresh_ports).pack(side=tk.LEFT, padx=(0, 10))

        ttk.Label(conn_bar, text="Baud:").pack(side=tk.LEFT)
        self.baud_var = tk.StringVar(value="115200")
        ttk.Combobox(conn_bar, textvariable=self.baud_var, width=8, state="readonly",
                     values=["115200", "250000", "57600"]).pack(side=tk.LEFT, padx=(4, 8))

        self.conn_btn = ttk.Button(conn_bar, text="Connect", command=self.toggle_connect, width=11)
        self.conn_btn.pack(side=tk.LEFT, padx=(0, 12))

        self.mode_lbl = tk.Label(conn_bar, text="DISCONNECTED", bg="#444", fg="white",
                                 font=("Consolas", 9, "bold"), padx=8, pady=3)
        self.mode_lbl.pack(side=tk.LEFT, padx=(0, 8))

        self.state_lbl = tk.Label(conn_bar, text="STATE: ---", bg="#555", fg="white",
                                  font=("Consolas", 9, "bold"), padx=8, pady=3)
        self.state_lbl.pack(side=tk.RIGHT)

        # Action toolbar
        act_bar = ttk.Frame(self.root, padding=(10, 2, 10, 6))
        act_bar.pack(fill=tk.X)

        stop_btn = tk.Button(act_bar, text="STOP / OFF (o)  [Esc]", bg="#c62828", fg="white",
                             activebackground="#8e0000", activeforeground="white",
                             font=("Segoe UI", 9, "bold"), padx=10, pady=3,
                             command=self.emergency_stop)
        stop_btn.pack(side=tk.LEFT, padx=(0, 6))

        run_btn = tk.Button(act_bar, text="RUN / ARM (r)", bg="#2e7d32", fg="white",
                            activebackground="#005005", activeforeground="white",
                            font=("Segoe UI", 9, "bold"), padx=10, pady=3,
                            command=self.cmd_run)
        run_btn.pack(side=tk.LEFT, padx=(0, 10))

        ttk.Button(act_bar, text="Sync CFG (q)", command=self.sync_cfg).pack(side=tk.LEFT, padx=2)
        ttk.Button(act_bar, text="Send All", command=self.send_all).pack(side=tk.LEFT, padx=2)
        ttk.Button(act_bar, text="HW Cal (c)", command=self.cmd_calibrate).pack(side=tk.LEFT, padx=(10, 2))
        ttk.Button(act_bar, text="Verify (v)", command=self.cmd_verify).pack(side=tk.LEFT, padx=2)
        ttk.Button(act_bar, text="Re-Zero (z)", command=self.cmd_rezero).pack(side=tk.LEFT, padx=2)

        ttk.Button(act_bar, text="Copy C++", command=self.copy_cpp).pack(side=tk.RIGHT, padx=2)
        ttk.Button(act_bar, text="Export CSV", command=self.export_csv).pack(side=tk.RIGHT, padx=2)
        ttk.Button(act_bar, text="Load JSON", command=self.load_preset).pack(side=tk.RIGHT, padx=2)
        ttk.Button(act_bar, text="Save JSON", command=self.save_preset).pack(side=tk.RIGHT, padx=2)

        # Main horizontal split
        paned = ttk.PanedWindow(self.root, orient=tk.HORIZONTAL)
        paned.pack(fill=tk.BOTH, expand=True, padx=10, pady=(0, 10))

        # Left panel: Scrollable Sliders
        left_outer = ttk.Frame(paned, width=490)
        paned.add(left_outer, weight=0)

        self.slider_canvas = tk.Canvas(left_outer, highlightthickness=0, width=470)
        vscroll = ttk.Scrollbar(left_outer, orient=tk.VERTICAL, command=self.slider_canvas.yview)
        self.slider_frame = ttk.Frame(self.slider_canvas, padding=(2, 2, 10, 8))
        self.slider_frame.bind(
            "<Configure>",
            lambda e: self.slider_canvas.configure(scrollregion=self.slider_canvas.bbox("all")),
        )
        self.slider_win = self.slider_canvas.create_window((0, 0), window=self.slider_frame, anchor="nw")
        self.slider_canvas.configure(yscrollcommand=vscroll.set)
        self.slider_canvas.bind(
            "<Configure>",
            lambda e: self.slider_canvas.itemconfigure(self.slider_win, width=e.width),
        )
        self.slider_canvas.pack(side=tk.LEFT, fill=tk.BOTH, expand=True)
        vscroll.pack(side=tk.RIGHT, fill=tk.Y)

        self.slider_canvas.bind_all("<MouseWheel>", self._on_mousewheel)
        self.slider_canvas.bind_all("<Button-4>", lambda e: self._scroll_if_over(e, -1))
        self.slider_canvas.bind_all("<Button-5>", lambda e: self._scroll_if_over(e, 1))

        self._build_sliders()

        # Right panel: Telemetry, Auto-Cal/Diagnostics, Scope, Console
        right_panel = ttk.Frame(paned)
        paned.add(right_panel, weight=1)

        # Telemetry bar
        tele = ttk.LabelFrame(right_panel, text="Live Telemetry", padding=(8, 4))
        tele.pack(fill=tk.X, pady=(0, 5))
        self.tele_vars = {}
        fields = [("P", "---"), ("SP", "---"), ("E", "---"), ("R", "---"), ("C", "---"),
                  ("I", "---"), ("D", "---"), ("U", "---"), ("K", "---"), ("A", "---")]
        for idx, (k, init_txt) in enumerate(fields):
            f = ttk.Frame(tele)
            f.grid(row=0, column=idx, padx=6, sticky="w")
            ttk.Label(f, text=f"{k}:", font=("Consolas", 9, "bold")).pack(side=tk.LEFT)
            v = tk.StringVar(value=init_txt)
            self.tele_vars[k] = v
            ttk.Label(f, textvariable=v, font=("Consolas", 10), width=6).pack(side=tk.LEFT)

        # Auto-Calibrate & Diagnostics panel
        diag_lf = ttk.LabelFrame(right_panel, text="Auto-Calibrators & Phase-Lead Assistant", padding=(8, 5))
        diag_lf.pack(fill=tk.X, pady=(0, 6))

        btn_row = ttk.Frame(diag_lf)
        btn_row.pack(fill=tk.X, pady=(0, 4))

        self.btn_auto_sp = ttk.Button(btn_row, text="Auto SP (2cm)", command=self.start_auto_sp)
        self.btn_auto_sp.pack(side=tk.LEFT, padx=(0, 4))
        self.btn_auto_cs = ttk.Button(btn_row, text="Auto CS (2cm)", command=self.start_auto_cs)
        self.btn_auto_cs.pack(side=tk.LEFT, padx=2)
        self.btn_fit_cs = ttk.Button(btn_row, text="Fit CS (Log)", command=self.fit_cs_from_log)
        self.btn_fit_cs.pack(side=tk.LEFT, padx=2)
        self.btn_trim_ff = ttk.Button(btn_row, text="Trim FF", command=self.trim_ff_from_log)
        self.btn_trim_ff.pack(side=tk.LEFT, padx=2)
        self.btn_analyze = ttk.Button(btn_row, text="Analyze Run", command=self.analyze_last_run)
        self.btn_analyze.pack(side=tk.LEFT, padx=(6, 2))
        self.btn_apply_sug = ttk.Button(btn_row, text="Apply Suggested", command=self.apply_suggested, state="disabled")
        self.btn_apply_sug.pack(side=tk.LEFT, padx=2)
        self.btn_cancel_cal = ttk.Button(btn_row, text="Cancel Cal", command=lambda: self.cancel_cal(True), state="disabled")
        self.btn_cancel_cal.pack(side=tk.RIGHT, padx=2)

        self.diag_var = tk.StringVar(
            value="Ready. Hold magnet at 2 cm for Auto SP / Auto CS, or run once and click Analyze Run / Fit CS (Log) / Trim FF."
        )
        self.diag_lbl = tk.Label(
            diag_lf, textvariable=self.diag_var, justify="left", anchor="w",
            bg="#1b2028", fg="#d8dee9", font=("Consolas", 8),
            padx=8, pady=5, wraplength=760
        )
        self.diag_lbl.pack(fill=tk.X)

        # Plot controls
        plot_hdr = ttk.Frame(right_panel)
        plot_hdr.pack(fill=tk.X)
        ttk.Label(plot_hdr, text="Real-Time Scope  (Top: P / SP / R / C   |   Bottom: U [0..24V] & D [-12..+12V])",
                  font=("Segoe UI", 8, "bold")).pack(side=tk.LEFT)
        ttk.Checkbutton(plot_hdr, text="Show R & C", variable=self.show_rc,
                        command=self._mark_dirty).pack(side=tk.RIGHT, padx=4)
        ttk.Checkbutton(plot_hdr, text="Pause", variable=self.plot_paused).pack(side=tk.RIGHT, padx=4)
        ttk.Button(plot_hdr, text="Clear Plot", command=self.clear_plot, width=10).pack(side=tk.RIGHT, padx=4)

        self.plot_canvas = tk.Canvas(right_panel, bg="#14181f", height=300, highlightthickness=1,
                                     highlightbackground="#333")
        self.plot_canvas.pack(fill=tk.BOTH, expand=True, pady=(3, 6))
        self.plot_canvas.bind("<Configure>", lambda e: self._draw_plot(force=True))

        # Serial monitor console
        cons_frame = ttk.LabelFrame(right_panel, text="Serial Log & Manual Command", padding=4)
        cons_frame.pack(fill=tk.BOTH, expand=False)

        self.console = scrolledtext.ScrolledText(cons_frame, height=9, bg="#101216", fg="#d8dee9",
                                                 insertbackground="white", font=("Consolas", 9),
                                                 state=tk.DISABLED, wrap=tk.NONE)
        self.console.pack(fill=tk.BOTH, expand=True)

        raw_row = ttk.Frame(cons_frame)
        raw_row.pack(fill=tk.X, pady=(4, 0))
        self.raw_cmd_var = tk.StringVar()
        raw_entry = ttk.Entry(raw_row, textvariable=self.raw_cmd_var)
        raw_entry.pack(side=tk.LEFT, fill=tk.X, expand=True, padx=(0, 4))
        raw_entry.bind("<Return>", lambda e: self.send_raw())
        ttk.Button(raw_row, text="Send", command=self.send_raw, width=8).pack(side=tk.LEFT)
        ttk.Checkbutton(raw_row, text="Auto-scroll", variable=self.auto_scroll).pack(side=tk.LEFT, padx=6)
        ttk.Button(raw_row, text="Clear", command=self._clear_console, width=7).pack(side=tk.LEFT)

    def _build_sliders(self):
        groups = []
        for p in PARAMS:
            if p.group not in groups:
                groups.append(p.group)

        for gname in groups:
            lf = ttk.LabelFrame(self.slider_frame, text=gname, padding=(8, 4, 8, 6))
            lf.pack(fill=tk.X, pady=4)
            lf.columnconfigure(1, weight=1)

            row = 0
            for p in PARAMS:
                if p.group != gname:
                    continue

                lbl_text = f"{p.label}  [{p.cmd}]"
                ttk.Label(lf, text=lbl_text, width=23, anchor="w", font=("Segoe UI", 8)).grid(
                    row=row, column=0, sticky="w", pady=2
                )

                svar = tk.DoubleVar(value=p.default)
                evar = tk.StringVar(value=self._fmt_val(p, p.default))
                self.scale_vars[p.key] = svar
                self.entry_vars[p.key] = evar

                scale = ttk.Scale(
                    lf,
                    from_=p.min_val,
                    to=p.max_val,
                    orient=tk.HORIZONTAL,
                    variable=svar,
                    command=lambda raw, k=p.key: self._on_slider_move(k, raw),
                )
                scale.grid(row=row, column=1, sticky="ew", padx=(4, 6), pady=2)
                scale.bind("<ButtonRelease-1>", lambda e, k=p.key: self._flush_slider(k))
                self.scales[p.key] = scale

                ent = ttk.Entry(lf, textvariable=evar, width=8, justify="right", font=("Consolas", 9))
                ent.grid(row=row, column=2, sticky="e", pady=2)
                ent.bind("<Return>", lambda e, k=p.key: self._on_entry_commit(k))
                ent.bind("<FocusOut>", lambda e, k=p.key: self._on_entry_commit(k))
                self.entries[p.key] = ent
                row += 1

            if gname == "Filter & Limits":
                self.tau_info_lbl = ttk.Label(lf, text="", font=("Consolas", 8), foreground="#555")
                self.tau_info_lbl.grid(row=row, column=0, columnspan=3, sticky="w", pady=(2, 0))

    def _on_mousewheel(self, event):
        step = -1 if event.delta > 0 else 1
        self._scroll_if_over(event, step)

    def _scroll_if_over(self, event, step: int):
        w = self.root.winfo_containing(event.x_root, event.y_root)
        while w is not None:
            if w is self.slider_canvas:
                self.slider_canvas.yview_scroll(step, "units")
                return
            w = w.master

    # ---------------- Slider & Parameter Logic ----------------
    @staticmethod
    def _fmt_val(spec: ParamSpec, val: float) -> str:
        if spec.is_int:
            return f"{int(round(val))}"
        return f"{val:.{spec.decimals}f}"

    def _snap_val(self, spec: ParamSpec, raw: float) -> float:
        clamped = max(spec.min_val, min(spec.max_val, raw))
        snapped = round(clamped / spec.step) * spec.step
        snapped = max(spec.min_val, min(spec.max_val, snapped))
        return float(int(round(snapped))) if spec.is_int else round(snapped, spec.decimals)

    def _set_param_ui(self, key: str, val: float):
        spec = PARAM_BY_KEY[key]
        snapped = self._snap_val(spec, val)
        self.suppress_send = True
        try:
            self.param_values[key] = snapped
            self.scale_vars[key].set(snapped)
            self.entry_vars[key].set(self._fmt_val(spec, snapped))
            if key == "TF":
                self._update_tau_readout()
        finally:
            self.suppress_send = False

    def _update_tau_readout(self):
        tf_ms = max(0.5, self.param_values["TF"])
        fc_hz = 1000.0 / (2.0 * math.pi * tf_ms)
        alpha = 1.0 / (tf_ms + 1.0)
        self.tau_info_lbl.config(text=f"Derived:  f_c = {fc_hz:.1f} Hz   |   DERIV_ALPHA = {alpha:.4f}")

    def _on_slider_move(self, key: str, raw_str: str):
        if self.suppress_send or self.cal_mode is not None:
            return
        spec = PARAM_BY_KEY[key]
        val = self._snap_val(spec, float(raw_str))
        self.param_values[key] = val
        self.entry_vars[key].set(self._fmt_val(spec, val))
        if key == "TF":
            self._update_tau_readout()

        if not self._param_enabled(spec):
            return

        if key in self.debounce_jobs:
            self.root.after_cancel(self.debounce_jobs[key])
        self.debounce_jobs[key] = self.root.after(DEBOUNCE_MS, lambda k=key: self._queue_param(k))

    def _flush_slider(self, key: str):
        if self.suppress_send or self.cal_mode is not None:
            return
        spec = PARAM_BY_KEY[key]
        if not self._param_enabled(spec):
            return
        if key in self.debounce_jobs:
            self.root.after_cancel(self.debounce_jobs[key])
            self.debounce_jobs.pop(key, None)
        self._queue_param(key)

    def _on_entry_commit(self, key: str):
        if self.cal_mode is not None:
            return
        spec = PARAM_BY_KEY[key]
        txt = self.entry_vars[key].get().strip()
        try:
            raw = float(txt)
        except ValueError:
            self.entry_vars[key].set(self._fmt_val(spec, self.param_values[key]))
            return
        val = self._snap_val(spec, raw)
        if abs(val - self.param_values[key]) < 1e-9 and txt == self._fmt_val(spec, val):
            return
        self._set_param_ui(key, val)
        if self._param_enabled(spec):
            self._queue_param(key)

    def _param_enabled(self, spec: ParamSpec) -> bool:
        return bool(self.ser and self.ser.is_open and self.cal_mode is None and (self.extended_mode or spec.legacy))

    def _clear_pending_tuning(self):
        self.pending_params.clear()
        for job in self.debounce_jobs.values():
            self.root.after_cancel(job)
        self.debounce_jobs.clear()

    def _queue_param(self, key: str):
        self.debounce_jobs.pop(key, None)
        self.pending_params[key] = self.param_values[key]

    def _update_slider_states(self):
        connected = bool(self.ser and self.ser.is_open)
        busy = self.cal_mode is not None
        for p in PARAMS:
            enabled = (not busy) and ((not connected) or self.extended_mode or p.legacy)
            st = "normal" if enabled else "disabled"
            self.scales[p.key].config(state=st)
            self.entries[p.key].config(state=st)

        self.btn_auto_sp.config(state="normal" if (connected and not busy) else "disabled")
        self.btn_auto_cs.config(state="normal" if (connected and not busy) else "disabled")
        self.btn_cancel_cal.config(state="normal" if busy else "disabled")
        self.btn_apply_sug.config(state="normal" if (self.suggested_updates and not busy) else "disabled")

        if not connected:
            self.mode_lbl.config(text="DISCONNECTED", bg="#444")
        elif busy:
            self.mode_lbl.config(text=f"CALIBRATING: {self.cal_mode}", bg="#6a1b9a")
        elif self.extended_mode:
            self.mode_lbl.config(text="CFG2: ALL 19 LIVE", bg="#2e7d32")
        else:
            self.mode_lbl.config(text="LEGACY: 6 LIVE (apply patch for all 19)", bg="#ef6c00")

    def _set_diag(self, text: str, fg: str = "#d8dee9"):
        self.diag_var.set(text)
        self.diag_lbl.config(fg=fg)

    # ---------------- Serial I/O ----------------
    def _refresh_ports(self):
        ports = list(serial.tools.list_ports.comports())
        items = [f"{p.device} — {p.description}" for p in ports]
        self.port_combo["values"] = items
        if items and self.port_var.get() not in items:
            self.port_combo.current(0)

    def toggle_connect(self):
        if self.ser and self.ser.is_open:
            self.disconnect()
        else:
            self.connect()

    def connect(self):
        sel = self.port_var.get().strip()
        if not sel:
            messagebox.showwarning("No Port", "Select a serial COM port first.")
            return
        port = sel.split(" — ")[0].strip()
        baud = int(self.baud_var.get())
        try:
            self.ser = serial.Serial(port, baud, timeout=0.1, write_timeout=0.2)
        except Exception as e:
            messagebox.showerror("Connection Error", f"Failed to open {port}:\n{e}")
            return

        self.extended_mode = False
        self.cal_mode = None
        self.cal_backup = {}
        self.priority_queue.clear()
        self._clear_pending_tuning()
        self.stop_event.clear()
        self.reader_thread = threading.Thread(target=self._reader_loop, daemon=True)
        self.reader_thread.start()

        self.conn_btn.config(text="Disconnect")
        self._update_slider_states()
        self._log(f"[HOST] Connected to {port} @ {baud}. Waiting for Arduino boot...")

    def disconnect(self, reason: str = "Disconnected."):
        self.cal_mode = None
        self.cal_backup = {}
        self.stop_event.set()
        if self.reader_thread and self.reader_thread.is_alive():
            self.reader_thread.join(timeout=0.6)
        if self.ser:
            try:
                self.ser.close()
            except Exception:
                pass
            self.ser = None
        self.extended_mode = False
        self.conn_btn.config(text="Connect")
        self.state_lbl.config(text="STATE: ---", bg="#555")
        self._update_slider_states()
        self._log(f"[HOST] {reason}")

    def _reader_loop(self):
        while not self.stop_event.is_set() and self.ser and self.ser.is_open:
            try:
                raw = self.ser.readline()
                if raw:
                    line = raw.decode("utf-8", errors="replace").strip()
                    if line:
                        self.rx_queue.put(line)
            except (serial.SerialException, OSError) as e:
                self.rx_queue.put(("__DISCONNECT__", str(e)))
                return
            except Exception as e:
                self.rx_queue.put(("__DISCONNECT__", str(e)))
                return

    def _write_line(self, text: str):
        if not (self.ser and self.ser.is_open):
            return
        try:
            self.ser.write((text + "\n").encode("ascii", errors="ignore"))
            self.last_tx_time = time.monotonic()
        except Exception as e:
            self.disconnect(f"Write error: {e}")

    def send_priority(self, cmd: str, desc: str = ""):
        if not (self.ser and self.ser.is_open):
            self._log("[HOST] Not connected.")
            return
        if cmd == "o":
            self._clear_pending_tuning()
            self.priority_queue.appendleft(cmd)
        else:
            self.priority_queue.append(cmd)
        if desc:
            self._log(f"[TX] {desc} -> '{cmd}'")

    def emergency_stop(self):
        if self.cal_mode is not None:
            self.cancel_cal(send_off=True, reason="Emergency STOP (Esc/OFF)")
        else:
            self.send_priority("o", "EMERGENCY OFF")

    def cmd_run(self):
        if self.cal_mode is not None:
            self._log("[HOST] Cancel calibration before arming Run mode.")
            return
        self.send_priority("r", "Run mode")

    def send_raw(self):
        txt = self.raw_cmd_var.get().strip()
        if not txt:
            return
        self.raw_cmd_var.set("")
        self.send_priority(txt, f"RAW {txt}")

    def sync_cfg(self):
        if not (self.ser and self.ser.is_open):
            return
        self.send_priority("q", "Query CFG2")

    def send_all(self):
        if not (self.ser and self.ser.is_open):
            self._log("[HOST] Not connected.")
            return
        if self.cal_mode is not None:
            return
        count = 0
        for p in PARAMS:
            if self.extended_mode or p.legacy:
                self.pending_params[p.key] = self.param_values[p.key]
                count += 1
        self._log(f"[TX] Queued {count} parameter updates.")

    def cmd_calibrate(self):
        if self.cal_mode is not None:
            return
        if messagebox.askyesno("HW Calibrate (c)", "Remove magnet >= 30 cm away and ensure 24V is ON.\nStart ~4.2 s hardware calibration?"):
            self.send_priority("c", "HW Calibrate")

    def cmd_verify(self):
        if self.cal_mode is not None:
            return
        if messagebox.askyesno("Verify (v)", "Remove magnet >= 30 cm away.\nRun 25/50/75% verification?"):
            self.send_priority("v", "Verify")

    def cmd_rezero(self):
        if self.cal_mode is not None:
            return
        if messagebox.askyesno("Re-Zero (z)", "Remove magnet >= 30 cm away.\nRun quick re-zero (~0.6 s)?"):
            self.send_priority("z", "Re-Zero")

    # ---------------- Polling & Parsing ----------------
    def poll_queues(self):
        handled = 0
        while handled < 60:
            try:
                item = self.rx_queue.get_nowait()
            except queue.Empty:
                break
            handled += 1
            if isinstance(item, tuple) and item[0] == "__DISCONNECT__":
                self.disconnect(f"Serial lost: {item[1]}")
                break
            self._handle_line(item)

        if self.cal_mode is not None:
            self._tick_cal()

        if self.ser and self.ser.is_open and (time.monotonic() - self.last_tx_time >= TX_INTERVAL_S):
            if self.priority_queue:
                cmd = self.priority_queue.popleft()
                self._write_line(cmd)
            elif self.pending_params and self.cal_mode is None:
                key, val = self.pending_params.popitem()
                self._send_param_now(key, val)

        if self.plot_dirty and (time.monotonic() - self.last_plot_draw >= PLOT_REFRESH_MS / 1000.0):
            self._draw_plot()

        self.root.after(20, self.poll_queues)

    def _send_param_now(self, key: str, val: float):
        spec = PARAM_BY_KEY[key]
        if key == "SP" and not self.extended_mode:
            delta = val - self.arduino_sp
            if abs(delta) >= 0.05:
                self._write_line(f"s{delta:.2f}")
                self.arduino_sp = val
        else:
            fmt = f"{int(round(val))}" if spec.is_int else f"{val:.{max(2, spec.decimals)}f}"
            self._write_line(f"{spec.cmd}{fmt}")

    def _handle_line(self, line: str):
        if line.startswith(("ON ", "OFF_L ", "OFF_H ", "OFF_M ")):
            state = line.split()[0]
            kv = {k: float(v) for k, v in KV_RE.findall(line)}
            self._update_telemetry(state, kv)
            return

        self._log(line)

        if line.startswith("CFG2 "):
            self.extended_mode = True
            self._apply_cfg_kv({k: float(v) for k, v in KV_RE.findall(line)})
            self._update_slider_states()
        elif line.startswith("CFG "):
            self._apply_cfg_kv({k: float(v) for k, v in KV_RE.findall(line)})
            self._update_slider_states()
        elif "SP=" in line and ("Re-zero" in line or "NO_MAG=" in line or line.startswith("Kp=")):
            kv = {k: float(v) for k, v in KV_RE.findall(line)}
            if "SP" in kv:
                self.arduino_sp = kv["SP"]
                if "Re-zero" in line or "NO_MAG=" in line:
                    self._set_param_ui("SP", kv["SP"])
        elif line.startswith(("Calibrating", "Verifying", "Quick re-zero")):
            self.state_lbl.config(text="STATE: CAL", bg="#6a1b9a")

    def _apply_cfg_kv(self, kv: dict):
        for p in PARAMS:
            if p.key in kv:
                self._set_param_ui(p.key, kv[p.key])
                if p.key == "SP":
                    self.arduino_sp = kv[p.key]
            elif p.legacy_key and p.legacy_key in kv:
                self._set_param_ui(p.key, kv[p.key if p.key in kv else p.legacy_key])

    def _update_telemetry(self, state: str, kv: dict):
        colors = {"ON": "#2e7d32", "OFF_L": "#c62828", "OFF_H": "#ef6c00", "OFF_M": "#455a64"}
        self.state_lbl.config(text=f"STATE: {state}", bg=colors.get(state, "#555"))

        now = time.monotonic()
        p_val = kv.get("P")
        e_val = kv.get("E")
        r_val = kv.get("R")
        c_val = kv.get("C", 0.0)
        u_val = kv.get("U", 0.0)
        d_val = kv.get("D", 0.0)
        i_val = kv.get("I")
        k_val = kv.get("K")
        a_val = kv.get("A")
        sp_est = (p_val + e_val) if (p_val is not None and e_val is not None) else self.param_values["SP"]
        cs_act = max(0.20, self.param_values["CS"])
        c_full = c_val / cs_act

        for key, val, fmt in [
            ("P", p_val, "{:.1f}"), ("SP", sp_est, "{:.1f}"), ("E", e_val, "{:.1f}"),
            ("R", r_val, "{:.1f}"), ("C", c_val, "{:.1f}"), ("I", i_val, "{:.1f}"),
            ("D", d_val, "{:.1f}"), ("U", u_val, "{:.1f}"), ("K", k_val, "{:.0f}"),
            ("A", a_val, "{:.1f}"),
        ]:
            self.tele_vars[key].set(fmt.format(val) if val is not None else "---")

        if p_val is not None and r_val is not None:
            sample = {
                "t": now, "state": state, "p": p_val, "sp": sp_est,
                "e": e_val if e_val is not None else (sp_est - p_val),
                "r": r_val, "c": c_val, "c_full": c_full,
                "u": u_val, "d": d_val, "k": k_val if k_val is not None else 0.0,
                "a": a_val, "cs": cs_act,
            }
            self.analysis_buf.append(sample)
            if self.cal_mode is not None:
                self._on_cal_sample(sample)

        if not self.plot_paused.get() and p_val is not None:
            self.hist_p.append(p_val)
            self.hist_sp.append(sp_est)
            self.hist_r.append(r_val if r_val is not None else p_val)
            self.hist_c.append(c_val)
            self.hist_u.append(u_val)
            self.hist_d.append(d_val)
            self.plot_dirty = True

    # ---------------- Auto-Calibrators (Active: Auto SP & Auto CS) ----------------
    def start_auto_sp(self):
        if not (self.ser and self.ser.is_open) or self.cal_mode is not None:
            return
        ok = messagebox.askyesno(
            "Auto SP (2 cm)",
            "Hold the magnet steady at your target 2 cm distance.\n"
            "Python will turn the coil OFF (o), average 6 R readings (~1.6 s), and set SP.\n\nStart?"
        )
        if not ok:
            return

        self._clear_pending_tuning()
        self.priority_queue.clear()
        self.cal_mode = "AUTO_SP"
        self.cal_phase = "SETTLE"
        self.cal_phase_t0 = time.monotonic()
        self.cal_samples = []
        self.cal_stage_data = {}
        self.cal_backup = {}
        self._update_slider_states()
        self.priority_queue.append("o")
        self._set_diag("AUTO_SP: Coil forced OFF (o). Holding magnet steady at 2 cm — settling...", "#80cbc4")
        self._log("[CAL] Started Auto SP (2 cm).")

    def start_auto_cs(self):
        if not (self.ser and self.ser.is_open) or self.cal_mode is not None:
            return
        ok = messagebox.askyesno(
            "Auto CS (2 cm) — Active Step Test",
            "Hold the magnet FIRMLY against a fixed 2 cm spacer so it cannot move.\n\n"
            "Python will:\n"
            "  1. Back up Kp, Ki, Kd, FF and set them to 0 temporarily\n"
            "  2. Step FF: 0 V -> 5 V -> 10 V -> 0 V (~3.5 s, max 0.20 A)\n"
            "  3. Fit coilScale (CS) and check linearity & hand drift\n"
            "  4. Restore Kp, Ki, Kd, FF and return to Manual OFF (o)\n\n"
            "Press Esc anytime to abort. Start?"
        )
        if not ok:
            return

        self._clear_pending_tuning()
        self.priority_queue.clear()
        self.cal_backup = {
            "Kp": self.param_values["Kp"],
            "Ki": self.param_values["Ki"],
            "Kd": self.param_values["Kd"],
            "FF": self.param_values["FF"],
            "CS": self.param_values["CS"],
        }
        self.cal_mode = "AUTO_CS"
        self.cal_phase = "QUEUE_ARM"
        self.cal_phase_t0 = time.monotonic()
        self.cal_samples = []
        self.cal_stage_data = {}
        self._update_slider_states()

        # Zero PID/FF before arming so there is no pull spike
        for cmd in ("p0.00", "i0.00", "d0.00", "f0.00", "r"):
            self.priority_queue.append(cmd)

        self._set_diag("AUTO_CS: Arming zero-gain step test (0V -> 5V -> 10V -> 0V). Hold magnet FIXED at 2 cm!", "#ce93d8")
        self._log(f"[CAL] Started Auto CS (2 cm) with backup {self.cal_backup}.")

    def _restore_cs_backup(self, send_off: bool = True, new_cs: float = None):
        self.priority_queue.clear()
        self._clear_pending_tuning()
        if send_off:
            self.priority_queue.append("o")
        b = self.cal_backup
        if b:
            self.priority_queue.append(f"p{b['Kp']:.2f}")
            self.priority_queue.append(f"i{b['Ki']:.2f}")
            self.priority_queue.append(f"d{b['Kd']:.2f}")
            self.priority_queue.append(f"f{b['FF']:.2f}")
        if new_cs is not None:
            self.priority_queue.append(f"k{new_cs:.2f}")

    def cancel_cal(self, send_off: bool = True, reason: str = "Cancelled by user"):
        if self.cal_mode is None:
            return
        mode = self.cal_mode
        if mode == "AUTO_CS":
            self._restore_cs_backup(send_off=send_off)
            self._log(f"[CAL] {mode} aborted ({reason}). Restoring Kp/Ki/Kd/FF & Manual OFF.")
        else:
            if send_off:
                self.send_priority("o", "Abort Auto SP")
            self._log(f"[CAL] {mode} aborted ({reason}).")
        self.cal_mode = None
        self.cal_backup = {}
        self.cal_samples = []
        self._set_diag(f"{mode} stopped: {reason}. Gains restored; coil is OFF (o).", "#ffab91")
        self._update_slider_states()

    def _tick_cal(self):
        now = time.monotonic()
        elapsed = now - self.cal_phase_t0

        if self.cal_mode == "AUTO_SP":
            if self.cal_phase == "SETTLE":
                if not self.priority_queue and elapsed >= 0.45:
                    self.cal_phase = "SAMPLE"
                    self.cal_phase_t0 = now
                    self.cal_samples = []
                    self._set_diag("AUTO_SP: Sampling 6 OFF_M readings at 2 cm...", "#80cbc4")
            elif self.cal_phase == "SAMPLE" and elapsed >= 4.0:
                self.cancel_cal(send_off=True, reason="Timed out waiting for OFF_M telemetry")

        elif self.cal_mode == "AUTO_CS":
            if self.cal_phase == "QUEUE_ARM":
                if not self.priority_queue:
                    self.cal_phase = "WAIT_ON"
                    self.cal_phase_t0 = now
                    self._set_diag("AUTO_CS: Waiting for magnet in ON window (hold at 2 cm)...", "#ce93d8")
            elif self.cal_phase == "WAIT_ON" and elapsed >= 3.0:
                self.cancel_cal(send_off=True, reason="Magnet never entered ON window (check SP/position)")
            elif self.cal_phase in ("S0_SETTLE", "S1_SETTLE", "S2_SETTLE", "S3_SETTLE"):
                if not self.priority_queue and elapsed >= 0.45:
                    next_p = self.cal_phase.replace("SETTLE", "SAMPLE")
                    self.cal_phase = next_p
                    self.cal_phase_t0 = now
                    self.cal_samples = []
                    step_v = {"S0": "0V", "S1": "5V", "S2": "10V", "S3": "0V"}[self.cal_phase[:2]]
                    self._set_diag(f"AUTO_CS: Sampling {step_v} step ({next_p})...", "#ce93d8")
            elif self.cal_phase in ("S0_SAMPLE", "S1_SAMPLE", "S2_SAMPLE", "S3_SAMPLE") and elapsed >= 2.2:
                self.cancel_cal(send_off=True, reason=f"Timed out during {self.cal_phase}")

    def _on_cal_sample(self, s: dict):
        if self.cal_mode == "AUTO_SP":
            if self.cal_phase != "SAMPLE":
                return
            if s["state"] != "OFF_M" or s["u"] > 0.1 or s["c"] > 0.1:
                return
            self.cal_samples.append(s["r"])
            self._set_diag(f"AUTO_SP: Collected {len(self.cal_samples)}/6 readings (latest R={s['r']:.1f})...", "#80cbc4")
            if len(self.cal_samples) >= 6:
                r_mean = sum(self.cal_samples) / len(self.cal_samples)
                r_spread = max(self.cal_samples) - min(self.cal_samples)
                self.cal_mode = None
                self._update_slider_states()
                if r_mean < 20.0:
                    msg = f"AUTO_SP rejected: R={r_mean:.1f} < 20.0 (no magnet detected at 2 cm)."
                    self._set_diag(msg, "#ffab91")
                    self._log(f"[CAL] {msg}")
                    return
                if r_spread > 8.0:
                    msg = f"AUTO_SP rejected: hand moved too much (mean={r_mean:.1f}, spread={r_spread:.1f} > 8.0)."
                    self._set_diag(msg, "#ffab91")
                    self._log(f"[CAL] {msg}")
                    return
                sp_new = self._snap_val(PARAM_BY_KEY["SP"], r_mean)
                self._set_param_ui("SP", sp_new)
                self._queue_param("SP")
                msg = (f"AUTO_SP saved: SP = {sp_new:.1f} (mean R={r_mean:.2f}, spread={r_spread:.1f}, n=6). "
                       f"Coil remains OFF (o) — press RUN/ARM when ready.")
                self._set_diag(msg, "#a5d6a7")
                self._log(f"[CAL] {msg}")

        elif self.cal_mode == "AUTO_CS":
            if self.cal_phase == "WAIT_ON":
                if s["state"] == "ON":
                    self.cal_phase = "S0_SETTLE"
                    self.cal_phase_t0 = time.monotonic()
                    self._set_diag("AUTO_CS: In ON zone — settling at 0 V...", "#ce93d8")
                return

            # Abort immediately if magnet drops or sticks mid-test
            if s["state"] in ("OFF_L", "OFF_H", "OFF_M"):
                self.cancel_cal(send_off=True, reason=f"Left ON state ({s['state']}, P={s['p']:.1f})")
                return

            targets = {
                "S0_SAMPLE": (0.0, 0.5, 6, "S1_SETTLE", "f5.00"),
                "S1_SAMPLE": (5.0, 0.9, 6, "S2_SETTLE", "f10.00"),
                "S2_SAMPLE": (10.0, 0.9, 8, "S3_SETTLE", "f0.00"),
                "S3_SAMPLE": (0.0, 0.5, 6, "DONE", None),
            }
            if self.cal_phase not in targets:
                return

            tv, tol, needed, next_phase, next_cmd = targets[self.cal_phase]
            if abs(s["u"] - tv) > tol:
                return

            self.cal_samples.append((s["r"], s["c_full"], s["u"]))
            if len(self.cal_samples) >= needed:
                r_avg = sum(x[0] for x in self.cal_samples) / len(self.cal_samples)
                cf_avg = sum(x[1] for x in self.cal_samples) / len(self.cal_samples)
                stage_key = self.cal_phase[:2]
                self.cal_stage_data[stage_key] = (r_avg, cf_avg)
                self._log(f"[CAL] {stage_key} ({tv:.0f}V): R_avg={r_avg:.2f}, C_full_avg={cf_avg:.2f}")

                if next_phase == "DONE":
                    self._finish_auto_cs()
                else:
                    self.priority_queue.append(next_cmd)
                    self.cal_phase = next_phase
                    self.cal_phase_t0 = time.monotonic()
                    self.cal_samples = []

    def _finish_auto_cs(self):
        r0, cf0 = self.cal_stage_data["S0"]
        r1, cf1 = self.cal_stage_data["S1"]
        r2, cf2 = self.cal_stage_data["S2"]
        r3, cf3 = self.cal_stage_data["S3"]

        drift = abs(r3 - r0)
        r_base = 0.5 * (r0 + r3)
        cf_base = 0.5 * (cf0 + cf3)
        dcf_05 = cf1 - cf_base
        dcf_510 = cf2 - cf1
        dcf_010 = cf2 - cf_base

        k_05 = (r1 - r_base) / dcf_05 if dcf_05 >= 10.0 else None
        k_510 = (r2 - r1) / dcf_510 if dcf_510 >= 10.0 else None
        k_010 = (r2 - r_base) / dcf_010 if dcf_010 >= 15.0 else None

        parts = [f"drift={drift:.1f} cnt"]
        if k_05 is not None:
            parts.append(f"k(0->5V)={k_05:.2f}")
        if k_510 is not None:
            parts.append(f"k(5->10V)={k_510:.2f}")
        if k_010 is not None:
            parts.append(f"k(0->10V)={k_010:.2f}")

        if drift > 6.0 or k_010 is None or not (0.25 <= k_010 <= 1.30):
            self._restore_cs_backup(send_off=True)
            self.cal_mode = None
            self.cal_backup = {}
            self._update_slider_states()
            reason = "drift > 6.0 (magnet moved)" if drift > 6.0 else "invalid coupling slope"
            msg = f"AUTO_CS rejected ({reason}): {', '.join(parts)}. Old CS & PID restored; coil OFF."
            self._set_diag(msg, "#ffab91")
            self._log(f"[CAL] {msg}")
            return

        new_cs = self._snap_val(PARAM_BY_KEY["CS"], k_010)
        self._restore_cs_backup(send_off=True, new_cs=new_cs)
        self.cal_mode = None
        old_cs = self.cal_backup.get("CS", self.param_values["CS"])
        self.cal_backup = {}
        self._set_param_ui("CS", new_cs)
        self._update_slider_states()

        lin_note = ""
        if k_05 is not None and k_510 is not None and abs(k_05 - k_510) > 0.12:
            lin_note = " | Core nonlinearity detected (5->10V differs from 0->5V)."
        msg = (f"AUTO_CS applied: CS {old_cs:.2f} -> {new_cs:.2f} ({', '.join(parts)}){lin_note} "
               f"Kp/Ki/Kd/FF restored; coil OFF (o).")
        self._set_diag(msg, "#a5d6a7")
        self._log(f"[CAL] {msg}")

    # ---------------- Passive Log Estimators & Phase-Lead Assistant ----------------
    def _extract_last_on_run(self):
        buf = list(self.analysis_buf)
        if not buf:
            return []
        end = len(buf) - 1
        while end >= 0 and buf[end]["state"] != "ON":
            end -= 1
        if end < 0:
            return []
        start = end
        while start > 0:
            prev = buf[start - 1]
            curr = buf[start]
            if prev["state"] != "ON" or (curr["t"] - prev["t"]) > 0.35:
                break
            start -= 1
        return buf[start:end + 1]

    def _estimate_cs_from_run(self, run):
        # Second-difference regression cancels constant-velocity magnet drift
        pts = []
        for i in range(1, len(run) - 1):
            p0, p1, p2 = run[i - 1], run[i], run[i + 1]
            dt1 = p1["t"] - p0["t"]
            dt2 = p2["t"] - p1["t"]
            if not (0.01 <= dt1 <= 0.12 and 0.01 <= dt2 <= 0.12):
                continue
            if abs(dt1 - dt2) > 0.025:
                continue
            dt_avg = 0.5 * (dt1 + dt2)
            d2c = ((p2["c_full"] - p1["c_full"]) / dt2 - (p1["c_full"] - p0["c_full"]) / dt1) * dt_avg
            d2r = ((p2["r"] - p1["r"]) / dt2 - (p1["r"] - p0["r"]) / dt1) * dt_avg
            if abs(d2c) < 10.0:
                continue
            ratio = d2r / d2c
            if 0.05 <= ratio <= 1.60:
                pts.append((d2c, d2r, ratio))

        if len(pts) < 2:
            return None

        med = _median([x[2] for x in pts])
        inliers = [x for x in pts if abs(x[2] - med) <= 0.25]
        if not inliers:
            inliers = pts
        num = sum(x[0] * x[1] for x in inliers)
        den = sum(x[0] * x[0] for x in inliers)
        wols = num / den if den > 1e-6 else med
        spread = max(x[2] for x in inliers) - min(x[2] for x in inliers)
        if len(inliers) >= 6 and spread <= 0.18:
            conf = "HIGH"
        elif len(inliers) >= 3 and spread <= 0.35:
            conf = "MEDIUM"
        else:
            conf = "LOW"
        return {"k": wols, "median": med, "n": len(inliers), "spread": spread, "conf": conf}

    def _estimate_ff_from_run(self, run):
        quiet = [s["u"] for s in run if abs(s["e"]) <= 8.0 and abs(s["d"]) <= 3.0 and 0.1 < s["u"] < 23.9]
        if len(quiet) >= 5:
            return {"ff": _median(quiet), "n": len(quiet), "band": "|E|<=8 & |D|<=3"}
        inband = [s["u"] for s in run if abs(s["e"]) <= 8.0 and 0.1 < s["u"] < 23.9]
        if len(inband) >= 5:
            return {"ff": _median(inband), "n": len(inband), "band": "|E|<=8 (incl. moving)"}
        mid = [s["u"] for s in run if 0.1 < s["u"] < 23.9]
        if len(mid) >= 5:
            p_avg = sum(s["p"] for s in run) / len(run)
            return {"ff": _median(mid), "n": len(mid), "band": f"ALL ON (avg P={p_avg:.1f}, rough)"}
        return None

    def fit_cs_from_log(self):
        run = self._extract_last_on_run()
        if len(run) < 6:
            self._set_diag("Fit CS (Log): Need at least 6 continuous ON samples first.", "#ffab91")
            return
        est = self._estimate_cs_from_run(run)
        if est is None:
            self._set_diag("Fit CS (Log): Not enough rapid coil variation (|Δ²C_full| >= 10) in last ON run. Use Auto CS (2cm).", "#ffab91")
            return
        cur = self.param_values["CS"]
        new_cs = self._snap_val(PARAM_BY_KEY["CS"], est["k"])
        msg = (f"Fit CS (Log) [{est['conf']} conf, n={est['n']}, spread={est['spread']:.2f}]: "
               f"WOLS={est['k']:.2f}, med={est['median']:.2f} (current CS={cur:.2f}).")
        self._log(f"[DIAG] {msg}")
        if est["conf"] == "LOW":
            self._set_diag(msg + " Low confidence — not auto-applied; run Auto CS (2cm) instead.", "#ffe082")
            return
        ok = messagebox.askyesno("Apply Fitted coilScale?", f"{msg}\n\nUpdate CS from {cur:.2f} to {new_cs:.2f}?")
        if ok:
            self._set_param_ui("CS", new_cs)
            if self._param_enabled(PARAM_BY_KEY["CS"]):
                self._queue_param("CS")
            self._set_diag(f"Applied CS = {new_cs:.2f} (from passive log fit, {est['conf']} conf).", "#a5d6a7")
        else:
            self._set_diag(msg + " (Kept old CS.)", "#d8dee9")

    def trim_ff_from_log(self):
        run = self._extract_last_on_run()
        if len(run) < 5:
            self._set_diag("Trim FF: Need at least 5 continuous ON samples first.", "#ffab91")
            return
        est = self._estimate_ff_from_run(run)
        if est is None:
            self._set_diag("Trim FF: No unsaturated ON samples found.", "#ffab91")
            return
        cur = self.param_values["FF"]
        new_ff = self._snap_val(PARAM_BY_KEY["FF"], est["ff"])
        msg = f"Trim FF: median U = {est['ff']:.2f} V (n={est['n']}, {est['band']}). Current FF = {cur:.1f} V."
        self._log(f"[DIAG] {msg}")
        ok = messagebox.askyesno("Apply Trimmed vFeedforward?", f"{msg}\n\nUpdate FF to {new_ff:.1f} V?")
        if ok:
            self._set_param_ui("FF", new_ff)
            if self._param_enabled(PARAM_BY_KEY["FF"]):
                self._queue_param("FF")
            self._set_diag(f"Applied FF = {new_ff:.1f} V ({est['band']}, n={est['n']}).", "#a5d6a7")
        else:
            self._set_diag(msg + " (Kept old FF.)", "#d8dee9")

    @staticmethod
    def _controller_resp(w: float, kp: float, ki: float, kd: float, tau_f: float):
        zd = complex(0.0, w * kd) / complex(1.0, w * tau_f)
        zi = complex(0.0, -ki / w) if w > 1e-6 else 0j
        return (kp + zi + zd) * ADC_TO_VOLTS

    def analyze_last_run(self):
        run = self._extract_last_on_run()
        if len(run) < 12:
            self._set_diag("Analyze Run: Need at least 12 continuous ON samples (~0.6 s at 50 ms log rate).", "#ffab91")
            self.suggested_updates = {}
            self._update_slider_states()
            return

        dur = run[-1]["t"] - run[0]["t"]
        n = len(run)
        dts = [run[i]["t"] - run[i - 1]["t"] for i in range(1, n)]
        dt_med = max(0.005, _median(dts))
        t0 = run[0]["t"]

        ps = [s["p"] for s in run]
        us = [s["u"] for s in run]
        ds = [s["d"] for s in run]
        p_mean = sum(ps) / n
        p_span = max(ps) - min(ps)
        p_ac = [p - p_mean for p in ps]
        d_lim = self.param_values["DL"]
        d_sat_pct = 100.0 * sum(1 for d in ds if abs(d) >= d_lim - 0.15) / n
        u_rail_pct = 100.0 * sum(1 for u in us if u <= 0.1 or u >= 23.9) / n
        k_max = max(s["k"] for s in run)

        # Growth / decay check
        half = n // 2
        rms1 = math.sqrt(sum(x * x for x in p_ac[:half]) / max(1, half))
        rms2 = math.sqrt(sum(x * x for x in p_ac[half:]) / max(1, n - half))
        if p_span < 6.0:
            behavior = "STABLE HOVER"
        elif rms2 > rms1 * 1.25:
            behavior = "GROWING OSC"
        elif rms2 < rms1 * 0.78:
            behavior = "DAMPING DOWN"
        else:
            behavior = "LIMIT CYCLE"

        # Timestamp-aware DFT scan + Nyquist alternation detector
        f_max = min(10.0, 0.5 / dt_med)
        best_f, best_amp = 0.0, 0.0
        f = 0.3
        while f <= f_max + 1e-6:
            w = 2.0 * math.pi * f
            re_s = 0.0
            im_s = 0.0
            for s, x in zip(run, p_ac):
                ang = w * (s["t"] - t0)
                re_s += x * math.cos(ang)
                im_s += x * math.sin(ang)
            amp = (2.0 / n) * math.hypot(re_s, im_s)
            if amp > best_amp:
                best_amp = amp
                best_f = f
            f += 0.1

        # Exact Nyquist alternating-sign check
        dp = [ps[i] - ps[i - 1] for i in range(1, n)]
        flips = sum(1 for i in range(1, len(dp)) if dp[i] * dp[i - 1] < 0 and abs(dp[i]) > 3.0 and abs(dp[i - 1]) > 3.0)
        nyq_ratio = flips / max(1, len(dp) - 1)
        if nyq_ratio >= 0.72 and p_span >= 12.0:
            best_f = 0.5 / dt_med

        # Phase lead & coil lag at f_osc
        kp = self.param_values["Kp"]
        ki = self.param_values["Ki"]
        kd = self.param_values["Kd"]
        tf_s = max(0.0005, self.param_values["TF"] * 0.001)
        alpha_avg = max(0.01, min(0.95, 0.5 * (self.param_values["AR"] + self.param_values["AF"])))
        tau_coil = -0.001 / math.log(1.0 - alpha_avg)

        w_osc = 2.0 * math.pi * best_f
        c_osc = self._controller_resp(w_osc, kp, ki, kd, tf_s)
        c_deg = math.degrees(math.atan2(c_osc.imag, c_osc.real))
        coil_deg = -math.degrees(math.atan(w_osc * tau_coil))
        net_deg = c_deg + coil_deg

        # Coupling & FF checks
        cs_cur = self.param_values["CS"]
        cs_est = self._estimate_cs_from_run(run)
        ff_est = self._estimate_ff_from_run(run)

        w10 = 2.0 * math.pi * 10.0
        c10 = self._controller_resp(w10, kp, ki, kd, tf_s)
        g_coil_10 = 1.0 / math.hypot(1.0, w10 * tau_coil)
        lg10 = None
        if cs_est is not None and cs_cur > cs_est["k"]:
            lg10 = abs(c10) * (cs_cur - cs_est["k"]) * (NOMINAL_COIL_LUT4 / V_SUPPLY) * g_coil_10

        # Build safe, bounded suggestions
        sug = {}
        notes = []

        if (best_f >= 5.0 and p_span >= 10.0) or (d_sat_pct >= 25.0 and cs_est is not None and cs_est["conf"] != "LOW" and cs_cur - cs_est["k"] > 0.08):
            if cs_est is not None and cs_est["conf"] != "LOW":
                new_cs = self._snap_val(PARAM_BY_KEY["CS"], cs_est["k"])
                if abs(new_cs - cs_cur) >= 0.03:
                    sug["CS"] = new_cs
            new_tf = self._snap_val(PARAM_BY_KEY["TF"], min(22.0, max(16.7, self.param_values["TF"] * 1.25)))
            if new_tf > self.param_values["TF"] + 0.4:
                sug["TF"] = new_tf
            if d_sat_pct >= 25.0:
                sug["Kd"] = self._snap_val(PARAM_BY_KEY["Kd"], max(1.0, kd * 0.80))
            notes.append("High-freq coil feedback / D-clipping detected.")
        elif p_span >= 8.0 and 0.3 <= best_f <= 3.5:
            if ki > 0.05 and behavior in ("GROWING OSC", "LIMIT CYCLE"):
                sug["Ki"] = 0.0
                notes.append("Zero Ki while stabilizing PD oscillation.")
            if d_sat_pct >= 20.0:
                new_tf = self._snap_val(PARAM_BY_KEY["TF"], min(25.0, self.param_values["TF"] * 1.25))
                if new_tf > self.param_values["TF"] + 0.4:
                    sug["TF"] = new_tf
                notes.append("D saturating: raise TAU_F slightly.")
            elif net_deg < 18.0:
                ki_try = sug.get("Ki", ki)
                kd_cap = min(12.0, max(kd + 2.0, kd * 1.6))
                kd_pick = kd
                t_val = sug.get("TF", self.param_values["TF"]) * 0.001
                cand = kd
                while cand <= kd_cap + 1e-6:
                    cc = self._controller_resp(w_osc, kp, ki_try, cand, t_val)
                    nd = math.degrees(math.atan2(cc.imag, cc.real)) + coil_deg
                    kd_pick = cand
                    if nd >= 22.0:
                        break
                    cand += 0.05
                kd_pick = self._snap_val(PARAM_BY_KEY["Kd"], kd_pick)
                if kd_pick > kd + 0.05:
                    sug["Kd"] = kd_pick
                    notes.append(f"Need more lead at {best_f:.1f} Hz (net={net_deg:+.1f} deg).")

        if ff_est is not None:
            diff = ff_est["ff"] - self.param_values["FF"]
            if abs(diff) >= 0.4:
                step = max(-1.5, min(1.5, diff))
                sug["FF"] = self._snap_val(PARAM_BY_KEY["FF"], self.param_values["FF"] + step)
                notes.append(f"FF off by ~{diff:+.1f} V ({ff_est['band']}).")

        self.suggested_updates = sug
        self._update_slider_states()

        line1 = (f"Run {dur:.1f}s (n={n}) | {behavior} | f_osc={best_f:.1f} Hz | "
                 f"P={min(ps):.1f}..{max(ps):.1f} (mean {p_mean:.1f}) | D_sat={d_sat_pct:.0f}% | U_rail={u_rail_pct:.0f}% | K_max={k_max:.0f}")
        line2 = (f"At {best_f:.1f} Hz: lead={net_deg:+.1f} deg (C={c_deg:+.1f}, coil={coil_deg:+.1f}, tau={tau_coil*1000:.1f} ms)")
        if cs_est is not None:
            lg_txt = f", LG@10Hz≈{lg10:.2f}" if lg10 is not None else ""
            line2 += f" | CS_fit={cs_est['k']:.2f} ({cs_est['conf']}, n={cs_est['n']}{lg_txt})"
        if sug:
            sug_txt = ", ".join(f"{k}={self._fmt_val(PARAM_BY_KEY[k], v)}" for k, v in sug.items())
            line3 = f"Suggested: {sug_txt}" + (f"  — {' '.join(notes)}" if notes else "")
            col = "#ffe082"
        else:
            line3 = "No urgent adjustment needed." + (f" ({' '.join(notes)})" if notes else "")
            col = "#a5d6a7"

        summary = f"{line1}\n{line2}\n{line3}"
        self._set_diag(summary, col)
        self._log("[ANALYZE]\n" + summary)

    def apply_suggested(self):
        if not self.suggested_updates or self.cal_mode is not None:
            return
        applied = []
        skipped = []
        for k, v in self.suggested_updates.items():
            spec = PARAM_BY_KEY[k]
            if self.ser and self.ser.is_open and not self.extended_mode and not spec.legacy:
                skipped.append(k)
                continue
            self._set_param_ui(k, v)
            if self._param_enabled(spec):
                self._queue_param(k)
            applied.append(f"{k}={self._fmt_val(spec, v)}")
        self.suggested_updates = {}
        self._update_slider_states()
        msg = "Applied: " + ", ".join(applied)
        if skipped:
            msg += f" | Skipped (needs CFG2): {', '.join(skipped)}"
        self._set_diag(msg, "#a5d6a7")
        self._log(f"[DIAG] {msg}")

    def _mark_dirty(self):
        self.plot_dirty = True

    def clear_plot(self):
        for buf in (self.hist_p, self.hist_sp, self.hist_r, self.hist_c, self.hist_u, self.hist_d):
            buf.clear()
        self.analysis_buf.clear()
        self.suggested_updates = {}
        self._update_slider_states()
        self._draw_plot(force=True)

    # ---------------- Real-Time Scope Rendering ----------------
    def _draw_plot(self, force: bool = False):
        self.plot_dirty = False
        self.last_plot_draw = time.monotonic()
        c = self.plot_canvas
        w = c.winfo_width()
        h = c.winfo_height()
        if w < 60 or h < 80:
            return
        c.delete("all")

        pad_l, pad_r, pad_t, pad_b, gap = 42, 12, 12, 14, 18
        top_h = int((h - pad_t - pad_b - gap) * 0.58)
        bot_y0 = pad_t + top_h + gap
        bot_h = h - bot_y0 - pad_b
        pw = w - pad_l - pad_r

        c.create_rectangle(pad_l, pad_t, pad_l + pw, pad_t + top_h, outline="#2f3744")
        c.create_rectangle(pad_l, bot_y0, pad_l + pw, bot_y0 + bot_h, outline="#2f3744")

        p_min, p_max = 0.0, 145.0
        for g in (0, 30, 60, 90, 120):
            y = pad_t + top_h - ((g - p_min) / (p_max - p_min)) * top_h
            c.create_line(pad_l, y, pad_l + pw, y, fill="#222833")
            c.create_text(pad_l - 6, y, text=str(g), fill="#8b95a5", anchor="e", font=("Consolas", 8))

        off_lo = self.param_values["PL"]
        on_lo = self.param_values["NL"]
        for val, col in ((off_lo, "#5c2525"), (on_lo, "#2b4230")):
            y = pad_t + top_h - ((val - p_min) / (p_max - p_min)) * top_h
            if pad_t <= y <= pad_t + top_h:
                c.create_line(pad_l, y, pad_l + pw, y, fill=col, dash=(2, 4))

        for u_g in (0, 6, 12, 18, 24):
            y = bot_y0 + bot_h - (u_g / 24.0) * bot_h
            c.create_line(pad_l, y, pad_l + pw, y, fill="#222833")
            c.create_text(pad_l - 6, y, text=f"{u_g}V", fill="#76b879", anchor="e", font=("Consolas", 8))

        def draw_series(buf, y0, sh, ymin, ymax, color, width=1.6, dash=None):
            n = len(buf)
            if n < 2:
                return
            pts = []
            x_step = pw / max(1, PLOT_MAX_PTS - 1)
            start_x = pad_l + (PLOT_MAX_PTS - n) * x_step
            span = ymax - ymin
            for i, v in enumerate(buf):
                vc = max(ymin, min(ymax, v))
                pts.append(start_x + i * x_step)
                pts.append(y0 + sh - ((vc - ymin) / span) * sh)
            if dash:
                c.create_line(*pts, fill=color, width=width, dash=dash)
            else:
                c.create_line(*pts, fill=color, width=width)

        if self.show_rc.get():
            draw_series(self.hist_r, pad_t, top_h, p_min, p_max, "#c9854a", width=1.0)
            draw_series(self.hist_c, pad_t, top_h, p_min, p_max, "#9d7cd8", width=1.0)
        draw_series(self.hist_sp, pad_t, top_h, p_min, p_max, "#e5c07b", width=1.2, dash=(4, 4))
        draw_series(self.hist_p, pad_t, top_h, p_min, p_max, "#4fc3f7", width=2.0)

        draw_series(self.hist_u, bot_y0, bot_h, 0.0, 24.0, "#66bb6a", width=1.8)
        draw_series(self.hist_d, bot_y0, bot_h, -12.0, 12.0, "#ef5350", width=1.4)

        c.create_text(pad_l + 6, pad_t + 8, anchor="w", font=("Consolas", 8), fill="#4fc3f7", text="P (pos)")
        c.create_text(pad_l + 68, pad_t + 8, anchor="w", font=("Consolas", 8), fill="#e5c07b", text="SP")
        if self.show_rc.get():
            c.create_text(pad_l + 96, pad_t + 8, anchor="w", font=("Consolas", 8), fill="#c9854a", text="R")
            c.create_text(pad_l + 118, pad_t + 8, anchor="w", font=("Consolas", 8), fill="#9d7cd8", text="C")
        c.create_text(pad_l + 6, bot_y0 + 8, anchor="w", font=("Consolas", 8), fill="#66bb6a", text="U (0..24V)")
        c.create_text(pad_l + 86, bot_y0 + 8, anchor="w", font=("Consolas", 8), fill="#ef5350", text="D (-12..+12V)")

    # ---------------- Console & Presets ----------------
    def _log(self, msg: str):
        self.console.config(state=tk.NORMAL)
        self.console.insert(tk.END, msg + "\n")
        lines = int(self.console.index("end-1c").split(".")[0])
        if lines > 800:
            self.console.delete("1.0", f"{lines - 600}.0")
        if self.auto_scroll.get():
            self.console.see(tk.END)
        self.console.config(state=tk.DISABLED)

    def _clear_console(self):
        self.console.config(state=tk.NORMAL)
        self.console.delete("1.0", tk.END)
        self.console.config(state=tk.DISABLED)

    def export_csv(self):
        run = self._extract_last_on_run()
        samples = run if run else list(self.analysis_buf)
        if not samples:
            messagebox.showinfo("Export CSV", "No telemetry samples buffered yet. Run the Maglev first.")
            return

        default_dir = os.path.join(os.path.dirname(os.path.abspath(__file__)), "Maglev_Simulink")
        if not os.path.isdir(default_dir):
            default_dir = os.path.dirname(os.path.abspath(__file__))
        default_name = f"maglev_hw_{time.strftime('%Y%m%d_%H%M%S')}.csv"

        path = filedialog.asksaveasfilename(
            title="Export Hardware Telemetry CSV (for MATLAB/Simulink)",
            initialdir=default_dir,
            initialfile=default_name,
            defaultextension=".csv",
            filetypes=[("CSV files", "*.csv"), ("All files", "*.*")],
        )
        if not path:
            return

        t0 = samples[0]["t"]
        try:
            with open(path, "w", newline="", encoding="utf-8") as f:
                w = csv.writer(f)
                w.writerow(["t_s", "state", "P", "SP", "E", "R", "C", "U", "D", "K"])
                for s in samples:
                    w.writerow([
                        f"{s['t'] - t0:.4f}",
                        s["state"],
                        f"{s['p']:.2f}",
                        f"{s['sp']:.2f}",
                        f"{s['e']:.2f}",
                        f"{s['r']:.2f}",
                        f"{s['c']:.2f}",
                        f"{s['u']:.2f}",
                        f"{s['d']:.2f}",
                        f"{s['k']:.0f}",
                    ])
            dur = samples[-1]["t"] - t0
            msg = f"Exported {len(samples)} samples ({dur:.2f} s) to {os.path.basename(path)}."
            self._set_diag(msg, "#a5d6a7")
            self._log(f"[HOST] {msg} -> {path}")
        except Exception as e:
            messagebox.showerror("Export CSV Error", str(e))

    def save_preset(self):
        path = filedialog.asksaveasfilename(defaultextension=".json", filetypes=[("JSON", "*.json")])
        if not path:
            return
        with open(path, "w", encoding="utf-8") as f:
            json.dump(self.param_values, f, indent=2)
        self._log(f"[HOST] Saved preset: {path}")

    def load_preset(self):
        path = filedialog.askopenfilename(filetypes=[("JSON", "*.json")])
        if not path:
            return
        try:
            with open(path, "r", encoding="utf-8") as f:
                data = json.load(f)
            for p in PARAMS:
                if p.key in data:
                    self._set_param_ui(p.key, float(data[p.key]))
            self._log(f"[HOST] Loaded preset: {path} (click 'Send All' to push to Arduino).")
        except Exception as e:
            messagebox.showerror("Load Error", str(e))

    def copy_cpp(self):
        lines = []
        for p in PARAMS:
            v = self.param_values[p.key]
            if p.cpp_expr:
                lines.append(p.cpp_expr.format(v=v))
            elif p.is_int:
                ctype = "uint16_t" if p.key == "LM" else "uint8_t"
                lines.append(f"{ctype} {p.cpp_name} = {int(round(v))};")
            else:
                lines.append(f"float {p.cpp_name} = {v:.{max(1, p.decimals)}f}f;")
        lines.append("float DERIV_ALPHA = TS / (TAU_F + TS);")
        text = "\n".join(lines)
        self.root.clipboard_clear()
        self.root.clipboard_append(text)
        self._log("[HOST] Copied current constants as C++ declarations to clipboard.")

    def on_close(self):
        if self.cal_mode == "AUTO_CS":
            self._restore_cs_backup(send_off=True)
            # Best-effort synchronous flush before closing port
            while self.priority_queue and self.ser and self.ser.is_open:
                self._write_line(self.priority_queue.popleft())
                time.sleep(TX_INTERVAL_S)
        self.disconnect("Window closed.")
        self.root.destroy()


if __name__ == "__main__":
    root = tk.Tk()
    app = MaglevTunerApp(root)
    root.mainloop()