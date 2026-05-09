import csv
import threading
import time
import tkinter as tk
from datetime import datetime
from tkinter import filedialog, messagebox, ttk

try:
    from comm_layer import list_ports
    from core_logic import HandController
    from protocol import ENCODER_COUNT, MOTOR_ABS_CMD_MAX, MOTOR_ABS_CMD_MIN, MOTOR_COUNT, ControlMode
except ModuleNotFoundError as exc:
    missing = exc.name or str(exc)
    raise SystemExit(
        f"Missing Python dependency: {missing}\n"
        "Run this once in the desktop directory:\n"
        "  python -m pip install -r requirements.txt\n"
        "If that still fails, install the serial dependency directly:\n"
        "  python -m pip install pyserial\n"
    ) from exc


MOTOR_TO_BUS_SERVO = [
    (0, 1), (0, 2), (0, 3), (0, 4), (0, 5), (0, 6),
    (1, 7), (2, 8), (1, 9), (1, 10), (1, 11), (1, 12),
    (2, 13), (2, 14), (2, 15), (2, 16),
    (3, 17), (3, 18), (3, 19), (3, 20), (3, 21), (3, 22),
]

MOTOR_TO_JOINT = [
    0, 1, 2, 3, 4, 5, 6, 7,
    10, 9, 8, 11, 12, 13, 14, 15,
    16, 16, 17, 18, 19, 20,
]

FOCUS_MOTORS = tuple(range(MOTOR_COUNT))
DEFAULT_TOTAL_COUNTS = 200
DEFAULT_SPEED_COUNTS_PER_SEC = 80
DEFAULT_COMMAND_PERIOD_MS = 50
DEFAULT_SAMPLE_MS = 100
DEFAULT_LOAD_FILTER_ALPHA = 0.2
DEFAULT_LOAD_KALMAN_Q = 4.0
DEFAULT_LOAD_KALMAN_R = 80.0
DEFAULT_STAGE_WINDOW_MS = 180
DEFAULT_STAGE_ARM_DEG = 5.0
DEFAULT_STAGE_NO_FOLLOW_DEG = 0.8
DEFAULT_STAGE_REVERSE_DEG = 3.0
DEFAULT_STAGE_ACTIVE_LOAD = 120.0
DEFAULT_STAGE_HIGH_LOAD = 300.0
DEFAULT_STAGE_MIN_ABS_COUNTS = 100
DEFAULT_STAGE_CONFIRM_WINDOWS = 2
ABS_SATURATION_BLOCK_COUNTS = 30000

CSV_FIELDS = [
    "time",
    "elapsed_s",
    "motor",
    "joint",
    "bus",
    "servo_id",
    "direction",
    "command_target_abs",
    "servo_abs",
    "servo_raw",
    "servo_online",
    "raw_online",
    "load",
    "load_raw",
    "load_mag",
    "load_dir",
    "load_filt",
    "load_kalman",
    "speed",
    "voltage",
    "temperature",
    "actual_deg",
    "stage",
    "stage_note",
    "release_followed",
    "release_angle_sign",
    "window_abs_delta",
    "window_deg_delta",
    "window_ms",
    "total_counts",
    "speed_counts_per_s",
    "command_period_ms",
    "sequence_index",
    "note",
]


class LoadCurveTestUI:
    def __init__(self):
        self.root = tk.Tk()
        self.root.title("ServoAbs-Load Curve Test")
        self.root.geometry("980x720")

        self.controller = HandController()
        self.controller.register_update_callback(self._on_state_update)

        self._state_lock = threading.Lock()
        self._latest_state = None
        self._rows = []
        self._recording = False
        self._record_start_time = None
        self._last_sample_time = 0.0
        self._last_command_target = None
        self._last_direction = "idle"
        self._motion_thread = None
        self._motion_stop = threading.Event()
        self._load_filter = [None] * MOTOR_COUNT
        self._load_kalman = [None] * MOTOR_COUNT
        self._load_kalman_p = [1.0] * MOTOR_COUNT
        self._stage_track = [self._new_stage_tracker() for _ in range(MOTOR_COUNT)]
        self._hold_abs = None

        self.port_var = tk.StringVar(value="")
        self.status_var = tk.StringVar(value="Disconnected")
        self.motor_var = tk.StringVar(value="M08")
        self.joint_var = tk.StringVar(value="J10")
        self.total_counts_var = tk.StringVar(value=str(DEFAULT_TOTAL_COUNTS))
        self.speed_cps_var = tk.StringVar(value=str(DEFAULT_SPEED_COUNTS_PER_SEC))
        self.command_period_ms_var = tk.StringVar(value=str(DEFAULT_COMMAND_PERIOD_MS))
        self.sample_ms_var = tk.StringVar(value=str(DEFAULT_SAMPLE_MS))
        self.load_filter_alpha_var = tk.StringVar(value=str(DEFAULT_LOAD_FILTER_ALPHA))
        self.load_kalman_q_var = tk.StringVar(value=str(DEFAULT_LOAD_KALMAN_Q))
        self.load_kalman_r_var = tk.StringVar(value=str(DEFAULT_LOAD_KALMAN_R))
        self.stage_window_ms_var = tk.StringVar(value=str(DEFAULT_STAGE_WINDOW_MS))
        self.stage_arm_deg_var = tk.StringVar(value=str(DEFAULT_STAGE_ARM_DEG))
        self.guard_detect_var = tk.BooleanVar(value=True)
        self.record_var = tk.StringVar(value="Record: OFF")
        self.rows_var = tk.StringVar(value="0")

        self.bus_servo_var = tk.StringVar(value="-")
        self.servo_abs_var = tk.StringVar(value="-")
        self.servo_raw_var = tk.StringVar(value="-")
        self.load_var = tk.StringVar(value="-")
        self.speed_var = tk.StringVar(value="-")
        self.voltage_var = tk.StringVar(value="-")
        self.temp_var = tk.StringVar(value="-")
        self.actual_deg_var = tk.StringVar(value="-")
        self.online_var = tk.StringVar(value="-")
        self.stage_var = tk.StringVar(value="-")

        self._build_ui()
        self._refresh_ports()
        self._select_motor(8)

        self.root.protocol("WM_DELETE_WINDOW", self._on_close)
        self.root.after(120, self._poll_ui)

    def _build_ui(self):
        self.root.columnconfigure(0, weight=1)
        self.root.rowconfigure(4, weight=1)

        top = ttk.Frame(self.root, padding=10)
        top.grid(row=0, column=0, sticky="ew")
        top.columnconfigure(8, weight=1)

        ttk.Label(top, text="Port").grid(row=0, column=0, padx=(0, 6))
        self.port_combo = ttk.Combobox(top, textvariable=self.port_var, state="readonly", width=20)
        self.port_combo.grid(row=0, column=1, sticky="w")
        ttk.Button(top, text="Refresh", command=self._refresh_ports).grid(row=0, column=2, padx=4)
        ttk.Button(top, text="Connect", command=self._connect).grid(row=0, column=3, padx=4)
        ttk.Button(top, text="SAFE ENABLE", command=self._enable).grid(row=0, column=4, padx=4)
        ttk.Button(top, text="STOP", command=self._stop).grid(row=0, column=5, padx=4)
        ttk.Button(top, text="Disconnect", command=self._disconnect).grid(row=0, column=6, padx=4)
        ttk.Label(top, textvariable=self.status_var, foreground="#087").grid(row=0, column=7, padx=(12, 0))
        ttk.Button(top, text="Rebase All Abs", command=self._rebase_all_abs).grid(
            row=1, column=1, columnspan=2, sticky="w", pady=(6, 0)
        )
        ttk.Label(top, text="Use after servo power-cycle while P4 stayed on; then SAFE ENABLE again.").grid(
            row=1, column=3, columnspan=5, sticky="w", padx=(8, 0), pady=(6, 0)
        )

        ctrl = ttk.LabelFrame(self.root, text="Load Curve Control", padding=10)
        ctrl.grid(row=1, column=0, sticky="ew", padx=10, pady=(0, 8))
        for col in range(12):
            ctrl.columnconfigure(col, weight=0)
        ctrl.columnconfigure(11, weight=1)

        ttk.Label(ctrl, text="Motor").grid(row=0, column=0, sticky="w")
        self.motor_combo = ttk.Combobox(
            ctrl,
            textvariable=self.motor_var,
            state="readonly",
            values=[f"M{i:02d}" for i in FOCUS_MOTORS],
            width=8,
        )
        self.motor_combo.grid(row=0, column=1, sticky="w", padx=(6, 12))
        self.motor_combo.bind("<<ComboboxSelected>>", self._on_motor_changed)

        ttk.Label(ctrl, text="Joint").grid(row=0, column=2, sticky="w")
        self.joint_combo = ttk.Combobox(
            ctrl,
            textvariable=self.joint_var,
            state="readonly",
            values=[f"J{i:02d}" for i in range(ENCODER_COUNT)],
            width=8,
        )
        self.joint_combo.grid(row=0, column=3, sticky="w", padx=(6, 12))

        ttk.Label(ctrl, text="Bus / ID").grid(row=0, column=4, sticky="w")
        ttk.Label(ctrl, textvariable=self.bus_servo_var, width=14).grid(row=0, column=5, sticky="w", padx=(6, 12))

        ttk.Label(ctrl, text="Total Counts").grid(row=1, column=0, sticky="w", pady=(10, 0))
        ttk.Entry(ctrl, textvariable=self.total_counts_var, width=10).grid(row=1, column=1, sticky="w", padx=(6, 12), pady=(10, 0))
        ttk.Label(ctrl, text="Speed counts/s").grid(row=1, column=2, sticky="w", pady=(10, 0))
        ttk.Entry(ctrl, textvariable=self.speed_cps_var, width=10).grid(row=1, column=3, sticky="w", padx=(6, 12), pady=(10, 0))
        ttk.Label(ctrl, text="Cmd Period ms").grid(row=1, column=4, sticky="w", pady=(10, 0))
        ttk.Entry(ctrl, textvariable=self.command_period_ms_var, width=10).grid(row=1, column=5, sticky="w", padx=(6, 12), pady=(10, 0))
        ttk.Label(ctrl, text="Sample ms").grid(row=1, column=6, sticky="w", pady=(10, 0))
        ttk.Entry(ctrl, textvariable=self.sample_ms_var, width=10).grid(row=1, column=7, sticky="w", padx=(6, 12), pady=(10, 0))
        ttk.Label(ctrl, text="Load Filter Alpha").grid(row=1, column=8, sticky="w", pady=(10, 0))
        ttk.Entry(ctrl, textvariable=self.load_filter_alpha_var, width=8).grid(row=1, column=9, sticky="w", padx=(6, 12), pady=(10, 0))

        ttk.Button(ctrl, text="M- Run", command=lambda: self._run_motion(-1)).grid(row=2, column=0, columnspan=2, sticky="ew", pady=(12, 0))
        ttk.Button(ctrl, text="M+ Run", command=lambda: self._run_motion(1)).grid(row=2, column=2, columnspan=2, sticky="ew", padx=(8, 0), pady=(12, 0))
        ttk.Button(ctrl, text="Start Record", command=self._toggle_record).grid(row=2, column=4, columnspan=2, sticky="ew", padx=(8, 0), pady=(12, 0))
        ttk.Button(ctrl, text="Export CSV", command=self._export_csv).grid(row=2, column=6, columnspan=2, sticky="ew", padx=(8, 0), pady=(12, 0))
        ttk.Button(ctrl, text="Clear", command=self._clear_rows).grid(row=2, column=8, sticky="ew", padx=(8, 0), pady=(12, 0))
        ttk.Label(ctrl, textvariable=self.record_var, foreground="#b50").grid(row=2, column=9, padx=(12, 0), pady=(12, 0))
        ttk.Label(ctrl, text="Rows").grid(row=2, column=10, sticky="e", pady=(12, 0))
        ttk.Label(ctrl, textvariable=self.rows_var, width=8).grid(row=2, column=11, sticky="w", padx=(6, 0), pady=(12, 0))

        ttk.Label(ctrl, text="Kalman Q").grid(row=3, column=0, sticky="w", pady=(10, 0))
        ttk.Entry(ctrl, textvariable=self.load_kalman_q_var, width=8).grid(row=3, column=1, sticky="w", padx=(6, 12), pady=(10, 0))
        ttk.Label(ctrl, text="Kalman R").grid(row=3, column=2, sticky="w", pady=(10, 0))
        ttk.Entry(ctrl, textvariable=self.load_kalman_r_var, width=8).grid(row=3, column=3, sticky="w", padx=(6, 12), pady=(10, 0))
        ttk.Label(ctrl, text="Stage Win ms").grid(row=3, column=4, sticky="w", pady=(10, 0))
        ttk.Entry(ctrl, textvariable=self.stage_window_ms_var, width=10).grid(row=3, column=5, sticky="w", padx=(6, 12), pady=(10, 0))
        ttk.Label(ctrl, text="Arm Deg").grid(row=3, column=6, sticky="w", pady=(10, 0))
        ttk.Entry(ctrl, textvariable=self.stage_arm_deg_var, width=8).grid(row=3, column=7, sticky="w", padx=(6, 12), pady=(10, 0))
        ttk.Button(ctrl, text="Reset Selected Abs Counter", command=self._reset_selected_abs_counter).grid(
            row=3, column=8, columnspan=3, sticky="ew", padx=(8, 0), pady=(10, 0)
        )
        ttk.Checkbutton(ctrl, text="Guard detect only", variable=self.guard_detect_var).grid(
            row=3, column=11, sticky="w", padx=(8, 0), pady=(10, 0)
        )

        stats = ttk.LabelFrame(self.root, text="Live Signals", padding=10)
        stats.grid(row=2, column=0, sticky="ew", padx=10, pady=(0, 8))
        items = [
            ("ServoAbs", self.servo_abs_var),
            ("ServoRaw", self.servo_raw_var),
            ("Load", self.load_var),
            ("Speed", self.speed_var),
            ("Voltage", self.voltage_var),
            ("Temp", self.temp_var),
            ("ActualDeg", self.actual_deg_var),
            ("Online", self.online_var),
            ("Stage", self.stage_var),
        ]
        for i, (label, var) in enumerate(items):
            col = (i % 4) * 2
            row = i // 4
            ttk.Label(stats, text=label).grid(row=row, column=col, sticky="w", padx=(0, 8), pady=3)
            ttk.Label(stats, textvariable=var, width=16).grid(row=row, column=col + 1, sticky="w", padx=(0, 24), pady=3)

        hint = ttk.Label(
            self.root,
            text=(
                "Curve test: set Total Counts and Speed counts/s, then run M+ to tighten or M- to release. "
                "Raw load is decoded as load_mag=load&1023 and load_dir=load&1024. "
                "CSV records raw/mag/EWMA/Kalman load plus stage labels. ServoAbs near +/-30000 is a warning only; "
                "commands remain allowed so you can recover manually. Plot curves offline from exported CSV."
            ),
            foreground="#555",
            padding=(10, 0, 10, 8),
            wraplength=940,
        )
        hint.grid(row=3, column=0, sticky="ew")

        log_frame = ttk.LabelFrame(self.root, text="CSV-Only Capture", padding=10)
        log_frame.grid(row=4, column=0, sticky="nsew", padx=10, pady=(0, 10))
        log_frame.columnconfigure(0, weight=1)
        self.capture_hint_var = tk.StringVar(
            value="Realtime plotting is disabled for smooth motion. Export CSV, then draw/analyze curves offline."
        )
        ttk.Label(log_frame, textvariable=self.capture_hint_var, foreground="#555").grid(row=0, column=0, sticky="w")

    def _refresh_ports(self):
        ports = list_ports()
        values = [p[0] for p in ports]
        self.port_combo["values"] = values
        if values and self.port_var.get() not in values:
            self.port_var.set(values[0])
        elif not values:
            self.port_var.set("")

    def _connect(self):
        port = self.port_var.get().strip()
        if not port:
            messagebox.showwarning("No Port", "Please select a serial port first.")
            return
        self._disconnect()
        self.controller = HandController()
        self.controller.register_update_callback(self._on_state_update)
        ok = self.controller.initialize(port)
        if not ok:
            messagebox.showerror("Connect Failed", f"Could not connect to {port}.")
            return
        self.controller.set_control_mode(ControlMode.DIRECT_MOTOR)
        self.status_var.set(f"Connected: {port}")

    def _enable(self):
        snapshot = self._get_latest_state()
        if not snapshot or len(snapshot["servo_angles"]) != MOTOR_COUNT:
            messagebox.showwarning("No Servo Snapshot", "Wait until ServoAbs values are visible before ENABLE.")
            self.status_var.set("Blocked ENABLE: no ServoAbs snapshot")
            return
        self._safe_enable_from_snapshot(snapshot)
        self.status_var.set("SAFE ENABLED: hold targets frozen; only selected motor changes during run")

    def _stop(self):
        self._motion_stop.set()
        self.controller.stop()
        self._hold_abs = None
        self.status_var.set("Stopped")

    def _disconnect(self):
        self._motion_stop.set()
        try:
            self.controller.shutdown()
        except Exception:
            pass
        self._hold_abs = None
        self.status_var.set("Disconnected")

    def _selected_motor_index(self):
        text = self.motor_var.get().strip().upper()
        try:
            return max(0, min(MOTOR_COUNT - 1, int(text[1:])))
        except Exception:
            return 8

    def _selected_joint_index(self):
        text = self.joint_var.get().strip().upper()
        try:
            return max(0, min(ENCODER_COUNT - 1, int(text[1:])))
        except Exception:
            return 0

    def _on_motor_changed(self, _event=None):
        self._select_motor(self._selected_motor_index())

    def _select_motor(self, motor_index):
        self.motor_var.set(f"M{motor_index:02d}")
        joint = MOTOR_TO_JOINT[motor_index] if motor_index < len(MOTOR_TO_JOINT) else None
        if joint is not None:
            self.joint_var.set(f"J{joint:02d}")
        bus, sid = MOTOR_TO_BUS_SERVO[motor_index]
        self.bus_servo_var.set(f"bus{bus} / ID {sid}")
        self._last_command_target = None

    def _run_motion(self, direction):
        if self._motion_thread and self._motion_thread.is_alive():
            messagebox.showwarning("Busy", "A motion sequence is still running.")
            return
        total_counts = abs(self._safe_int(self.total_counts_var.get(), DEFAULT_TOTAL_COUNTS))
        speed_cps = abs(self._safe_float(self.speed_cps_var.get(), DEFAULT_SPEED_COUNTS_PER_SEC))
        period_ms = abs(self._safe_float(self.command_period_ms_var.get(), DEFAULT_COMMAND_PERIOD_MS))
        if total_counts <= 0 or speed_cps <= 0.0 or period_ms <= 0.0:
            messagebox.showwarning(
                "Invalid Motion Params",
                "Total Counts, Speed counts/s, and Cmd Period ms must all be greater than 0.",
            )
            return
        self._motion_stop.clear()
        self._motion_thread = threading.Thread(
            target=self._run_velocity_sequence_safe,
            args=(1 if direction >= 0 else -1, total_counts, speed_cps, period_ms),
            daemon=True,
        )
        self._motion_thread.start()

    def _run_velocity_sequence_safe(self, direction, total_counts, speed_cps, period_ms):
        try:
            self._run_velocity_sequence(direction, total_counts, speed_cps, period_ms)
        except Exception as exc:
            self.root.after(0, lambda: self.status_var.set(f"Run failed: {exc}"))

    def _run_velocity_sequence(self, direction, total_counts, speed_cps, period_ms):
        snapshot = self._get_latest_state()
        motor = self._selected_motor_index()
        if not snapshot or len(snapshot["servo_angles"]) != MOTOR_COUNT:
            self.status_var.set("Blocked: no ServoAbs snapshot")
            return
        if self._has_saturated_servo(snapshot):
            self.status_var.set("Warning: ServoAbs near +/-30000; motion allowed for recovery")

        if self._hold_abs is None or len(self._hold_abs) != MOTOR_COUNT:
            self._safe_enable_from_snapshot(snapshot)

        start_abs = int(snapshot["servo_angles"][motor])
        final_abs = self._clamp_abs(start_abs + direction * total_counts)
        move_counts = abs(final_abs - start_abs)
        if move_counts == 0:
            self.status_var.set("Blocked: target is already at command limit; try opposite direction")
            return

        self._stage_track[motor] = self._new_stage_tracker()
        counts_per_tick = speed_cps * period_ms / 1000.0
        sent_counts = 0.0
        sequence_index = 0
        while sent_counts < move_counts:
            if self._motion_stop.is_set():
                return
            sent_counts = min(move_counts, sent_counts + counts_per_tick)
            command_counts = int(round(sent_counts))
            target = start_abs + direction * command_counts
            sequence_index += 1
            ok, note = self._send_abs_target(target, direction, sequence_index)
            self._capture_row("M+" if direction > 0 else "M-", note, sequence_index)
            if not ok:
                return
            time.sleep(period_ms / 1000.0)
        self.status_var.set(
            f"{'M+' if direction > 0 else 'M-'} done target={final_abs}; "
            f"user speed={speed_cps:g} counts/s period={period_ms:g} ms"
        )

    def _safe_enable_from_snapshot(self, snapshot):
        self._hold_abs = [int(v) for v in snapshot["servo_angles"]]
        self.controller.set_control_mode(ControlMode.DIRECT_MOTOR)
        self.controller.set_motor_positions_absolute(self._hold_abs)
        self.controller.start()

    def _send_abs_target(self, target, direction, sequence_index):
        snapshot = self._get_latest_state()
        motor = self._selected_motor_index()
        if not snapshot or len(snapshot["servo_angles"]) != MOTOR_COUNT:
            self.status_var.set("Blocked: no ServoAbs snapshot")
            return False, "blocked_no_servo_snapshot"
        if self._has_saturated_servo(snapshot):
            self.status_var.set("Warning: ServoAbs near +/-30000; command allowed for recovery")

        target = self._clamp_abs(target)
        if self._hold_abs is None or len(self._hold_abs) != MOTOR_COUNT:
            self._hold_abs = [int(v) for v in snapshot["servo_angles"]]
        targets = list(self._hold_abs)
        targets[motor] = target

        self.controller.set_control_mode(ControlMode.DIRECT_MOTOR)
        self.controller.set_motor_positions_absolute(targets)
        self._hold_abs = list(targets)
        self._last_command_target = target
        self._last_direction = "M+" if direction > 0 else "M-"
        self.status_var.set(f"{self._last_direction} target={target} seq={sequence_index}")
        return True, "command"

    def _has_saturated_servo(self, snapshot):
        for value in snapshot.get("servo_angles", []):
            if abs(int(value)) >= ABS_SATURATION_BLOCK_COUNTS:
                return True
        return False

    def _toggle_record(self):
        self._recording = not self._recording
        if self._recording:
            self._record_start_time = time.time()
            self._last_sample_time = 0.0
            self._reset_stage_tracks()
            self.record_var.set("Record: ON")
            self.status_var.set("Recording")
        else:
            self.record_var.set("Record: OFF")
            self.status_var.set("Recording stopped")

    def _clear_rows(self):
        self._rows.clear()
        self.rows_var.set("0")
        self._reset_stage_tracks()

    def _reset_selected_abs_counter(self):
        motor = self._selected_motor_index()
        self._motion_stop.set()
        try:
            self.controller.reset_motor_abs_counter(motor)
        except Exception as exc:
            messagebox.showerror("Reset Failed", f"Could not send reset command for M{motor:02d}:\n{exc}")
            return
        self._hold_abs = None
        self._last_command_target = None
        self._stage_track[motor] = self._new_stage_tracker()
        self.status_var.set(
            f"Requested abs-counter reset for M{motor:02d}; wait for ServoAbs to refresh, then run slowly."
        )
        self._capture_row("idle", f"reset_motor_abs_M{motor:02d}", "")

    def _rebase_all_abs(self):
        self._motion_stop.set()
        try:
            self.controller.stop()
            for motor in range(MOTOR_COUNT):
                self.controller.reset_motor_abs_counter(motor)
                time.sleep(0.01)
        except Exception as exc:
            messagebox.showerror("Rebase Failed", f"Could not rebase all abs counters:\n{exc}")
            return
        self._hold_abs = None
        self._last_command_target = None
        self._last_direction = "idle"
        self._reset_stage_tracks()
        self.status_var.set("STOP + rebase all abs counters sent; wait for ServoAbs refresh, then SAFE ENABLE.")
        self._capture_row("idle", "rebase_all_abs", "")

    def _export_csv(self):
        if not self._rows:
            messagebox.showwarning("No Data", "No rows to export yet.")
            return
        default_name = f"load_curve_{datetime.now().strftime('%Y%m%d_%H%M%S')}.csv"
        path = filedialog.asksaveasfilename(
            title="Export Load Curve CSV",
            defaultextension=".csv",
            initialfile=default_name,
            filetypes=[("CSV", "*.csv"), ("All Files", "*.*")],
        )
        if not path:
            return
        with open(path, "w", newline="", encoding="utf-8-sig") as f:
            writer = csv.DictWriter(f, fieldnames=CSV_FIELDS)
            writer.writeheader()
            writer.writerows(self._rows)
        self.status_var.set(f"Exported: {path}")

    def _on_state_update(self, state):
        snapshot = {
            "timestamp": float(getattr(state, "timestamp", time.time())),
            "encoder_angles": list(getattr(state, "encoder_angles_deg", [])),
            "servo_angles": list(getattr(state, "servo_angles", [])),
            "servo_online": list(getattr(state, "servo_online", [])),
            "servo_raw": list(getattr(state, "servo_raw_positions", [])),
            "servo_raw_online": list(getattr(state, "servo_raw_online", [])),
            "servo_speed": list(getattr(state, "servo_speed", [])),
            "servo_load": list(getattr(state, "servo_load", [])),
            "servo_voltage": list(getattr(state, "servo_voltage", [])),
            "servo_temperature": list(getattr(state, "servo_temperature", [])),
        }
        load_mag = []
        load_dir = []
        load_filt = []
        load_kalman = []
        alpha = self._load_filter_alpha()
        for i in range(MOTOR_COUNT):
            raw = int(snapshot["servo_load"][i]) if i < len(snapshot["servo_load"]) else 0
            mag, direction_bit = self._decode_load(raw)
            load_mag.append(mag)
            load_dir.append(direction_bit)
            prev = self._load_filter[i]
            filt = float(mag) if prev is None else alpha * float(mag) + (1.0 - alpha) * float(prev)
            self._load_filter[i] = filt
            load_filt.append(filt)
            load_kalman.append(self._kalman_update(i, mag))
        snapshot["servo_load_mag"] = load_mag
        snapshot["servo_load_dir"] = load_dir
        snapshot["servo_load_filt"] = load_filt
        snapshot["servo_load_kalman"] = load_kalman
        with self._state_lock:
            self._latest_state = snapshot

    def _get_latest_state(self):
        with self._state_lock:
            if self._latest_state is None:
                return None
            return dict(self._latest_state)

    def _poll_ui(self):
        self._update_live_view()
        now = time.time()
        if self._recording:
            sample_s = max(0.02, self._safe_int(self.sample_ms_var.get(), DEFAULT_SAMPLE_MS) / 1000.0)
            if now - self._last_sample_time >= sample_s:
                self._capture_row(self._last_direction, "sample", "")
                self._last_sample_time = now
        self.root.after(150, self._poll_ui)

    def _update_live_view(self):
        snapshot = self._get_latest_state()
        if not snapshot:
            return
        motor = self._selected_motor_index()
        joint = self._selected_joint_index()
        self.servo_abs_var.set(self._list_text(snapshot["servo_angles"], motor))
        self.servo_raw_var.set(self._list_text(snapshot["servo_raw"], motor))
        raw_load = self._list_get(snapshot["servo_load"], motor, None)
        load_mag = self._list_get(snapshot.get("servo_load_mag", []), motor, None)
        load_dir = self._list_get(snapshot.get("servo_load_dir", []), motor, None)
        load_filt = self._list_get(snapshot.get("servo_load_filt", []), motor, None)
        load_kalman = self._list_get(snapshot.get("servo_load_kalman", []), motor, None)
        if raw_load is None:
            self.load_var.set("-")
        else:
            self.load_var.set(
                f"raw={int(raw_load)} mag={int(load_mag)} dir={int(load_dir)} "
                f"filt={float(load_filt):.1f} kal={float(load_kalman):.1f}"
            )
        self.speed_var.set(self._list_text(snapshot["servo_speed"], motor))
        self.voltage_var.set(self._list_text(snapshot["servo_voltage"], motor))
        self.temp_var.set(self._list_text(snapshot["servo_temperature"], motor))
        online = self._list_get(snapshot["servo_online"], motor, False)
        raw_online = self._list_get(snapshot["servo_raw_online"], motor, False)
        self.online_var.set(f"servo={'yes' if online else 'no'} / raw={'yes' if raw_online else 'no'}")
        actual = self._list_get(snapshot["encoder_angles"], joint, None)
        self.actual_deg_var.set("-" if actual is None else f"{float(actual):.3f}")
        track = self._stage_track[motor]
        self.stage_var.set(track.get("stage", "-"))

    def _capture_row(self, direction, note, repeat_index):
        snapshot = self._get_latest_state()
        if not snapshot:
            return
        motor = self._selected_motor_index()
        joint = self._selected_joint_index()
        bus, sid = MOTOR_TO_BUS_SERVO[motor]
        now = time.time()
        elapsed = 0.0 if self._record_start_time is None else now - self._record_start_time
        row = {
            "time": datetime.now().strftime("%H:%M:%S.%f")[:-3],
            "elapsed_s": f"{elapsed:.3f}",
            "motor": f"M{motor:02d}",
            "joint": f"J{joint:02d}",
            "bus": f"bus{bus}",
            "servo_id": sid,
            "direction": direction,
            "command_target_abs": "" if self._last_command_target is None else int(self._last_command_target),
            "servo_abs": self._list_get(snapshot["servo_angles"], motor, ""),
            "servo_raw": self._list_get(snapshot["servo_raw"], motor, ""),
            "servo_online": int(bool(self._list_get(snapshot["servo_online"], motor, False))),
            "raw_online": int(bool(self._list_get(snapshot["servo_raw_online"], motor, False))),
            "load": self._list_get(snapshot.get("servo_load_mag", []), motor, ""),
            "load_raw": self._list_get(snapshot["servo_load"], motor, ""),
            "load_mag": self._list_get(snapshot.get("servo_load_mag", []), motor, ""),
            "load_dir": self._list_get(snapshot.get("servo_load_dir", []), motor, ""),
            "load_filt": self._format_float(self._list_get(snapshot.get("servo_load_filt", []), motor, "")),
            "load_kalman": self._format_float(self._list_get(snapshot.get("servo_load_kalman", []), motor, "")),
            "speed": self._list_get(snapshot["servo_speed"], motor, ""),
            "voltage": self._list_get(snapshot["servo_voltage"], motor, ""),
            "temperature": self._list_get(snapshot["servo_temperature"], motor, ""),
            "actual_deg": self._format_float(self._list_get(snapshot["encoder_angles"], joint, "")),
            "total_counts": self._safe_int(self.total_counts_var.get(), DEFAULT_TOTAL_COUNTS),
            "speed_counts_per_s": self._format_float(self._safe_float(self.speed_cps_var.get(), DEFAULT_SPEED_COUNTS_PER_SEC)),
            "command_period_ms": self._format_float(self._safe_float(self.command_period_ms_var.get(), DEFAULT_COMMAND_PERIOD_MS)),
            "sequence_index": repeat_index,
            "note": note,
        }
        if bool(self.guard_detect_var.get()):
            row.update(self._classify_guard_detect(motor, direction, row, now))
        else:
            row.update(self._stage_result("RAW_RECORD", "guard detect disabled", False, 0, 0, 0.0, 0))
        self._rows.append(row)
        self.rows_var.set(str(len(self._rows)))
        self.stage_var.set(row.get("stage", "-"))

    def _new_stage_tracker(self):
        return {
            "last_direction": "idle",
            "start_abs": None,
            "start_deg": None,
            "release_followed": False,
            "release_angle_sign": 0,
            "samples": [],
            "suspect_count": 0,
            "stage": "-",
        }

    def _reset_stage_tracks(self):
        self._stage_track = [self._new_stage_tracker() for _ in range(MOTOR_COUNT)]
        self.stage_var.set("-")

    def _classify_guard_detect(self, motor, direction, row, now):
        servo_abs = self._float_or_none(row.get("servo_abs"))
        actual_deg = self._float_or_none(row.get("actual_deg"))
        if servo_abs is None or actual_deg is None:
            return self._stage_result("NO_SIGNAL", "missing_abs_or_angle", False, 0, 0, 0.0, 0)

        track = self._stage_track[motor]
        if direction != track.get("last_direction"):
            track.clear()
            track.update(self._new_stage_tracker())
            track["last_direction"] = direction
            track["start_abs"] = servo_abs
            track["start_deg"] = actual_deg

        track["samples"].append((now, servo_abs, actual_deg))
        cutoff = now - (self._stage_window_ms() / 1000.0)
        track["samples"] = [sample for sample in track["samples"] if sample[0] >= cutoff]
        base_time, base_abs, base_deg = track["samples"][0]
        window_abs_delta = servo_abs - base_abs
        window_deg_delta = actual_deg - base_deg
        window_ms = int(round((now - base_time) * 1000.0))

        start_deg = track["start_deg"] if track["start_deg"] is not None else actual_deg
        cumulative_deg = actual_deg - start_deg
        if not track.get("release_followed", False) and abs(cumulative_deg) >= self._stage_arm_deg():
            track["release_followed"] = True
            track["release_angle_sign"] = self._sign(cumulative_deg)

        if direction not in ("M+", "M-"):
            track["suspect_count"] = 0
            stage, note = "IDLE", "not running"
        elif not track.get("release_followed", False):
            track["suspect_count"] = 0
            stage, note = "GUARD_ARMING", "waiting for joint follow >= arm_follow_deg"
        else:
            servo_moved = abs(window_abs_delta) >= self._stage_min_abs_counts()
            angle_stall = abs(window_deg_delta) <= DEFAULT_STAGE_NO_FOLLOW_DEG
            if servo_moved and angle_stall:
                track["suspect_count"] = int(track.get("suspect_count", 0)) + 1
            else:
                track["suspect_count"] = 0

            if track["suspect_count"] >= DEFAULT_STAGE_CONFIRM_WINDOWS:
                stage = "GUARD_TRIGGER"
                note = (
                    f"servo moved >= {self._stage_min_abs_counts()} counts, "
                    f"actual <= {DEFAULT_STAGE_NO_FOLLOW_DEG} deg, "
                    f"confirm={track['suspect_count']}"
                )
                self.status_var.set(f"Guard detect point: {row.get('motor')} {row.get('joint')} {row.get('time')}")
            elif track["suspect_count"] > 0:
                stage = "GUARD_SUSPECT"
                note = f"suspect {track['suspect_count']}/{DEFAULT_STAGE_CONFIRM_WINDOWS}"
            else:
                stage = "GUARD_TRACKING"
                note = "armed, joint still tracking or servo not enough"

        track["stage"] = stage
        return self._stage_result(
            stage,
            note,
            track.get("release_followed", False),
            track.get("release_angle_sign", 0),
            int(round(window_abs_delta)),
            window_deg_delta,
            window_ms,
        )

    def _classify_stage(self, motor, direction, row, now):
        servo_abs = self._float_or_none(row.get("servo_abs"))
        actual_deg = self._float_or_none(row.get("actual_deg"))
        load_kalman = self._float_or_none(row.get("load_kalman"))
        if servo_abs is None or actual_deg is None:
            return self._stage_result("NO_SIGNAL", "missing_abs_or_angle", False, 0, 0, 0.0, 0)

        track = self._stage_track[motor]
        if direction != track.get("last_direction"):
            track.clear()
            track.update(self._new_stage_tracker())
            track["last_direction"] = direction
            track["start_abs"] = servo_abs
            track["start_deg"] = actual_deg

        track["samples"].append((now, servo_abs, actual_deg))
        window_s = max(0.1, self._stage_window_ms() / 1000.0)
        cutoff = now - window_s
        track["samples"] = [sample for sample in track["samples"] if sample[0] >= cutoff]
        base_time, base_abs, base_deg = track["samples"][0]
        window_abs_delta = servo_abs - base_abs
        window_deg_delta = actual_deg - base_deg
        window_ms = int(round((now - base_time) * 1000.0))

        start_abs = track["start_abs"] if track["start_abs"] is not None else servo_abs
        start_deg = track["start_deg"] if track["start_deg"] is not None else actual_deg
        cumulative_deg = actual_deg - start_deg

        if direction not in ("M+", "M-"):
            stage = "IDLE"
            note = "not_running"
        elif direction == "M+":
            stage, note = self._classify_tighten_stage(window_abs_delta, window_deg_delta, load_kalman)
        else:
            stage, note = self._classify_release_stage(track, cumulative_deg, window_abs_delta, window_deg_delta, load_kalman)

        track["stage"] = stage
        return self._stage_result(
            stage,
            note,
            track.get("release_followed", False),
            track.get("release_angle_sign", 0),
            int(round(window_abs_delta)),
            window_deg_delta,
            window_ms,
        )

    def _classify_tighten_stage(self, window_abs_delta, window_deg_delta, load_kalman):
        moving = abs(window_abs_delta) >= self._stage_min_abs_counts()
        no_follow = abs(window_deg_delta) <= DEFAULT_STAGE_NO_FOLLOW_DEG
        high_load = (load_kalman or 0.0) >= DEFAULT_STAGE_HIGH_LOAD
        active_load = (load_kalman or 0.0) >= DEFAULT_STAGE_ACTIVE_LOAD
        if moving and no_follow and high_load:
            return "TIGHTEN_HARD_LOAD", "M+ moving, angle no-follow, high load"
        if moving and no_follow and active_load:
            return "TIGHTEN_NO_FOLLOW", "M+ moving, angle no-follow, active load"
        if moving:
            return "TIGHTEN_TRACKING", "M+ moving"
        return "TIGHTEN_OBSERVE", "waiting for M+ movement"

    def _classify_release_stage(self, track, cumulative_deg, window_abs_delta, window_deg_delta, load_kalman):
        arm_deg = self._stage_arm_deg()
        no_follow_eps = DEFAULT_STAGE_NO_FOLLOW_DEG
        reverse_eps = DEFAULT_STAGE_REVERSE_DEG
        min_abs = self._stage_min_abs_counts()
        load_value = load_kalman or 0.0

        if not track.get("release_followed", False) and abs(cumulative_deg) >= arm_deg:
            track["release_followed"] = True
            track["release_angle_sign"] = self._sign(cumulative_deg)

        release_sign = int(track.get("release_angle_sign", 0))
        moving = abs(window_abs_delta) >= min_abs
        no_follow = moving and abs(window_deg_delta) <= no_follow_eps
        active_load = load_value >= DEFAULT_STAGE_ACTIVE_LOAD
        high_load = load_value >= DEFAULT_STAGE_HIGH_LOAD

        if not track.get("release_followed", False):
            if moving and abs(cumulative_deg) < arm_deg:
                return "P0_RELEASE_OBSERVE", "not armed: waiting for joint to follow first"
            return "P0_RELEASE_START", "not armed: beginning release"

        reverse = release_sign != 0 and (window_deg_delta * release_sign) <= -reverse_eps
        normal_follow = release_sign != 0 and (window_deg_delta * release_sign) >= no_follow_eps

        if reverse:
            return "P3_REVERSE_WINDING", "joint moved opposite to normal release"
        if no_follow and high_load:
            return "P4_HARD_TENSION", "release no-follow with high load"
        if no_follow and active_load:
            return "P2_NO_FOLLOW_ACTIVE_LOAD", "release no-follow with active load"
        if no_follow:
            return "P2_NO_FOLLOW_LOW_LOAD", "release no-follow, load not high"
        if normal_follow:
            return "P1_NORMAL_RELEASE", "joint follows release direction"
        return "P1_RELEASE_TRACKING", "armed and tracking"

    def _stage_result(self, stage, note, followed, angle_sign, window_abs_delta, window_deg_delta, window_ms):
        return {
            "stage": stage,
            "stage_note": note,
            "release_followed": int(bool(followed)),
            "release_angle_sign": int(angle_sign),
            "window_abs_delta": int(window_abs_delta),
            "window_deg_delta": self._format_float(window_deg_delta),
            "window_ms": int(window_ms),
        }

    def _list_get(self, values, index, default):
        try:
            if 0 <= index < len(values):
                return values[index]
        except Exception:
            pass
        return default

    def _list_text(self, values, index):
        value = self._list_get(values, index, None)
        return "-" if value is None else str(int(value))

    def _format_float(self, value):
        try:
            return f"{float(value):.3f}"
        except Exception:
            return ""

    def _decode_load(self, raw_load):
        raw = int(raw_load)
        return raw & 0x03FF, 1 if (raw & 0x0400) else 0

    def _load_filter_alpha(self):
        try:
            alpha = float(self.load_filter_alpha_var.get())
        except Exception:
            alpha = DEFAULT_LOAD_FILTER_ALPHA
        return max(0.01, min(1.0, alpha))

    def _load_kalman_q(self):
        try:
            value = float(self.load_kalman_q_var.get())
        except Exception:
            value = DEFAULT_LOAD_KALMAN_Q
        return max(0.001, min(1000.0, value))

    def _load_kalman_r(self):
        try:
            value = float(self.load_kalman_r_var.get())
        except Exception:
            value = DEFAULT_LOAD_KALMAN_R
        return max(0.001, min(10000.0, value))

    def _kalman_update(self, motor, measurement):
        z = float(measurement)
        q = self._load_kalman_q()
        r = self._load_kalman_r()
        x = self._load_kalman[motor]
        p = self._load_kalman_p[motor]
        if x is None:
            self._load_kalman[motor] = z
            self._load_kalman_p[motor] = 1.0
            return z
        p = float(p) + q
        k = p / (p + r)
        x = float(x) + k * (z - float(x))
        p = (1.0 - k) * p
        self._load_kalman[motor] = x
        self._load_kalman_p[motor] = p
        return x

    def _stage_window_ms(self):
        return max(20, self._safe_int(self.stage_window_ms_var.get(), DEFAULT_STAGE_WINDOW_MS))

    def _stage_arm_deg(self):
        try:
            value = float(self.stage_arm_deg_var.get())
        except Exception:
            value = DEFAULT_STAGE_ARM_DEG
        return max(0.5, min(45.0, value))

    def _stage_min_abs_counts(self):
        return DEFAULT_STAGE_MIN_ABS_COUNTS

    def _float_or_none(self, value):
        try:
            if value == "":
                return None
            return float(value)
        except Exception:
            return None

    def _sign(self, value):
        if value > 0:
            return 1
        if value < 0:
            return -1
        return 0

    def _safe_int(self, text, default):
        try:
            return int(float(text))
        except Exception:
            return int(default)

    def _safe_float(self, text, default):
        try:
            return float(text)
        except Exception:
            return float(default)

    def _clamp_abs(self, value):
        return max(MOTOR_ABS_CMD_MIN, min(MOTOR_ABS_CMD_MAX, int(value)))

    def _on_close(self):
        self._disconnect()
        self.root.destroy()

    def run(self):
        self.root.mainloop()


def main():
    app = LoadCurveTestUI()
    app.run()


if __name__ == "__main__":
    main()
