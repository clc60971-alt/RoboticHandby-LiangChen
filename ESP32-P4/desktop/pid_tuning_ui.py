import threading
import time
import tkinter as tk
from datetime import datetime
from tkinter import messagebox, ttk

from comm_layer import list_ports
from core_logic import HandController
from protocol import ENCODER_COUNT, ControlMode


PID_PARAM_LABELS = [
    "kp",
    "ki",
    "kd",
    "deadband",
    "int_limit",
    "out_limit",
]

JOINT_TO_BUS_SERVO = [
    (0, 1), (0, 2), (0, 3), (0, 4), (0, 5), (0, 6), (1, 7), (2, 8),
    (1, 11), (1, 10), (1, 9), (1, 12), (2, 13), (2, 14), (2, 15), (2, 16),
    (3, 17), (3, 19), (3, 20), (3, 21), (3, 22),
]

JOINT_TO_MOTOR_CHANNEL = [
    0, 1, 2, 3, 4, 5, 6, 7,
    10, 9, 8, 11, 12, 13, 14, 15,
    16, 18, 19, 20, 21,
]

PID_PRESETS = [
    {
        "name": "P1 Conservative",
        "outer": [14.0, 0.0, 0.40, 0.0, 100.0, 450.0],
        "inner": [1.20, 0.0, 0.00, 0.0, 0.0, 30719.0],
        "step_deg": 0.5,
        "note": "First safe trial. Start here if the finger is still mechanically unfamiliar.",
    },
    {
        "name": "P2 Current Default",
        "outer": [16.5, 0.0, 0.50, 0.0, 100.0, 600.0],
        "inner": [1.00, 0.0, 0.00, 0.0, 0.0, 30719.0],
        "step_deg": 0.5,
        "note": "Matches current firmware default values.",
    },
    {
        "name": "P3 Faster Outer",
        "outer": [18.0, 0.0, 0.60, 0.0, 100.0, 700.0],
        "inner": [1.40, 0.0, 0.00, 0.0, 0.0, 30719.0],
        "step_deg": 0.5,
        "note": "For slow tracking. Watch overshoot on release carefully.",
    },
    {
        "name": "P4 Stronger Inner",
        "outer": [16.5, 0.0, 0.50, 0.0, 100.0, 600.0],
        "inner": [1.80, 0.0, 0.08, 0.0, 0.0, 30719.0],
        "step_deg": 0.5,
        "note": "Tightens servo-position loop. Stop if motor jitter appears.",
    },
    {
        "name": "P5 Damped Release",
        "outer": [15.0, 0.0, 0.80, 0.10, 100.0, 550.0],
        "inner": [1.50, 0.0, 0.05, 0.0, 0.0, 30719.0],
        "step_deg": 0.5,
        "note": "Useful when release overshoots or reverse-guard false alarms happen.",
    },
]

JOINT_SAFE_RANGES_DEG = {
    8: (-140.5, -66.0),
    9: (-170.0, -69.0),
    10: (-43.0, 8.5),
    11: (-108.5, 13.0),
}

SAFE_JOINT_SET = set(JOINT_SAFE_RANGES_DEG.keys())
MAX_PID_STEP_DEG = 3.0
DEFAULT_MAX_DELTA_FROM_ACTUAL_DEG = 3.0
DEFAULT_TRAVEL_LIMIT_FROM_START_DEG = 10.0


class PidTuningUI:
    def __init__(self):
        self.root = tk.Tk()
        self.root.title("PID Tuning UI")
        self.root.geometry("1260x900")

        self.controller = HandController()
        self.controller.register_update_callback(self._on_state_update)

        self._state_lock = threading.Lock()
        self._latest_state = None
        self._last_auto_log_time = 0.0
        self._command_targets = [0.0] * ENCODER_COUNT
        self._command_target_initialized = [False] * ENCODER_COUNT
        self._travel_start_targets = [None] * ENCODER_COUNT
        self._soft_zero_bias = [0.0] * ENCODER_COUNT

        self.port_var = tk.StringVar(value="")
        self.status_var = tk.StringVar(value="Disconnected")
        self.joint_var = tk.StringVar(value="J08")
        self.bus_servo_var = tk.StringVar(value="-")
        self.safe_range_var = tk.StringVar(value="unlimited")
        self.soft_zero_var = tk.StringVar(value="0.0")
        self.max_delta_var = tk.StringVar(value="3.0")
        self.travel_limit_var = tk.StringVar(value="10.0")
        self.step_deg_var = tk.StringVar(value="0.5")
        self.target_deg_var = tk.StringVar(value="0.0")
        self.note_var = tk.StringVar(value="")
        self.snapshot_count_var = tk.StringVar(value="0")
        self.auto_log_var = tk.BooleanVar(value=False)

        self.target_live_var = tk.StringVar(value="-")
        self.actual_live_var = tk.StringVar(value="-")
        self.err_live_var = tk.StringVar(value="-")
        self.loop1_live_var = tk.StringVar(value="-")
        self.loop2_actual_live_var = tk.StringVar(value="-")
        self.loop2_out_live_var = tk.StringVar(value="-")
        self.cmd_target_pos_live_var = tk.StringVar(value="-")
        self.cmd_valid_live_var = tk.StringVar(value="-")
        self.reverse_fault_live_var = tk.StringVar(value="-")
        self.servo_abs_live_var = tk.StringVar(value="-")
        self.servo_online_live_var = tk.StringVar(value="-")

        self.outer_vars = [tk.StringVar() for _ in PID_PARAM_LABELS]
        self.inner_vars = [tk.StringVar() for _ in PID_PARAM_LABELS]

        self._build_ui()
        self._refresh_ports()
        self._load_preset(0, apply_to_device=False)

        self.root.protocol("WM_DELETE_WINDOW", self._on_close)
        self.root.after(100, self._poll_ui)

    def _build_ui(self):
        self.root.columnconfigure(0, weight=1)
        self.root.rowconfigure(4, weight=1)

        top = ttk.Frame(self.root, padding=10)
        top.grid(row=0, column=0, sticky="ew")
        for col in range(8):
            top.columnconfigure(col, weight=0)
        top.columnconfigure(8, weight=1)

        ttk.Label(top, text="Port").grid(row=0, column=0, padx=(0, 6))
        self.port_combo = ttk.Combobox(top, textvariable=self.port_var, state="readonly", width=18)
        self.port_combo.grid(row=0, column=1, sticky="w")
        ttk.Button(top, text="Refresh", command=self._refresh_ports).grid(row=0, column=2, padx=6)
        ttk.Button(top, text="Connect", command=self._connect).grid(row=0, column=3, padx=(0, 6))
        ttk.Button(top, text="Disconnect", command=self._disconnect).grid(row=0, column=4)
        ttk.Label(top, textvariable=self.status_var, foreground="#0b5").grid(row=0, column=5, padx=(12, 0))
        ttk.Label(
            top,
            text="Workflow: Connect -> ENABLE -> apply PID -> use +/- Step only -> observe joint debug -> log result",
        ).grid(row=0, column=8, sticky="w", padx=(12, 0))

        ops = ttk.LabelFrame(self.root, text="Core Commands", padding=10)
        ops.grid(row=1, column=0, sticky="ew", padx=10, pady=(0, 8))
        ttk.Button(ops, text="ENABLE / START", command=self._cmd_start).grid(row=0, column=0, padx=4, pady=4)
        ttk.Button(ops, text="STOP", command=self._cmd_stop).grid(row=0, column=1, padx=4, pady=4)
        ttk.Button(ops, text="RESET", command=self._cmd_reset).grid(row=0, column=2, padx=4, pady=4)
        ttk.Label(
            ops,
            text="This page is for Whole-Hand PID mode. Safety mode is enabled: only micro-step commands are allowed, and every command is clamped near current actual angle.",
        ).grid(row=0, column=3, sticky="w", padx=(16, 0))

        body = ttk.Frame(self.root, padding=(10, 0, 10, 0))
        body.grid(row=2, column=0, sticky="nsew")
        body.columnconfigure(0, weight=1)
        body.columnconfigure(1, weight=1)

        control = ttk.LabelFrame(body, text="Single Joint Step Test", padding=10)
        control.grid(row=0, column=0, sticky="nsew", padx=(0, 6))
        for col in range(4):
            control.columnconfigure(col, weight=1 if col == 1 else 0)

        ttk.Label(control, text="Joint").grid(row=0, column=0, sticky="w")
        self.joint_combo = ttk.Combobox(
            control,
            textvariable=self.joint_var,
            state="readonly",
            values=[f"J{i:02d}" for i in range(ENCODER_COUNT)],
            width=10,
        )
        self.joint_combo.grid(row=0, column=1, sticky="w")
        self.joint_combo.bind("<<ComboboxSelected>>", self._on_joint_changed)
        ttk.Label(control, text="Bus / ServoID").grid(row=0, column=2, sticky="e")
        ttk.Label(control, textvariable=self.bus_servo_var, width=18).grid(row=0, column=3, sticky="w", padx=(6, 0))
        ttk.Label(control, text="Safe Range").grid(row=1, column=2, sticky="e", pady=(10, 0))
        ttk.Label(control, textvariable=self.safe_range_var, width=18).grid(row=1, column=3, sticky="w", padx=(6, 0), pady=(10, 0))
        ttk.Label(control, text="Soft Zero Bias").grid(row=2, column=2, sticky="e", pady=(10, 0))
        ttk.Label(control, textvariable=self.soft_zero_var, width=18).grid(row=2, column=3, sticky="w", padx=(6, 0), pady=(10, 0))
        ttk.Label(control, text="Max Delta From Actual").grid(row=3, column=2, sticky="e", pady=(10, 0))
        ttk.Entry(control, textvariable=self.max_delta_var, width=12).grid(row=3, column=3, sticky="w", padx=(6, 0), pady=(10, 0))
        ttk.Label(control, text="Travel Limit From Start").grid(row=4, column=2, sticky="e", pady=(10, 0))
        ttk.Entry(control, textvariable=self.travel_limit_var, width=12).grid(row=4, column=3, sticky="w", padx=(6, 0), pady=(10, 0))

        ttk.Button(control, text="Quick J08", command=lambda: self._select_joint(8)).grid(row=1, column=0, padx=4, pady=(10, 0))
        ttk.Button(control, text="Quick J09", command=lambda: self._select_joint(9)).grid(row=1, column=1, padx=4, pady=(10, 0), sticky="w")
        ttk.Button(control, text="Quick J10", command=lambda: self._select_joint(10)).grid(row=2, column=0, padx=4, pady=(10, 0))
        ttk.Button(control, text="Quick J11", command=lambda: self._select_joint(11)).grid(row=2, column=1, padx=4, pady=(10, 0), sticky="w")
        ttk.Button(control, text="Use Current As Zero", command=self._set_current_as_zero).grid(row=3, column=0, padx=4, pady=(10, 0))
        ttk.Button(control, text="Clear Zero", command=self._clear_current_zero).grid(row=3, column=1, padx=4, pady=(10, 0), sticky="w")

        ttk.Label(control, text="Target Deg").grid(row=4, column=0, sticky="w", pady=(10, 0))
        ttk.Entry(control, textvariable=self.target_deg_var, width=12, state="readonly").grid(row=4, column=1, sticky="w", pady=(10, 0))

        ttk.Label(control, text="Zero / Hold").grid(row=5, column=0, sticky="w", pady=(10, 0))
        ttk.Button(control, text="Zero Target", command=self._send_zero_target).grid(row=5, column=1, padx=6, pady=(10, 0), sticky="w")

        ttk.Label(control, text="Step Deg <= 3").grid(row=6, column=0, sticky="w", pady=(10, 0))
        ttk.Entry(control, textvariable=self.step_deg_var, width=12).grid(row=6, column=1, sticky="w", pady=(10, 0))
        ttk.Button(control, text="- Step", command=self._step_negative).grid(row=6, column=2, padx=6, pady=(10, 0))
        ttk.Button(control, text="+ Step", command=self._step_positive).grid(row=6, column=3, padx=6, pady=(10, 0), sticky="w")

        stats = ttk.LabelFrame(body, text="Live Debug Signals", padding=10)
        stats.grid(row=0, column=1, sticky="nsew", padx=(6, 0))
        stat_items = [
            ("TargetDeg", self.target_live_var),
            ("ActualDeg", self.actual_live_var),
            ("ErrorDeg", self.err_live_var),
            ("Loop1Out", self.loop1_live_var),
            ("Loop2Actual", self.loop2_actual_live_var),
            ("Loop2Out", self.loop2_out_live_var),
            ("CmdTargetPos", self.cmd_target_pos_live_var),
            ("CmdValid", self.cmd_valid_live_var),
            ("ReverseFault", self.reverse_fault_live_var),
            ("ServoAbs(now)", self.servo_abs_live_var),
            ("ServoOnline", self.servo_online_live_var),
        ]
        for i, (label, var) in enumerate(stat_items):
            row = i // 2
            col = (i % 2) * 2
            ttk.Label(stats, text=label).grid(row=row, column=col, sticky="w", padx=(0, 6), pady=2)
            ttk.Label(stats, textvariable=var, width=18).grid(row=row, column=col + 1, sticky="w", pady=2)

        pid_frame = ttk.Frame(self.root, padding=(10, 0, 10, 0))
        pid_frame.grid(row=3, column=0, sticky="ew")
        pid_frame.columnconfigure(0, weight=1)
        pid_frame.columnconfigure(1, weight=1)

        outer_box = ttk.LabelFrame(pid_frame, text="Outer Loop PID (targetDeg -> magActualDeg)", padding=10)
        outer_box.grid(row=0, column=0, sticky="nsew", padx=(0, 6))
        inner_box = ttk.LabelFrame(pid_frame, text="Inner Loop PID (loop2Target -> servo abs)", padding=10)
        inner_box.grid(row=0, column=1, sticky="nsew", padx=(6, 0))
        self._build_pid_entries(outer_box, self.outer_vars)
        self._build_pid_entries(inner_box, self.inner_vars)

        preset_box = ttk.LabelFrame(pid_frame, text="Recommended First 5 Trial Sets", padding=10)
        preset_box.grid(row=1, column=0, columnspan=2, sticky="ew", pady=(8, 0))
        preset_box.columnconfigure(1, weight=1)
        for idx, preset in enumerate(PID_PRESETS):
            ttk.Button(
                preset_box,
                text=f"Load {preset['name']}",
                command=lambda i=idx: self._load_preset(i),
            ).grid(row=idx, column=0, sticky="w", padx=(0, 8), pady=2)
            ttk.Label(
                preset_box,
                text=f"step={preset['step_deg']} deg | {preset['note']}",
                wraplength=920,
            ).grid(row=idx, column=1, sticky="w", pady=2)

        apply_row = ttk.Frame(preset_box)
        apply_row.grid(row=len(PID_PRESETS), column=0, columnspan=2, sticky="ew", pady=(10, 0))
        ttk.Button(apply_row, text="Apply PID To Device", command=self._apply_pid_to_device).pack(side="left")
        ttk.Button(apply_row, text="Capture Snapshot", command=self._capture_snapshot).pack(side="left", padx=8)
        ttk.Checkbutton(apply_row, text="Auto Log 0.3s", variable=self.auto_log_var).pack(side="left")
        ttk.Label(apply_row, text="Note").pack(side="left", padx=(16, 4))
        ttk.Entry(apply_row, textvariable=self.note_var, width=42).pack(side="left")

        log_frame = ttk.LabelFrame(self.root, text="PID Tuning Record Table", padding=10)
        log_frame.grid(row=4, column=0, sticky="nsew", padx=10, pady=(8, 10))
        log_frame.columnconfigure(0, weight=1)
        log_frame.rowconfigure(1, weight=1)

        tools = ttk.Frame(log_frame)
        tools.grid(row=0, column=0, sticky="ew", pady=(0, 8))
        ttk.Button(tools, text="Mark Pass", command=lambda: self._record_mark("pass")).pack(side="left")
        ttk.Button(tools, text="Mark Overshoot", command=lambda: self._record_mark("overshoot")).pack(side="left", padx=6)
        ttk.Button(tools, text="Mark Jitter", command=lambda: self._record_mark("jitter")).pack(side="left")
        ttk.Button(tools, text="Clear Log", command=self._clear_log).pack(side="left", padx=6)
        ttk.Button(tools, text="Export CSV", command=self._export_log).pack(side="left")
        ttk.Label(tools, text="Rows:").pack(side="left", padx=(12, 4))
        ttk.Label(tools, textvariable=self.snapshot_count_var).pack(side="left")

        self.log_text = tk.Text(log_frame, height=18, wrap="none")
        self.log_text.grid(row=1, column=0, sticky="nsew")
        self._reset_log_header()

        self._update_joint_mapping_label()

    def _build_pid_entries(self, parent, vars_list):
        for i, label in enumerate(PID_PARAM_LABELS):
            ttk.Label(parent, text=label).grid(row=i, column=0, sticky="w", padx=(0, 8), pady=2)
            ttk.Entry(parent, textvariable=vars_list[i], width=14).grid(row=i, column=1, sticky="w", pady=2)

    def _selected_joint_index(self):
        text = self.joint_var.get().strip().upper()
        if not text.startswith("J"):
            return 0
        try:
            idx = int(text[1:])
        except ValueError:
            idx = 0
        return max(0, min(ENCODER_COUNT - 1, idx))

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

        self.controller.set_control_mode(ControlMode.JOINT_ANGLE)
        self.status_var.set(f"Connected: {port}")
        self._append_log_line(f"# connected,{port}")

    def _disconnect(self):
        try:
            self.controller.shutdown()
        except Exception:
            pass
        self.status_var.set("Disconnected")

    def _cmd_start(self):
        self.controller.set_control_mode(ControlMode.JOINT_ANGLE)
        self.controller.invalidate_joint_commands()
        self._reset_command_targets()
        if not self._ensure_all_hold_targets_ready():
            return
        self.controller.set_target_angles(self._build_firmware_targets())
        self.controller.start()
        self._append_log_line("# cmd,start_with_hold_targets")

    def _cmd_stop(self):
        self.controller.stop()
        self._append_log_line("# cmd,stop")

    def _cmd_reset(self):
        self.controller.reset()
        self._command_targets = [0.0] * ENCODER_COUNT
        self._command_target_initialized = [False] * ENCODER_COUNT
        self._travel_start_targets = [None] * ENCODER_COUNT
        self.target_deg_var.set("0.0")
        self._soft_zero_bias = [0.0] * ENCODER_COUNT
        self._update_joint_mapping_label()
        self._append_log_line("# cmd,reset")

    def _apply_pid_to_device(self):
        try:
            outer = self._read_pid_vars(self.outer_vars)
            inner = self._read_pid_vars(self.inner_vars)
        except ValueError as exc:
            messagebox.showerror("PID Value Error", str(exc))
            return

        try:
            self.controller.set_pid_params(outer, inner)
        except Exception as exc:
            messagebox.showerror("Apply Failed", str(exc))
            return

        self._append_log_line(
            f"# cmd,apply_pid,outer={self._format_pid_compact(outer)},inner={self._format_pid_compact(inner)}"
        )
        self._capture_snapshot(action="apply_pid")

    def _load_preset(self, preset_index, apply_to_device=False):
        preset = PID_PRESETS[preset_index]
        for var, value in zip(self.outer_vars, preset["outer"]):
            var.set(self._fmt_float(value))
        for var, value in zip(self.inner_vars, preset["inner"]):
            var.set(self._fmt_float(value))
        self.step_deg_var.set(self._fmt_float(preset["step_deg"]))
        self.note_var.set(preset["name"])
        if apply_to_device:
            self._apply_pid_to_device()

    def _on_joint_changed(self, _event=None):
        self._update_joint_mapping_label()
        self._update_selected_joint_view()

    def _select_joint(self, joint_index):
        self.joint_var.set(f"J{joint_index:02d}")
        self._update_joint_mapping_label()
        self._update_selected_joint_view()

    def _update_joint_mapping_label(self):
        idx = self._selected_joint_index()
        bus_idx, servo_id = JOINT_TO_BUS_SERVO[idx]
        self.bus_servo_var.set(f"bus{bus_idx} / ID {servo_id}")
        self.soft_zero_var.set(self._fmt_float(self._soft_zero_bias[idx]))
        safe_range = self._get_joint_safe_range(idx)
        if safe_range is None:
            self.safe_range_var.set("unlimited")
        else:
            self.safe_range_var.set(f"{self._fmt_float(safe_range[0])} .. {self._fmt_float(safe_range[1])}")

    def _get_joint_safe_range(self, joint_index):
        raw_range = JOINT_SAFE_RANGES_DEG.get(joint_index)
        if raw_range is None:
            return None
        bias = self._soft_zero_bias[joint_index]
        return (raw_range[0] - bias, raw_range[1] - bias)

    def _clamp_joint_target(self, joint_index, target_deg):
        safe_range = self._get_joint_safe_range(joint_index)
        if safe_range is None:
            return float(target_deg), False
        min_deg, max_deg = safe_range
        clamped = min(max(float(target_deg), min_deg), max_deg)
        return clamped, abs(clamped - float(target_deg)) > 1e-6

    def _user_target_to_firmware_target(self, joint_index, target_deg):
        return float(target_deg) + self._soft_zero_bias[joint_index]

    def _firmware_actual_to_user_actual(self, joint_index, actual_deg):
        return float(actual_deg) - self._soft_zero_bias[joint_index]

    def _build_firmware_targets(self):
        return [
            self._user_target_to_firmware_target(i, self._command_targets[i])
            for i in range(ENCODER_COUNT)
        ]

    def _reset_command_targets(self):
        self._command_targets = [0.0] * ENCODER_COUNT
        self._command_target_initialized = [False] * ENCODER_COUNT
        self._travel_start_targets = [None] * ENCODER_COUNT

    def _seed_hold_targets_from_actuals(self):
        snapshot = self._get_latest_state()
        if not snapshot:
            return list(sorted(SAFE_JOINT_SET))
        encoder_angles = snapshot.get("encoder_angles", [])
        for i in range(min(len(encoder_angles), ENCODER_COUNT)):
            if self._command_target_initialized[i]:
                continue
            actual = encoder_angles[i]
            if actual is None:
                continue
            self._command_targets[i] = self._firmware_actual_to_user_actual(i, actual)
            self._command_target_initialized[i] = True
            if self._travel_start_targets[i] is None:
                self._travel_start_targets[i] = self._command_targets[i]
        return [
            i for i in sorted(SAFE_JOINT_SET)
            if not self._command_target_initialized[i]
        ]

    def _ensure_safe_hold_targets_ready(self):
        missing = self._seed_hold_targets_from_actuals()
        if not missing:
            return True
        joints = ", ".join(f"J{i:02d}" for i in missing)
        messagebox.showwarning(
            "Hold Targets Not Ready",
            f"Missing current angles for {joints}. Blocking PID command for safety.",
        )
        self.status_var.set(f"Connected: blocked PID command, missing hold targets for {joints}")
        return False

    def _ensure_all_hold_targets_ready(self):
        self._seed_hold_targets_from_actuals()
        missing = [
            i for i in range(ENCODER_COUNT)
            if not self._command_target_initialized[i]
        ]
        if not missing:
            return True
        joints = ", ".join(f"J{i:02d}" for i in missing)
        messagebox.showwarning(
            "Hold Targets Not Ready",
            f"Missing current angles for {joints}. Blocking START so no joint is sent to 0 by accident.",
        )
        self.status_var.set("Connected: blocked START, missing full-hand hold targets")
        return False

    def _set_current_as_zero(self):
        idx = self._selected_joint_index()
        actual = self._current_actual_deg_raw(idx)
        if actual is None:
            messagebox.showwarning("No Actual Angle", "Current ActualDeg is unavailable. Cannot define soft zero.")
            return
        self._soft_zero_bias[idx] = float(actual)
        self._command_targets[idx] = 0.0
        self._command_target_initialized[idx] = True
        self._travel_start_targets[idx] = 0.0
        self.target_deg_var.set("0.0")
        self._update_joint_mapping_label()
        self._update_selected_joint_view()
        self.status_var.set(f"Connected: J{idx:02d} soft zero set")
        self._capture_snapshot(action="set_soft_zero")

    def _clear_current_zero(self):
        idx = self._selected_joint_index()
        self._soft_zero_bias[idx] = 0.0
        self._command_target_initialized[idx] = False
        self._travel_start_targets[idx] = None
        self._update_joint_mapping_label()
        self._update_selected_joint_view()
        self.status_var.set(f"Connected: J{idx:02d} soft zero cleared")
        self._capture_snapshot(action="clear_soft_zero")

    def _clamp_target_to_travel_limit(self, joint_index, target_deg):
        start = self._travel_start_targets[joint_index]
        if start is None:
            start = self._command_targets[joint_index]
            self._travel_start_targets[joint_index] = start
        travel_limit = abs(self._safe_float(
            self.travel_limit_var.get(),
            DEFAULT_TRAVEL_LIMIT_FROM_START_DEG,
        ))
        low = start - travel_limit
        high = start + travel_limit
        clamped = min(max(float(target_deg), low), high)
        return clamped, abs(clamped - float(target_deg)) > 1e-6

    def _send_target_deg(self):
        idx = self._selected_joint_index()
        if idx not in SAFE_JOINT_SET:
            messagebox.showwarning("Unsafe Joint", "This PID safety page is only hardened for J08~J11 right now.")
            return
        if not self._ensure_safe_hold_targets_ready():
            return
        requested = self._safe_float(self.target_deg_var.get(), 0.0)
        target, was_clamped = self._clamp_joint_target(idx, requested)
        target, travel_clamped = self._clamp_target_to_travel_limit(idx, target)
        was_clamped = was_clamped or travel_clamped
        actual = self._current_actual_deg(idx)
        if actual is None:
            messagebox.showwarning("No Actual Angle", "Current ActualDeg is unavailable. Blocking command for safety.")
            self.status_var.set(f"Connected: blocked send on J{idx:02d} (no ActualDeg)")
            return
        max_delta = self._bounded_max_delta()
        low = actual - max_delta
        high = actual + max_delta
        delta_clamped = min(max(target, low), high)
        if abs(delta_clamped - target) > 1e-6:
            was_clamped = True
            target = delta_clamped
        self.target_deg_var.set(self._fmt_float(target))
        self._command_targets[idx] = target
        self._command_target_initialized[idx] = True
        self.controller.set_control_mode(ControlMode.JOINT_ANGLE)
        self.controller.set_target_angles(self._build_firmware_targets())
        if was_clamped:
            self.status_var.set(f"Connected: target clamped for J{idx:02d}")
        self._capture_snapshot(action="send_target")

    def _send_zero_target(self):
        idx = self._selected_joint_index()
        if idx not in SAFE_JOINT_SET:
            messagebox.showwarning("Unsafe Joint", "This PID safety page is only hardened for J08~J11 right now.")
            return
        if not self._ensure_safe_hold_targets_ready():
            return
        target, was_clamped = self._clamp_joint_target(idx, 0.0)
        actual = self._current_actual_deg(idx)
        if actual is None:
            messagebox.showwarning("No Actual Angle", "Current ActualDeg is unavailable. Blocking command for safety.")
            self.status_var.set(f"Connected: blocked zero on J{idx:02d} (no ActualDeg)")
            return
        max_delta = self._bounded_max_delta()
        low = actual - max_delta
        high = actual + max_delta
        delta_clamped = min(max(target, low), high)
        if abs(delta_clamped - target) > 1e-6:
            was_clamped = True
            target = delta_clamped
        self._command_targets[idx] = target
        self._command_target_initialized[idx] = True
        self.target_deg_var.set(self._fmt_float(target))
        self.controller.set_control_mode(ControlMode.JOINT_ANGLE)
        self.controller.set_target_angles(self._build_firmware_targets())
        if was_clamped:
            self.status_var.set(f"Connected: zero target clamped for J{idx:02d}")
        self._capture_snapshot(action="zero_target")

    def _step_negative(self):
        idx = self._selected_joint_index()
        if idx not in SAFE_JOINT_SET:
            messagebox.showwarning("Unsafe Joint", "This PID safety page is only hardened for J08~J11 right now.")
            return
        actual = self._current_actual_deg(idx)
        if actual is None:
            messagebox.showwarning("No Actual Angle", "Current ActualDeg is unavailable. Blocking step for safety.")
            return
        step = self._bounded_step_deg()
        max_delta = self._bounded_max_delta()
        step = min(step, max_delta)
        target, _ = self._clamp_joint_target(idx, actual - step)
        self.target_deg_var.set(self._fmt_float(target))
        self._send_target_deg()

    def _step_positive(self):
        idx = self._selected_joint_index()
        if idx not in SAFE_JOINT_SET:
            messagebox.showwarning("Unsafe Joint", "This PID safety page is only hardened for J08~J11 right now.")
            return
        actual = self._current_actual_deg(idx)
        if actual is None:
            messagebox.showwarning("No Actual Angle", "Current ActualDeg is unavailable. Blocking step for safety.")
            return
        step = self._bounded_step_deg()
        max_delta = self._bounded_max_delta()
        step = min(step, max_delta)
        target, _ = self._clamp_joint_target(idx, actual + step)
        self.target_deg_var.set(self._fmt_float(target))
        self._send_target_deg()

    def _record_mark(self, action):
        self._capture_snapshot(action=action)

    def _read_pid_vars(self, vars_list):
        values = []
        for label, var in zip(PID_PARAM_LABELS, vars_list):
            text = var.get().strip()
            if not text:
                raise ValueError(f"{label} is empty")
            try:
                values.append(float(text))
            except ValueError as exc:
                raise ValueError(f"{label} is not a valid number: {text}") from exc
        return values

    def _format_pid_compact(self, values):
        return "|".join(self._fmt_float(v) for v in values)

    def _fmt_float(self, value):
        return f"{float(value):.3f}".rstrip("0").rstrip(".")

    def _safe_float(self, text, default):
        try:
            return float(text)
        except (TypeError, ValueError):
            return float(default)

    def _bounded_step_deg(self):
        step = abs(self._safe_float(self.step_deg_var.get(), 0.5))
        bounded = min(step, MAX_PID_STEP_DEG)
        if abs(bounded - step) > 1e-6:
            self.step_deg_var.set(self._fmt_float(bounded))
            self.status_var.set("Connected: Step Deg clamped to 3 deg")
        return bounded

    def _bounded_max_delta(self):
        max_delta = abs(self._safe_float(
            self.max_delta_var.get(),
            DEFAULT_MAX_DELTA_FROM_ACTUAL_DEG,
        ))
        bounded = min(max_delta, MAX_PID_STEP_DEG)
        if abs(bounded - max_delta) > 1e-6:
            self.max_delta_var.set(self._fmt_float(bounded))
            self.status_var.set("Connected: Max Delta clamped to 3 deg")
        return bounded

    def _on_state_update(self, state):
        snapshot = {
            "timestamp": float(getattr(state, "timestamp", time.time())),
            "joint_debug_valid": list(getattr(state, "joint_debug_valid", [])),
            "joint_debug_target_deg": list(getattr(state, "joint_debug_target_deg", [])),
            "joint_debug_actual_deg": list(getattr(state, "joint_debug_actual_deg", [])),
            "joint_debug_loop1_output": list(getattr(state, "joint_debug_loop1_output", [])),
            "joint_debug_loop2_actual": list(getattr(state, "joint_debug_loop2_actual", [])),
            "joint_debug_loop2_output": list(getattr(state, "joint_debug_loop2_output", [])),
            "joint_debug_cmd_valid": list(getattr(state, "joint_debug_cmd_valid", [])),
            "joint_debug_cmd_target_pos": list(getattr(state, "joint_debug_cmd_target_pos", [])),
            "joint_reverse_release_fault": list(getattr(state, "joint_reverse_release_fault", [])),
            "servo_angles": list(getattr(state, "servo_angles", [])),
            "servo_online": list(getattr(state, "servo_online", [])),
            "encoder_angles": list(getattr(state, "encoder_angles_deg", [])),
        }
        with self._state_lock:
            self._latest_state = snapshot

    def _get_latest_state(self):
        with self._state_lock:
            if self._latest_state is None:
                return None
            return dict(self._latest_state)

    def _update_selected_joint_view(self):
        idx = self._selected_joint_index()
        snapshot = self._get_latest_state()
        if not snapshot:
            return

        target_deg = self._list_get(snapshot["joint_debug_target_deg"], idx, None)
        actual_deg = self._list_get(snapshot["joint_debug_actual_deg"], idx, None)
        loop1_out = self._list_get(snapshot["joint_debug_loop1_output"], idx, None)
        loop2_actual = self._list_get(snapshot["joint_debug_loop2_actual"], idx, None)
        loop2_out = self._list_get(snapshot["joint_debug_loop2_output"], idx, None)
        cmd_target_pos = self._list_get(snapshot["joint_debug_cmd_target_pos"], idx, None)
        cmd_valid = self._list_get(snapshot["joint_debug_cmd_valid"], idx, None)
        reverse_fault = self._list_get(snapshot["joint_reverse_release_fault"], idx, None)
        motor_ch = JOINT_TO_MOTOR_CHANNEL[idx]
        servo_abs = self._list_get(snapshot["servo_angles"], motor_ch, None)
        servo_online = self._list_get(snapshot["servo_online"], motor_ch, None)

        if target_deg is not None:
            target_deg = self._firmware_actual_to_user_actual(idx, target_deg)
        if actual_deg is not None:
            actual_deg = self._firmware_actual_to_user_actual(idx, actual_deg)
        if target_deg is None:
            fallback = self._list_get(snapshot["encoder_angles"], idx, None)
            if fallback is not None:
                target_deg = self._firmware_actual_to_user_actual(idx, fallback)

        self.target_live_var.set(self._fmt_or_dash(target_deg))
        self.actual_live_var.set(self._fmt_or_dash(actual_deg))
        if target_deg is not None and actual_deg is not None:
            self.err_live_var.set(self._fmt_float(target_deg - actual_deg))
        else:
            self.err_live_var.set("-")
        self.loop1_live_var.set(self._fmt_or_dash(loop1_out))
        self.loop2_actual_live_var.set(self._fmt_or_dash(loop2_actual))
        self.loop2_out_live_var.set(self._fmt_or_dash(loop2_out))
        self.cmd_target_pos_live_var.set("-" if cmd_target_pos is None else str(int(cmd_target_pos)))
        self.cmd_valid_live_var.set(self._bool_text(cmd_valid))
        self.reverse_fault_live_var.set(self._bool_text(reverse_fault))
        self.servo_abs_live_var.set("-" if servo_abs is None else str(int(servo_abs)))
        self.servo_online_live_var.set(self._bool_text(servo_online))

    def _fmt_or_dash(self, value):
        if value is None:
            return "-"
        return self._fmt_float(value)

    def _bool_text(self, value):
        if value is None:
            return "-"
        return "yes" if bool(value) else "no"

    def _list_get(self, values, index, default):
        if not values or index >= len(values):
            return default
        return values[index]

    def _current_actual_deg_raw(self, joint_index):
        snapshot = self._get_latest_state()
        if not snapshot:
            return None
        return self._list_get(snapshot["joint_debug_actual_deg"], joint_index, None)

    def _current_actual_deg(self, joint_index):
        actual = self._current_actual_deg_raw(joint_index)
        if actual is None:
            return None
        return self._firmware_actual_to_user_actual(joint_index, actual)

    def _capture_snapshot(self, action="snapshot"):
        idx = self._selected_joint_index()
        bus_idx, servo_id = JOINT_TO_BUS_SERVO[idx]
        outer = self._safe_pid_read(self.outer_vars)
        inner = self._safe_pid_read(self.inner_vars)
        line = ",".join(
            [
                datetime.now().strftime("%H:%M:%S.%f")[:-3],
                f"J{idx:02d}",
                f"bus{bus_idx}",
                str(servo_id),
                self.target_live_var.get(),
                self.actual_live_var.get(),
                self.err_live_var.get(),
                self.loop1_live_var.get(),
                self.loop2_actual_live_var.get(),
                self.loop2_out_live_var.get(),
                self.cmd_target_pos_live_var.get(),
                self.cmd_valid_live_var.get(),
                self.reverse_fault_live_var.get(),
                self.servo_abs_live_var.get(),
                self.servo_online_live_var.get(),
                self._fmt_float(self._safe_float(self.step_deg_var.get(), 0.0)),
                self.target_deg_var.get().strip(),
                self._format_pid_compact(outer),
                self._format_pid_compact(inner),
                action,
                self.note_var.get().strip().replace(",", ";"),
            ]
        )
        self._append_log_line(line)

    def _safe_pid_read(self, vars_list):
        values = []
        for var in vars_list:
            values.append(self._safe_float(var.get(), 0.0))
        return values

    def _append_log_line(self, line):
        self.log_text.configure(state="normal")
        self.log_text.insert("end", line.rstrip() + "\n")
        self.log_text.see("end")
        rows = int(self.snapshot_count_var.get() or "0")
        self.snapshot_count_var.set(str(rows + 1))
        self.log_text.configure(state="disabled")

    def _reset_log_header(self):
        self.log_text.configure(state="normal")
        self.log_text.delete("1.0", "end")
        self.log_text.insert(
            "end",
            "time,joint,bus,servo_id,target_deg,actual_deg,error_deg,loop1_out,loop2_actual,loop2_out,"
            "cmd_target_pos,cmd_valid,reverse_fault,servo_abs,servo_online,step_deg,target_entry,"
            "outer_pid,inner_pid,action,note\n",
        )
        self.log_text.configure(state="disabled")
        self.snapshot_count_var.set("0")

    def _clear_log(self):
        self._reset_log_header()

    def _export_log(self):
        ts = datetime.now().strftime("%Y%m%d_%H%M%S")
        path = f"pid_tuning_log_{ts}.csv"
        with open(path, "w", encoding="utf-8") as f:
            f.write(self.log_text.get("1.0", "end"))
        self._append_log_line(f"# exported,{path}")

    def _poll_ui(self):
        self._update_selected_joint_view()
        if self.auto_log_var.get():
            now = time.monotonic()
            if now - self._last_auto_log_time >= 0.3:
                self._capture_snapshot(action="auto")
                self._last_auto_log_time = now
        self.root.after(100, self._poll_ui)

    def _on_close(self):
        self._disconnect()
        self.root.destroy()

    def run(self):
        self.root.mainloop()


def main():
    PidTuningUI().run()


if __name__ == "__main__":
    main()
