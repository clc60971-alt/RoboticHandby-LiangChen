import threading
import time
import tkinter as tk
from datetime import datetime
from tkinter import messagebox, ttk

from comm_layer import list_ports
from core_logic import HandController
from protocol import ENCODER_COUNT, MOTOR_ABS_CMD_MAX, MOTOR_ABS_CMD_MIN, MOTOR_COUNT, ControlMode


MOTOR_TO_BUS_SERVO = [
    (0, 1), (0, 2), (0, 3), (0, 4), (0, 5), (0, 6),
    (1, 7), (2, 8), (1, 9), (1, 10), (1, 11), (1, 12),
    (2, 13), (2, 14), (2, 15), (2, 16),
    (3, 17), (3, 18), (3, 19), (3, 20), (3, 21), (3, 22),
]

MOTOR_TO_JOINT = [
    0, 1, 2, 3, 4, 5, 6, 7,
    10, 9, 8, 11, 12, 13, 14, 15,
    16, None, 17, 18, 19, 20,
]

REVERSE_GUARD_PRESETS = {
    8: {
        "joint": 10,
        "safe_min": -43.0,
        "safe_max": 8.5,
        "tight_abs": 1704,
        "tight_angle": -42.6,
        "motor_plus_angle_dir": 1,
    },
    9: {
        "joint": 9,
        "safe_min": -170.0,
        "safe_max": -69.0,
        "tight_abs": 7000,
        "tight_angle": -173.0,
        "motor_plus_angle_dir": 1,
    },
    10: {
        "joint": 8,
        "safe_min": -140.5,
        "safe_max": -66.0,
        "tight_abs": 3689,
        "tight_angle": -112.0,
        "motor_plus_angle_dir": 1,
    },
    11: {
        "joint": 11,
        "safe_min": -108.5,
        "safe_max": 13.0,
        "tight_abs": -602,
        "tight_angle": -108.0,
        "motor_plus_angle_dir": 1,
    },
}

DEFAULT_STEP_COUNTS = 10
ABS_SATURATION_BLOCK_COUNTS = 30000


class OpenLoopMotorTestUI:
    def __init__(self):
        self.root = tk.Tk()
        self.root.title("Open-Loop Motor Test UI")
        self.root.geometry("1080x860")

        self.controller = HandController()
        self.controller.register_update_callback(self._on_state_update)

        self._state_lock = threading.Lock()
        self._latest_state = None
        self._last_auto_log_time = 0.0
        self._commanded_abs = [None] * MOTOR_COUNT
        self._hold_abs = None

        self.port_var = tk.StringVar(value="")
        self.status_var = tk.StringVar(value="Disconnected")
        self.motor_var = tk.StringVar(value="M08")
        self.observe_joint_var = tk.StringVar(value="J10")
        self.target_abs_var = tk.StringVar(value="0")
        self.step_var = tk.StringVar(value=str(DEFAULT_STEP_COUNTS))
        self.auto_log_var = tk.BooleanVar(value=False)
        self.angle_guard_enabled_var = tk.BooleanVar(value=False)
        self.angle_dir_var = tk.StringVar(value="+1")
        self.safe_min_deg_var = tk.StringVar(value="")
        self.safe_max_deg_var = tk.StringVar(value="")
        self.tight_ref_var = tk.StringVar(value="-")

        self.bus_servo_var = tk.StringVar(value="-")
        self.joint_var = tk.StringVar(value="-")
        self.joint_angle_var = tk.StringVar(value="-")
        self.angle_guard_status_var = tk.StringVar(value="Angle guard: idle")
        self.servo_abs_var = tk.StringVar(value="-")
        self.servo_raw_var = tk.StringVar(value="-")
        self.servo_online_var = tk.StringVar(value="-")
        self.raw_online_var = tk.StringVar(value="-")
        self.overload_var = tk.StringVar(value="-")
        self.speed_var = tk.StringVar(value="-")
        self.load_var = tk.StringVar(value="-")
        self.voltage_var = tk.StringVar(value="-")
        self.temp_var = tk.StringVar(value="-")
        self.snapshot_count_var = tk.StringVar(value="0")

        self._build_ui()
        self._refresh_ports()
        self._apply_reverse_guard_preset_for_selected_motor()

        self.root.protocol("WM_DELETE_WINDOW", self._on_close)
        self.root.after(300, self._poll_ui)

    def _build_ui(self):
        self.root.columnconfigure(0, weight=1)
        self.root.rowconfigure(5, weight=1)

        top = ttk.Frame(self.root, padding=10)
        top.grid(row=0, column=0, sticky="ew")
        top.columnconfigure(3, weight=1)

        ttk.Label(top, text="Port").grid(row=0, column=0, padx=(0, 6))
        self.port_combo = ttk.Combobox(top, textvariable=self.port_var, state="readonly", width=22)
        self.port_combo.grid(row=0, column=1, sticky="w")
        ttk.Button(top, text="Refresh", command=self._refresh_ports).grid(row=0, column=2, padx=6)
        ttk.Button(top, text="Connect", command=self._connect).grid(row=0, column=3, sticky="w")
        ttk.Button(top, text="Disconnect", command=self._disconnect).grid(row=0, column=4, padx=(6, 0))
        ttk.Label(top, textvariable=self.status_var, foreground="#0b5").grid(row=0, column=5, padx=(12, 0))

        ops = ttk.LabelFrame(self.root, text="Core Commands", padding=10)
        ops.grid(row=1, column=0, sticky="ew", padx=10, pady=(0, 8))
        ttk.Button(ops, text="SAFE ENABLE", command=self._cmd_start).grid(row=0, column=0, padx=4, pady=4)
        ttk.Button(ops, text="STOP", command=self._cmd_stop).grid(row=0, column=1, padx=4, pady=4)
        ttk.Button(ops, text="RESET", command=self._cmd_reset).grid(row=0, column=2, padx=4, pady=4)
        ttk.Label(
            ops,
            text="SAFE ENABLE freezes current ServoAbs as hold targets. Step/Send only changes the selected motor.",
        ).grid(row=0, column=3, sticky="w", padx=(16, 0))

        center = ttk.Frame(self.root, padding=(10, 0, 10, 0))
        center.grid(row=2, column=0, sticky="ew")
        center.columnconfigure(0, weight=1)
        center.columnconfigure(1, weight=1)

        ctrl = ttk.LabelFrame(center, text="Single Motor Open-Loop", padding=10)
        ctrl.grid(row=0, column=0, sticky="nsew", padx=(0, 6))
        ctrl.columnconfigure(1, weight=1)

        ttk.Label(ctrl, text="Motor").grid(row=0, column=0, sticky="w")
        self.motor_combo = ttk.Combobox(
            ctrl,
            textvariable=self.motor_var,
            state="readonly",
            values=[f"M{i:02d}" for i in range(MOTOR_COUNT)],
            width=8,
        )
        self.motor_combo.grid(row=0, column=1, sticky="w")
        self.motor_combo.bind("<<ComboboxSelected>>", self._on_motor_changed)

        ttk.Label(ctrl, text="Bus / ServoID").grid(row=0, column=2, sticky="e")
        ttk.Label(ctrl, textvariable=self.bus_servo_var, width=16).grid(row=0, column=3, sticky="w", padx=(6, 0))
        ttk.Label(ctrl, text="Observe Joint").grid(row=1, column=0, sticky="w", pady=(8, 0))
        self.observe_joint_combo = ttk.Combobox(
            ctrl,
            textvariable=self.observe_joint_var,
            state="readonly",
            values=[f"J{i:02d}" for i in range(ENCODER_COUNT)],
            width=8,
        )
        self.observe_joint_combo.grid(row=1, column=1, sticky="w", pady=(8, 0))
        self.observe_joint_combo.bind("<<ComboboxSelected>>", self._on_observe_joint_changed)
        ttk.Label(ctrl, text="Actual Deg").grid(row=1, column=2, sticky="e", pady=(8, 0))
        ttk.Label(ctrl, textvariable=self.joint_angle_var, width=16).grid(row=1, column=3, sticky="w", padx=(6, 0), pady=(8, 0))

        ttk.Label(ctrl, text="Target Abs").grid(row=2, column=0, sticky="w", pady=(8, 0))
        ttk.Entry(ctrl, textvariable=self.target_abs_var, width=12).grid(row=2, column=1, sticky="w", pady=(8, 0))
        ttk.Button(ctrl, text="Send Abs", command=self._send_abs_target).grid(row=2, column=2, padx=6, pady=(8, 0))
        ttk.Button(ctrl, text="Use ServoAbs(now)", command=self._copy_servo_abs_to_target).grid(
            row=2, column=3, padx=6, pady=(8, 0), sticky="w"
        )
        ttk.Button(ctrl, text="Reset Selected Abs Counter", command=self._reset_selected_abs_counter).grid(
            row=2, column=4, padx=6, pady=(8, 0), sticky="w"
        )

        ttk.Label(ctrl, text="Step").grid(row=3, column=0, sticky="w", pady=(8, 0))
        ttk.Entry(ctrl, textvariable=self.step_var, width=12).grid(row=3, column=1, sticky="w", pady=(8, 0))
        ttk.Button(ctrl, text="- Step", command=self._step_negative).grid(row=3, column=2, padx=6, pady=(8, 0))
        ttk.Button(ctrl, text="+ Step", command=self._step_positive).grid(row=3, column=3, padx=6, pady=(8, 0), sticky="w")

        guard = ttk.LabelFrame(ctrl, text="Angle Guard", padding=10)
        guard.grid(row=4, column=0, columnspan=4, sticky="ew", pady=(12, 0))
        ttk.Checkbutton(guard, text="Enable", variable=self.angle_guard_enabled_var).grid(row=0, column=0, sticky="w")
        ttk.Label(guard, text="Safe Min Deg").grid(row=0, column=1, sticky="e", padx=(12, 6))
        ttk.Entry(guard, textvariable=self.safe_min_deg_var, width=10).grid(row=0, column=2, sticky="w")
        ttk.Label(guard, text="Safe Max Deg").grid(row=0, column=3, sticky="e", padx=(12, 6))
        ttk.Entry(guard, textvariable=self.safe_max_deg_var, width=10).grid(row=0, column=4, sticky="w")
        ttk.Label(guard, text="Motor + -> Angle").grid(row=0, column=5, sticky="e", padx=(12, 6))
        ttk.Combobox(guard, textvariable=self.angle_dir_var, state="readonly", values=["+1", "-1"], width=6).grid(
            row=0, column=6, sticky="w"
        )
        ttk.Button(guard, text="Set Min = Current", command=self._set_min_from_current_angle).grid(
            row=1, column=0, columnspan=2, sticky="w", pady=(8, 0)
        )
        ttk.Button(guard, text="Set Max = Current", command=self._set_max_from_current_angle).grid(
            row=1, column=2, columnspan=2, sticky="w", pady=(8, 0)
        )
        ttk.Label(guard, textvariable=self.angle_guard_status_var, foreground="#b50").grid(
            row=1, column=4, columnspan=3, sticky="w", padx=(12, 0), pady=(8, 0)
        )
        ttk.Label(guard, text="Tight Ref").grid(row=2, column=0, sticky="w", pady=(8, 0))
        ttk.Label(guard, textvariable=self.tight_ref_var, width=42).grid(
            row=2, column=1, columnspan=6, sticky="w", padx=(6, 0), pady=(8, 0)
        )

        presets = ttk.LabelFrame(center, text="Quick Presets", padding=10)
        presets.grid(row=0, column=1, sticky="nsew", padx=(6, 0))
        ttk.Label(
            presets,
            text="Reverse-guard: M08~M11. Thumb base J16: test M16 and M17 one at a time.",
            wraplength=360,
        ).grid(row=0, column=0, columnspan=4, sticky="w")
        for i, motor_idx in enumerate((8, 9, 10, 11, 16, 17)):
            ttk.Button(
                presets,
                text=f"Select M{motor_idx:02d}",
                command=lambda m=motor_idx: self._select_motor(m),
            ).grid(row=1 + i // 4, column=i % 4, padx=4, pady=(10, 0), sticky="ew")
        ttk.Label(
            presets,
            text=(
                "Open-loop still needs angle safety. Fill Safe Min/Max after you read a trustworthy current angle, "
                "then use small steps only. If Motor+ makes the angle larger, keep '+1'; otherwise switch to '-1'."
            ),
            wraplength=360,
        ).grid(row=3, column=0, columnspan=4, sticky="w", pady=(12, 0))

        stats = ttk.LabelFrame(self.root, text="Data To Collect", padding=10)
        stats.grid(row=3, column=0, sticky="ew", padx=10, pady=(8, 8))

        stat_items = [
            ("ObserveJoint", self.joint_var),
            ("ActualDeg", self.joint_angle_var),
            ("Guard", self.angle_guard_status_var),
            ("ServoAbs(now)", self.servo_abs_var),
            ("ServoRaw(now)", self.servo_raw_var),
            ("ServoOnline", self.servo_online_var),
            ("RawOnline", self.raw_online_var),
            ("OverloadFault", self.overload_var),
            ("Speed", self.speed_var),
            ("Load", self.load_var),
            ("Voltage", self.voltage_var),
            ("Temp", self.temp_var),
        ]
        for i, (label, var) in enumerate(stat_items):
            row = i // 3
            col = (i % 3) * 2
            ttk.Label(stats, text=label).grid(row=row, column=col, sticky="w", padx=(0, 6), pady=2)
            ttk.Label(stats, textvariable=var, width=18).grid(row=row, column=col + 1, sticky="w", pady=2)

        log_frame = ttk.LabelFrame(self.root, text="Snapshot Log", padding=10)
        log_frame.grid(row=5, column=0, sticky="nsew", padx=10, pady=(0, 10))
        log_frame.columnconfigure(0, weight=1)
        log_frame.rowconfigure(1, weight=1)

        tool_row = ttk.Frame(log_frame)
        tool_row.grid(row=0, column=0, sticky="ew", pady=(0, 8))
        ttk.Button(tool_row, text="Capture Snapshot", command=self._capture_snapshot).pack(side="left")
        ttk.Checkbutton(tool_row, text="Auto Log 0.3s", variable=self.auto_log_var).pack(side="left", padx=8)
        ttk.Button(tool_row, text="Clear Log", command=self._clear_log).pack(side="left")
        ttk.Button(tool_row, text="Export Log", command=self._export_log).pack(side="left", padx=8)
        ttk.Label(tool_row, text="Rows:").pack(side="left", padx=(12, 4))
        ttk.Label(tool_row, textvariable=self.snapshot_count_var).pack(side="left")

        self.log_text = tk.Text(log_frame, height=18, wrap="none")
        self.log_text.grid(row=1, column=0, sticky="nsew")
        self.log_text.insert(
            "end",
            "time,motor,joint,bus,servo_id,target_abs,actual_deg,safe_min_deg,safe_max_deg,guard_enabled,angle_dir,"
            "servo_abs,servo_raw,servo_online,raw_online,overload,speed,load,voltage,temp,cmd\n",
        )
        self.log_text.configure(state="disabled")

        self._update_motor_mapping_label()

    def _selected_motor_index(self):
        text = self.motor_var.get().strip().upper()
        if not text.startswith("M"):
            return 0
        try:
            idx = int(text[1:])
        except ValueError:
            idx = 0
        return max(0, min(MOTOR_COUNT - 1, idx))

    def _selected_observe_joint_index(self):
        text = self.observe_joint_var.get().strip().upper()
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

        self.controller.set_control_mode(ControlMode.DIRECT_MOTOR)
        self.status_var.set(f"Connected: {port}")
        self._append_log_line(f"# connected to {port}")

    def _disconnect(self):
        try:
            self.controller.shutdown()
        except Exception:
            pass
        self._commanded_abs = [None] * MOTOR_COUNT
        self._hold_abs = None
        self.status_var.set("Disconnected")

    def _cmd_start(self):
        snapshot = self._get_latest_state()
        if not snapshot or len(snapshot["servo_angles"]) != MOTOR_COUNT:
            reason = "ServoAbs snapshot is not ready. SAFE ENABLE is blocked."
            self.angle_guard_status_var.set(reason)
            messagebox.showwarning("No Servo Snapshot", reason)
            self._append_log_line("# blocked,start,no_servo_snapshot")
            return
        self._hold_abs = [int(v) for v in snapshot["servo_angles"]]
        self._commanded_abs = list(self._hold_abs)
        self.controller.set_control_mode(ControlMode.DIRECT_MOTOR)
        self.controller.set_motor_positions_absolute(self._hold_abs)
        self.controller.start()
        self._append_log_line("# cmd,safe_enable,hold_targets_frozen")
        self.status_var.set("SAFE ENABLED: hold targets frozen; only selected motor changes on Send/Step")

    def _cmd_stop(self):
        self.controller.stop()
        self._hold_abs = None
        self._append_log_line("# cmd,stop")

    def _cmd_reset(self):
        self.controller.reset()
        self._hold_abs = None
        self._append_log_line("# cmd,reset")

    def _copy_servo_abs_to_target(self):
        idx = self._selected_motor_index()
        snapshot = self._get_latest_state()
        if not snapshot or idx >= len(snapshot["servo_angles"]):
            messagebox.showwarning("No Servo Data", "ServoAbs(now) is not available yet.")
            return
        target = int(snapshot["servo_angles"][idx])
        self._commanded_abs[idx] = target
        self.target_abs_var.set(str(target))

    def _reset_selected_abs_counter(self):
        idx = self._selected_motor_index()
        self.controller.reset_motor_abs_counter(idx)
        self._commanded_abs[idx] = None
        self._hold_abs = None
        self.target_abs_var.set("0")
        self.angle_guard_status_var.set(
            f"Requested P4 abs-counter reset for M{idx:02d}; wait for ServoAbs to refresh, then SAFE ENABLE."
        )
        self._append_log_line(f"# cmd,reset_motor_abs,M{idx:02d}")

    def _send_abs_target(self):
        idx = self._selected_motor_index()
        target = self._clamp_abs_target(self._safe_int(self.target_abs_var.get(), 0))
        self._send_single_motor_abs(idx, target, "send_abs")

    def _step_negative(self):
        idx = self._selected_motor_index()
        step = abs(self._safe_int(self.step_var.get(), DEFAULT_STEP_COUNTS))
        base_abs = self._current_command_base(idx)
        self._send_single_motor_abs(idx, base_abs - step, "step_negative")

    def _step_positive(self):
        idx = self._selected_motor_index()
        step = abs(self._safe_int(self.step_var.get(), DEFAULT_STEP_COUNTS))
        base_abs = self._current_command_base(idx)
        self._send_single_motor_abs(idx, base_abs + step, "step_positive")

    def _send_single_motor_abs(self, motor_index, target_abs, cmd_name):
        target_abs = self._clamp_abs_target(target_abs)
        snapshot = self._get_latest_state()
        if not snapshot or len(snapshot["servo_angles"]) != MOTOR_COUNT:
            reason = "ServoAbs snapshot is not ready. Blocking send to avoid zeroing other motors."
            self.angle_guard_status_var.set(reason)
            messagebox.showwarning("No Servo Snapshot", reason)
            self._append_log_line(f"# blocked,{cmd_name},M{motor_index:02d},no_servo_snapshot")
            return
        current_abs = int(snapshot["servo_angles"][motor_index])
        if abs(current_abs) >= ABS_SATURATION_BLOCK_COUNTS and int(target_abs) != current_abs:
            reason = (
                f"M{motor_index:02d} ServoAbs is near +/-30000 at {current_abs}; "
                "command is allowed so the motor can be recovered manually."
            )
            self.angle_guard_status_var.set(reason)
            self._append_log_line(f"# warn,{cmd_name},M{motor_index:02d},saturated_abs_allowed,{current_abs}")
        values = self._build_safe_hold_targets(snapshot)
        values[motor_index] = target_abs
        self.controller.set_control_mode(ControlMode.DIRECT_MOTOR)
        self.controller.set_motor_positions_absolute(values)
        self._commanded_abs[motor_index] = int(target_abs)
        self._hold_abs = list(values)
        self.target_abs_var.set(str(int(target_abs)))
        self._append_log_line(f"# cmd,{cmd_name},M{motor_index:02d},{int(target_abs)}")

    def _current_servo_abs(self, motor_index):
        snapshot = self._get_latest_state()
        if snapshot and motor_index < len(snapshot["servo_angles"]):
            return int(snapshot["servo_angles"][motor_index])
        return 0

    def _current_command_base(self, motor_index):
        cached = self._commanded_abs[motor_index]
        if cached is not None:
            return int(cached)
        current = self._current_servo_abs(motor_index)
        self._commanded_abs[motor_index] = current
        self.target_abs_var.set(str(current))
        return current

    def _build_safe_hold_targets(self, snapshot):
        if self._hold_abs is not None and len(self._hold_abs) == MOTOR_COUNT:
            return list(self._hold_abs)
        # Recovery mode fallback: freeze the first complete ServoAbs snapshot.
        # Do not refresh non-selected motors on every step; a bad multi-turn
        # reading can otherwise rewrite the whole 22-motor command packet.
        self._hold_abs = [int(v) for v in snapshot["servo_angles"]]
        return list(self._hold_abs)

    def _on_motor_changed(self, _event=None):
        self._update_motor_mapping_label()
        self._apply_reverse_guard_preset_for_selected_motor()
        self._update_selected_motor_view()

    def _on_observe_joint_changed(self, _event=None):
        self._update_selected_motor_view()

    def _select_motor(self, motor_index):
        self.motor_var.set(f"M{motor_index:02d}")
        self._update_motor_mapping_label()
        self._apply_reverse_guard_preset_for_selected_motor()
        self._update_selected_motor_view()

    def _update_motor_mapping_label(self):
        idx = self._selected_motor_index()
        bus_idx, servo_id = MOTOR_TO_BUS_SERVO[idx]
        self.bus_servo_var.set(f"bus{bus_idx} / ID {servo_id}")
        default_joint_idx = MOTOR_TO_JOINT[idx]
        if default_joint_idx is None:
            self.joint_var.set(self.observe_joint_var.get())
        else:
            default_label = f"J{default_joint_idx:02d}"
            self.joint_var.set(self.observe_joint_var.get())
            if self.observe_joint_var.get() not in [f"J{i:02d}" for i in range(ENCODER_COUNT)]:
                self.observe_joint_var.set(default_label)
                self.joint_var.set(default_label)

    def _apply_reverse_guard_preset_for_selected_motor(self):
        idx = self._selected_motor_index()
        preset = REVERSE_GUARD_PRESETS.get(idx)
        if not preset:
            self.tight_ref_var.set("-")
            return
        joint_idx = int(preset["joint"])
        self.observe_joint_var.set(f"J{joint_idx:02d}")
        self.joint_var.set(f"J{joint_idx:02d}")
        self.safe_min_deg_var.set(f"{float(preset['safe_min']):.3f}".rstrip("0").rstrip("."))
        self.safe_max_deg_var.set(f"{float(preset['safe_max']):.3f}".rstrip("0").rstrip("."))
        self.angle_dir_var.set("+1" if int(preset["motor_plus_angle_dir"]) >= 0 else "-1")
        self.angle_guard_enabled_var.set(True)
        self.tight_ref_var.set(
            f"M{idx:02d}->J{joint_idx:02d}, tight ServoAbs={preset['tight_abs']}, "
            f"tight ActualDeg={preset['tight_angle']}"
        )

    def _on_state_update(self, state):
        snapshot = {
            "timestamp": float(getattr(state, "timestamp", time.time())),
            "encoder_angles": list(getattr(state, "encoder_angles_deg", [])),
            "servo_angles": list(getattr(state, "servo_angles", [])),
            "servo_online": list(getattr(state, "servo_online", [])),
            "servo_raw": list(getattr(state, "servo_raw_positions", [])),
            "servo_raw_online": list(getattr(state, "servo_raw_online", [])),
            "overload_fault": list(getattr(state, "servo_overload_fault", [])),
            "servo_speed": list(getattr(state, "servo_speed", [])),
            "servo_load": list(getattr(state, "servo_load", [])),
            "servo_voltage": list(getattr(state, "servo_voltage", [])),
            "servo_temperature": list(getattr(state, "servo_temperature", [])),
        }
        with self._state_lock:
            self._latest_state = snapshot

    def _get_latest_state(self):
        with self._state_lock:
            if self._latest_state is None:
                return None
            return dict(self._latest_state)

    def _update_selected_motor_view(self):
        idx = self._selected_motor_index()
        snapshot = self._get_latest_state()
        if not snapshot:
            return

        if idx < len(snapshot["servo_angles"]):
            self.servo_abs_var.set(str(int(snapshot["servo_angles"][idx])))
            if self._commanded_abs[idx] is None:
                self._commanded_abs[idx] = int(snapshot["servo_angles"][idx])
        joint_idx = self._selected_observe_joint_index()
        if joint_idx is not None and joint_idx < len(snapshot["encoder_angles"]):
            actual_deg = float(snapshot["encoder_angles"][joint_idx])
            self.joint_angle_var.set(f"{actual_deg:.3f}")
            self.joint_var.set(f"J{joint_idx:02d}")
        else:
            actual_deg = None
            self.joint_angle_var.set("-")
        if idx < len(snapshot["servo_raw"]):
            self.servo_raw_var.set(str(int(snapshot["servo_raw"][idx])))
        if idx < len(snapshot["servo_online"]):
            self.servo_online_var.set("yes" if snapshot["servo_online"][idx] else "no")
        if idx < len(snapshot["servo_raw_online"]):
            self.raw_online_var.set("yes" if snapshot["servo_raw_online"][idx] else "no")
        if idx < len(snapshot["overload_fault"]):
            self.overload_var.set("yes" if snapshot["overload_fault"][idx] else "no")
        if idx < len(snapshot["servo_speed"]):
            self.speed_var.set(str(int(snapshot["servo_speed"][idx])))
        if idx < len(snapshot["servo_load"]):
            self.load_var.set(str(int(snapshot["servo_load"][idx])))
        if idx < len(snapshot["servo_voltage"]):
            self.voltage_var.set(str(int(snapshot["servo_voltage"][idx])))
        if idx < len(snapshot["servo_temperature"]):
            self.temp_var.set(str(int(snapshot["servo_temperature"][idx])))
        self._refresh_angle_guard_status(actual_deg)

    def _capture_snapshot(self):
        idx = self._selected_motor_index()
        bus_idx, servo_id = MOTOR_TO_BUS_SERVO[idx]
        joint_label = self.observe_joint_var.get()
        line = ",".join(
            [
                datetime.now().strftime("%H:%M:%S.%f")[:-3],
                f"M{idx:02d}",
                joint_label,
                f"bus{bus_idx}",
                str(servo_id),
                self.target_abs_var.get(),
                self.joint_angle_var.get(),
                self.safe_min_deg_var.get(),
                self.safe_max_deg_var.get(),
                "1" if self.angle_guard_enabled_var.get() else "0",
                self.angle_dir_var.get(),
                self.servo_abs_var.get(),
                self.servo_raw_var.get(),
                self.servo_online_var.get(),
                self.raw_online_var.get(),
                self.overload_var.get(),
                self.speed_var.get(),
                self.load_var.get(),
                self.voltage_var.get(),
                self.temp_var.get(),
                "snapshot",
            ]
        )
        self._append_log_line(line)

    def _append_log_line(self, line):
        self.log_text.configure(state="normal")
        self.log_text.insert("end", line.rstrip() + "\n")
        self.log_text.see("end")
        rows = int(self.snapshot_count_var.get() or "0")
        self.snapshot_count_var.set(str(rows + 1))
        self.log_text.configure(state="disabled")

    def _clear_log(self):
        self.log_text.configure(state="normal")
        self.log_text.delete("1.0", "end")
        self.log_text.insert(
            "end",
            "time,motor,joint,bus,servo_id,target_abs,actual_deg,safe_min_deg,safe_max_deg,guard_enabled,angle_dir,"
            "servo_abs,servo_raw,servo_online,raw_online,overload,speed,load,voltage,temp,cmd\n",
        )
        self.log_text.configure(state="disabled")
        self.snapshot_count_var.set("0")

    def _export_log(self):
        ts = datetime.now().strftime("%Y%m%d_%H%M%S")
        path = f"openloop_motor_log_{ts}.csv"
        with open(path, "w", encoding="utf-8") as f:
            f.write(self.log_text.get("1.0", "end"))
        self._append_log_line(f"# exported,{path}")

    def _poll_ui(self):
        self._update_selected_motor_view()
        if self.auto_log_var.get():
            now = time.monotonic()
            if now - self._last_auto_log_time >= 0.3:
                self._capture_snapshot()
                self._last_auto_log_time = now
        self.root.after(300, self._poll_ui)

    def _clamp_abs_target(self, value):
        return max(MOTOR_ABS_CMD_MIN, min(MOTOR_ABS_CMD_MAX, int(value)))

    def _safe_int(self, text, default):
        try:
            return int(float(text))
        except (TypeError, ValueError):
            return int(default)

    def _safe_float(self, text, default):
        try:
            return float(text)
        except (TypeError, ValueError):
            return float(default)

    def _current_joint_angle(self, motor_index):
        snapshot = self._get_latest_state()
        if not snapshot:
            return None
        joint_idx = self._selected_observe_joint_index()
        if joint_idx >= len(snapshot["encoder_angles"]):
            return None
        return float(snapshot["encoder_angles"][joint_idx])

    def _set_min_from_current_angle(self):
        idx = self._selected_motor_index()
        angle = self._current_joint_angle(idx)
        if angle is None:
            messagebox.showwarning("No Angle", "Current joint angle is not available yet.")
            return
        self.safe_min_deg_var.set(f"{angle:.3f}")
        self._refresh_angle_guard_status(angle)

    def _set_max_from_current_angle(self):
        idx = self._selected_motor_index()
        angle = self._current_joint_angle(idx)
        if angle is None:
            messagebox.showwarning("No Angle", "Current joint angle is not available yet.")
            return
        self.safe_max_deg_var.set(f"{angle:.3f}")
        self._refresh_angle_guard_status(angle)

    def _refresh_angle_guard_status(self, actual_deg=None):
        if not self.angle_guard_enabled_var.get():
            self.angle_guard_status_var.set("Angle guard: disabled")
            return
        if actual_deg is None:
            self.angle_guard_status_var.set("Angle guard: no angle")
            return
        min_text = self.safe_min_deg_var.get().strip()
        max_text = self.safe_max_deg_var.get().strip()
        if not min_text or not max_text:
            self.angle_guard_status_var.set("Angle guard: waiting for your range")
            return
        min_deg = self._safe_float(min_text, float("-inf"))
        max_deg = self._safe_float(max_text, float("inf"))
        if min_deg > max_deg:
            self.angle_guard_status_var.set("Angle guard: invalid range")
            return
        if actual_deg < min_deg:
            self.angle_guard_status_var.set(f"Angle guard: below min ({actual_deg:.2f} < {min_deg:.2f})")
        elif actual_deg > max_deg:
            self.angle_guard_status_var.set(f"Angle guard: above max ({actual_deg:.2f} > {max_deg:.2f})")
        else:
            self.angle_guard_status_var.set(f"Angle guard: safe ({actual_deg:.2f})")

    def _check_angle_guard(self, motor_index, target_abs):
        if not self.angle_guard_enabled_var.get():
            return True, "Angle guard disabled"

        actual_deg = self._current_joint_angle(motor_index)
        if actual_deg is None:
            return False, "Current joint angle is unavailable, guard blocks motion."

        min_text = self.safe_min_deg_var.get().strip()
        max_text = self.safe_max_deg_var.get().strip()
        if not min_text or not max_text:
            return False, "Safe angle range is not set yet."
        min_deg = self._safe_float(min_text, float("-inf"))
        max_deg = self._safe_float(max_text, float("inf"))
        if min_deg > max_deg:
            return False, "Safe angle range is invalid (min > max)."

        current_abs = self._current_servo_abs(motor_index)
        delta_abs = int(target_abs) - int(current_abs)
        if delta_abs == 0:
            return True, "No servo movement"

        try:
            angle_dir = int(self.angle_dir_var.get())
        except ValueError:
            angle_dir = 1
        angle_dir = 1 if angle_dir >= 0 else -1
        predicted_angle_sign = angle_dir if delta_abs > 0 else -angle_dir

        if actual_deg <= min_deg and predicted_angle_sign < 0:
            return False, f"Joint angle {actual_deg:.2f} is already at/below safe min {min_deg:.2f}."
        if actual_deg >= max_deg and predicted_angle_sign > 0:
            return False, f"Joint angle {actual_deg:.2f} is already at/above safe max {max_deg:.2f}."

        return True, "Angle guard passed"

    def _on_close(self):
        self._disconnect()
        self.root.destroy()

    def run(self):
        self.root.mainloop()


def main():
    app = OpenLoopMotorTestUI()
    app.run()


if __name__ == "__main__":
    main()
