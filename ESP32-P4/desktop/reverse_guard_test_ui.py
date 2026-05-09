import threading
import time
import tkinter as tk
from datetime import datetime
from tkinter import messagebox, ttk

from comm_layer import list_ports
from core_logic import HandController
from protocol import ENCODER_COUNT, ControlMode


JOINT_TARGET_MIN_DEG_BY_INDEX = [
    0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0,
    0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0,
    0.0, 0.0, 0.0, 0.0, 0.0,
]

JOINT_TARGET_MAX_DEG_BY_INDEX = [
    63.98, 73.98, 88.00, 92.99, 64.99, 74.99, 88.00, 92.99,
    83.98, 83.98, 83.98, 83.98, 83.98, 83.98, 83.98, 83.98,
    83.98, 83.98, 83.98, 83.98, 83.98,
]

MOTOR_TO_JOINT_INDEX = [
    0, 1, 2, 3, 4, 5, 6, 7, 10, 9, 8,
    11, 12, 13, 14, 15, 16, 16, 17, 18, 19, 20,
]

JOINT_TO_PRIMARY_MOTOR_INDEX = [-1] * ENCODER_COUNT
for _motor_index, _joint_index in enumerate(MOTOR_TO_JOINT_INDEX):
    if 0 <= _joint_index < ENCODER_COUNT and JOINT_TO_PRIMARY_MOTOR_INDEX[_joint_index] < 0:
        JOINT_TO_PRIMARY_MOTOR_INDEX[_joint_index] = _motor_index


class ReverseGuardMiniUI:
    def __init__(self):
        self.root = tk.Tk()
        self.root.title("Reverse Guard Test Mini UI")
        self.root.geometry("980x760")

        self.controller = HandController()
        self.controller.register_update_callback(self._on_state_update)

        self._state_lock = threading.Lock()
        self._latest_state = None
        self._last_auto_log_time = 0.0

        self.guard_enabled = [False] * ENCODER_COUNT
        self.guard_sign = [1] * ENCODER_COUNT
        self.guard_x1_abs = [0] * ENCODER_COUNT

        self.port_var = tk.StringVar(value="")
        self.status_var = tk.StringVar(value="Disconnected")
        self.joint_var = tk.StringVar(value="J00")
        self.target_var = tk.StringVar(value="0.0")
        self.step_var = tk.StringVar(value="2.0")
        self.guard_enable_var = tk.BooleanVar(value=False)
        self.guard_sign_var = tk.StringVar(value="+")
        self.guard_x1_var = tk.StringVar(value="0")
        self.auto_log_var = tk.BooleanVar(value=False)

        self.actual_var = tk.StringVar(value="-")
        self.target_now_var = tk.StringVar(value="-")
        self.encoder_valid_var = tk.StringVar(value="-")
        self.reverse_fault_var = tk.StringVar(value="-")
        self.primary_motor_var = tk.StringVar(value="-")
        self.servo_abs_var = tk.StringVar(value="-")
        self.servo_raw_var = tk.StringVar(value="-")
        self.servo_online_var = tk.StringVar(value="-")
        self.overload_var = tk.StringVar(value="-")
        self.debug_valid_var = tk.StringVar(value="-")
        self.debug_cmd_var = tk.StringVar(value="-")
        self.guard_now_var = tk.StringVar(value="off")
        self.snapshot_count_var = tk.StringVar(value="0")

        self._build_ui()
        self._refresh_ports()
        self._load_guard_fields_for_joint(0)

        self.root.protocol("WM_DELETE_WINDOW", self._on_close)
        self.root.after(300, self._poll_ui)

    def _build_ui(self):
        self.root.columnconfigure(0, weight=1)
        self.root.rowconfigure(4, weight=1)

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

        ops = ttk.LabelFrame(self.root, text="Commands", padding=10)
        ops.grid(row=1, column=0, sticky="ew", padx=10, pady=(0, 8))
        ttk.Button(ops, text="ENABLE / START", command=self._cmd_start).grid(row=0, column=0, padx=4, pady=4)
        ttk.Button(ops, text="E-STOP / STOP", command=self._cmd_stop).grid(row=0, column=1, padx=4, pady=4)
        ttk.Button(ops, text="Clear Fault / RESET", command=self._cmd_reset).grid(row=0, column=2, padx=4, pady=4)
        ttk.Label(
            ops,
            text="Recommended order: Connect -> ENABLE -> Send Target / Release / Pull -> Apply Guard -> Capture",
        ).grid(row=0, column=3, padx=(16, 0), sticky="w")

        center = ttk.Frame(self.root, padding=(10, 0, 10, 0))
        center.grid(row=2, column=0, sticky="ew")
        center.columnconfigure(0, weight=1)
        center.columnconfigure(1, weight=1)

        ctrl = ttk.LabelFrame(center, text="Single-Joint Test", padding=10)
        ctrl.grid(row=0, column=0, sticky="nsew", padx=(0, 6))
        ctrl.columnconfigure(1, weight=1)

        ttk.Label(ctrl, text="Joint").grid(row=0, column=0, sticky="w")
        self.joint_combo = ttk.Combobox(
            ctrl,
            textvariable=self.joint_var,
            state="readonly",
            values=[f"J{i:02d}" for i in range(ENCODER_COUNT)],
            width=8,
        )
        self.joint_combo.grid(row=0, column=1, sticky="w")
        self.joint_combo.bind("<<ComboboxSelected>>", self._on_joint_changed)

        ttk.Label(ctrl, text="Target (deg)").grid(row=1, column=0, sticky="w", pady=(8, 0))
        ttk.Entry(ctrl, textvariable=self.target_var, width=12).grid(row=1, column=1, sticky="w", pady=(8, 0))
        ttk.Button(ctrl, text="Send Target", command=self._send_target).grid(row=1, column=2, padx=6, pady=(8, 0))

        ttk.Label(ctrl, text="Step (deg)").grid(row=2, column=0, sticky="w", pady=(8, 0))
        ttk.Entry(ctrl, textvariable=self.step_var, width=12).grid(row=2, column=1, sticky="w", pady=(8, 0))
        ttk.Button(ctrl, text="Release Step", command=self._release_step).grid(row=2, column=2, padx=6, pady=(8, 0))
        ttk.Button(ctrl, text="Pull Step", command=self._pull_step).grid(row=2, column=3, padx=6, pady=(8, 0))

        guard = ttk.LabelFrame(center, text="Tendon Guard", padding=10)
        guard.grid(row=0, column=1, sticky="nsew", padx=(6, 0))
        guard.columnconfigure(1, weight=1)

        ttk.Checkbutton(guard, text="Enable guard", variable=self.guard_enable_var).grid(
            row=0, column=0, columnspan=2, sticky="w"
        )
        ttk.Label(guard, text="Sign").grid(row=1, column=0, sticky="w", pady=(8, 0))
        ttk.Combobox(
            guard,
            textvariable=self.guard_sign_var,
            state="readonly",
            values=["+", "-"],
            width=8,
        ).grid(row=1, column=1, sticky="w", pady=(8, 0))
        ttk.Label(guard, text="x1(abs)").grid(row=2, column=0, sticky="w", pady=(8, 0))
        ttk.Entry(guard, textvariable=self.guard_x1_var, width=14).grid(row=2, column=1, sticky="w", pady=(8, 0))
        ttk.Button(guard, text="Copy ServoAbs(now)", command=self._copy_servo_abs_to_x1).grid(
            row=3, column=0, padx=(0, 6), pady=(10, 0), sticky="w"
        )
        ttk.Button(guard, text="Apply Guard", command=self._apply_guard).grid(
            row=3, column=1, pady=(10, 0), sticky="w"
        )
        ttk.Label(
            guard,
            text="Tip: set x1(abs) close to ServoAbs(now), then send a release command to verify blocking.",
            wraplength=360,
        ).grid(row=4, column=0, columnspan=2, sticky="w", pady=(10, 0))

        stats = ttk.LabelFrame(self.root, text="Data To Collect", padding=10)
        stats.grid(row=3, column=0, sticky="ew", padx=10, pady=(8, 8))

        stat_items = [
            ("ActualDeg", self.actual_var),
            ("TargetDeg", self.target_now_var),
            ("EncoderValid", self.encoder_valid_var),
            ("ReverseFault", self.reverse_fault_var),
            ("PrimaryMotor", self.primary_motor_var),
            ("ServoAbs(now)", self.servo_abs_var),
            ("ServoRaw(now)", self.servo_raw_var),
            ("ServoOnline", self.servo_online_var),
            ("OverloadFault", self.overload_var),
            ("JointDebugValid", self.debug_valid_var),
            ("CmdTargetPos", self.debug_cmd_var),
            ("Guard(now)", self.guard_now_var),
        ]
        for i, (label, var) in enumerate(stat_items):
            row = i // 4
            col = (i % 4) * 2
            ttk.Label(stats, text=label).grid(row=row, column=col, sticky="w", padx=(0, 6), pady=2)
            ttk.Label(stats, textvariable=var, width=16).grid(row=row, column=col + 1, sticky="w", pady=2)

        log_frame = ttk.LabelFrame(self.root, text="Snapshot Log", padding=10)
        log_frame.grid(row=4, column=0, sticky="nsew", padx=10, pady=(0, 10))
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
            "time,joint,actual_deg,target_deg,encoder_valid,reverse_fault,primary_motor,servo_abs,servo_raw,"
            "servo_online,overload_fault,guard_enabled,guard_sign,x1_abs,cmd\n",
        )
        self.log_text.configure(state="disabled")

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
        self._append_log_line(f"# connected to {port}")

    def _disconnect(self):
        try:
            self.controller.shutdown()
        except Exception:
            pass
        self.status_var.set("Disconnected")

    def _cmd_start(self):
        self.controller.start()
        self._append_log_line("# cmd,start")

    def _cmd_stop(self):
        self.controller.stop()
        self._append_log_line("# cmd,stop")

    def _cmd_reset(self):
        self.controller.reset()
        self._append_log_line("# cmd,reset")

    def _send_target(self):
        idx = self._selected_joint_index()
        target = self._safe_float(self.target_var.get(), 0.0)
        self._send_single_joint_target(idx, target, "send_target")

    def _release_step(self):
        idx = self._selected_joint_index()
        step = abs(self._safe_float(self.step_var.get(), 2.0))
        actual = self._current_actual_deg(idx)
        self._send_single_joint_target(idx, actual - step, "release_step")

    def _pull_step(self):
        idx = self._selected_joint_index()
        step = abs(self._safe_float(self.step_var.get(), 2.0))
        actual = self._current_actual_deg(idx)
        self._send_single_joint_target(idx, actual + step, "pull_step")

    def _send_single_joint_target(self, joint_index, target_deg, cmd_name):
        target_deg = self._clamp_joint_target(joint_index, target_deg)
        snapshot = self._get_latest_state()
        if snapshot and len(snapshot["targets"]) == ENCODER_COUNT:
            angles = list(snapshot["targets"])
        else:
            angles = [0.0] * ENCODER_COUNT
        angles[joint_index] = target_deg
        self.controller.set_control_mode(ControlMode.JOINT_ANGLE)
        self.controller.set_target_angles(angles)
        self.target_var.set(f"{target_deg:.3f}")
        self._append_log_line(f"# cmd,{cmd_name},J{joint_index:02d},{target_deg:.3f}")

    def _copy_servo_abs_to_x1(self):
        idx = self._selected_joint_index()
        snapshot = self._get_latest_state()
        motor_index = JOINT_TO_PRIMARY_MOTOR_INDEX[idx]
        if not snapshot or motor_index < 0 or motor_index >= len(snapshot["servo_angles"]):
            messagebox.showwarning("No Servo Data", "ServoAbs(now) is not available yet.")
            return
        self.guard_x1_var.set(str(int(snapshot["servo_angles"][motor_index])))

    def _apply_guard(self):
        idx = self._selected_joint_index()
        enabled = bool(self.guard_enable_var.get())
        sign = 1 if self.guard_sign_var.get().strip() != "-" else -1
        x1_abs = int(self._safe_float(self.guard_x1_var.get(), 0.0))

        self.guard_enabled[idx] = enabled
        self.guard_sign[idx] = sign
        self.guard_x1_abs[idx] = x1_abs

        payload = [
            (self.guard_enabled[i], self.guard_sign[i], self.guard_x1_abs[i])
            for i in range(ENCODER_COUNT)
        ]
        self.controller.set_tendon_guard_config(payload)
        sign_text = "+" if sign >= 0 else "-"
        self._append_log_line(
            f"# cmd,apply_guard,J{idx:02d},enabled={int(enabled)},sign={sign_text},x1_abs={x1_abs}"
        )

    def _on_joint_changed(self, _event=None):
        self._load_guard_fields_for_joint(self._selected_joint_index())
        self._update_selected_joint_view()

    def _load_guard_fields_for_joint(self, joint_index):
        self.guard_enable_var.set(self.guard_enabled[joint_index])
        self.guard_sign_var.set("+" if self.guard_sign[joint_index] >= 0 else "-")
        self.guard_x1_var.set(str(self.guard_x1_abs[joint_index]))

    def _on_state_update(self, state):
        snapshot = {
            "timestamp": float(getattr(state, "timestamp", time.time())),
            "angles": list(getattr(state, "angles", [])),
            "targets": list(getattr(state, "target_angles", [])),
            "encoder_error": [bool(e.error) for e in getattr(state, "encoders", [])],
            "servo_angles": list(getattr(state, "servo_angles", [])),
            "servo_online": list(getattr(state, "servo_online", [])),
            "servo_raw": list(getattr(state, "servo_raw_positions", [])),
            "servo_raw_online": list(getattr(state, "servo_raw_online", [])),
            "reverse_fault": list(getattr(state, "joint_reverse_release_fault", [])),
            "overload_fault": list(getattr(state, "servo_overload_fault", [])),
            "joint_debug_valid": list(getattr(state, "joint_debug_valid", [])),
            "joint_debug_target": list(getattr(state, "joint_debug_target_deg", [])),
            "joint_debug_actual": list(getattr(state, "joint_debug_actual_deg", [])),
            "joint_debug_cmd_valid": list(getattr(state, "joint_debug_cmd_valid", [])),
            "joint_debug_cmd_target_pos": list(getattr(state, "joint_debug_cmd_target_pos", [])),
            "has_sensor_data": bool(getattr(state, "has_sensor_data", False)),
            "has_servo_angle_data": bool(getattr(state, "has_servo_angle_data", False)),
            "has_servo_raw_data": bool(getattr(state, "has_servo_raw_data", False)),
        }
        with self._state_lock:
            self._latest_state = snapshot

    def _get_latest_state(self):
        with self._state_lock:
            if self._latest_state is None:
                return None
            return dict(self._latest_state)

    def _current_actual_deg(self, joint_index):
        snapshot = self._get_latest_state()
        if not snapshot:
            return 0.0
        if joint_index < len(snapshot["joint_debug_valid"]) and snapshot["joint_debug_valid"][joint_index]:
            return float(snapshot["joint_debug_actual"][joint_index])
        if joint_index < len(snapshot["angles"]):
            return float(snapshot["angles"][joint_index])
        return 0.0

    def _clamp_joint_target(self, joint_index, value):
        lo = JOINT_TARGET_MIN_DEG_BY_INDEX[joint_index]
        hi = JOINT_TARGET_MAX_DEG_BY_INDEX[joint_index]
        return max(lo, min(hi, float(value)))

    def _update_selected_joint_view(self):
        idx = self._selected_joint_index()
        snapshot = self._get_latest_state()
        if not snapshot:
            return

        actual_deg = "-"
        target_deg = "-"
        encoder_valid = "-"
        reverse_fault = "-"
        servo_abs = "-"
        servo_raw = "-"
        servo_online = "-"
        overload = "-"
        debug_valid = "-"
        debug_cmd = "-"

        if idx < len(snapshot["angles"]):
            if idx < len(snapshot["joint_debug_valid"]) and snapshot["joint_debug_valid"][idx]:
                actual_deg = f"{snapshot['joint_debug_actual'][idx]:.3f}"
                target_deg = f"{snapshot['joint_debug_target'][idx]:.3f}"
                debug_valid = "yes"
            else:
                actual_deg = f"{snapshot['angles'][idx]:.3f}"
                target_deg = f"{snapshot['targets'][idx]:.3f}" if idx < len(snapshot["targets"]) else "-"
                debug_valid = "no"

        if idx < len(snapshot["encoder_error"]):
            encoder_valid = "yes" if not snapshot["encoder_error"][idx] else "no"
        if idx < len(snapshot["reverse_fault"]):
            reverse_fault = "yes" if snapshot["reverse_fault"][idx] else "no"

        motor_index = JOINT_TO_PRIMARY_MOTOR_INDEX[idx]
        if motor_index >= 0:
            if motor_index < len(snapshot["servo_angles"]):
                servo_abs = str(int(snapshot["servo_angles"][motor_index]))
            if motor_index < len(snapshot["servo_raw"]):
                servo_raw = str(int(snapshot["servo_raw"][motor_index]))
            if motor_index < len(snapshot["servo_online"]):
                servo_online = "yes" if snapshot["servo_online"][motor_index] else "no"
            if motor_index < len(snapshot["overload_fault"]):
                overload = "yes" if snapshot["overload_fault"][motor_index] else "no"
            if motor_index < len(snapshot["joint_debug_cmd_valid"]) and snapshot["joint_debug_cmd_valid"][idx]:
                debug_cmd = str(int(snapshot["joint_debug_cmd_target_pos"][idx]))
            elif idx < len(snapshot["joint_debug_cmd_target_pos"]):
                debug_cmd = str(int(snapshot["joint_debug_cmd_target_pos"][idx]))

        self.actual_var.set(actual_deg)
        self.target_now_var.set(target_deg)
        self.encoder_valid_var.set(encoder_valid)
        self.reverse_fault_var.set(reverse_fault)
        self.primary_motor_var.set(str(motor_index) if motor_index >= 0 else "-")
        self.servo_abs_var.set(servo_abs)
        self.servo_raw_var.set(servo_raw)
        self.servo_online_var.set(servo_online)
        self.overload_var.set(overload)
        self.debug_valid_var.set(debug_valid)
        self.debug_cmd_var.set(debug_cmd)

        sign_text = "+" if self.guard_sign[idx] >= 0 else "-"
        if self.guard_enabled[idx]:
            self.guard_now_var.set(f"{sign_text}{self.guard_x1_abs[idx]}")
        else:
            self.guard_now_var.set(f"off {self.guard_x1_abs[idx]}")

    def _capture_snapshot(self):
        idx = self._selected_joint_index()
        snapshot = self._get_latest_state()
        if not snapshot:
            return

        motor_index = JOINT_TO_PRIMARY_MOTOR_INDEX[idx]
        sign_text = "+" if self.guard_sign[idx] >= 0 else "-"
        line = ",".join(
            [
                datetime.now().strftime("%H:%M:%S.%f")[:-3],
                f"J{idx:02d}",
                self.actual_var.get(),
                self.target_now_var.get(),
                self.encoder_valid_var.get(),
                self.reverse_fault_var.get(),
                str(motor_index),
                self.servo_abs_var.get(),
                self.servo_raw_var.get(),
                self.servo_online_var.get(),
                self.overload_var.get(),
                str(int(self.guard_enabled[idx])),
                sign_text,
                str(self.guard_x1_abs[idx]),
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
            "time,joint,actual_deg,target_deg,encoder_valid,reverse_fault,primary_motor,servo_abs,servo_raw,"
            "servo_online,overload_fault,guard_enabled,guard_sign,x1_abs,cmd\n",
        )
        self.log_text.configure(state="disabled")
        self.snapshot_count_var.set("0")

    def _export_log(self):
        ts = datetime.now().strftime("%Y%m%d_%H%M%S")
        path = f"reverse_guard_log_{ts}.csv"
        with open(path, "w", encoding="utf-8") as f:
            f.write(self.log_text.get("1.0", "end"))
        self._append_log_line(f"# exported,{path}")

    def _poll_ui(self):
        self._update_selected_joint_view()
        if self.auto_log_var.get():
            now = time.monotonic()
            if now - self._last_auto_log_time >= 0.3:
                self._capture_snapshot()
                self._last_auto_log_time = now
        self.root.after(300, self._poll_ui)

    def _safe_float(self, text, default):
        try:
            return float(text)
        except (TypeError, ValueError):
            return float(default)

    def _on_close(self):
        self._disconnect()
        self.root.destroy()

    def run(self):
        self.root.mainloop()


def main():
    app = ReverseGuardMiniUI()
    app.run()


if __name__ == "__main__":
    main()
