import argparse
import queue
import tkinter as tk
from tkinter import messagebox, ttk
from typing import List, Optional

from comm_layer import LowerComputerComm, list_ports
from protocol import ENCODER_COUNT, MOTOR_COUNT


MOTOR_TO_JOINT = [
    0, 1, 2, 3, 4, 5, 6, 7,
    10, 9, 8, 11, 12, 13, 14, 15,
    16, 16, 17, 18, 19, 20,
]

JOINT_TO_MOTORS = {}
for _motor, _joint in enumerate(MOTOR_TO_JOINT):
    JOINT_TO_MOTORS.setdefault(_joint, []).append(_motor)


def load_mag(raw_load: int) -> int:
    return int(raw_load) & 0x03FF


def load_dir(raw_load: int) -> str:
    return "+" if (int(raw_load) & 0x0400) else "-"


def format_joint_option(joint: int) -> str:
    motors = JOINT_TO_MOTORS.get(joint, [])
    motor_text = ",".join(f"M{m:02d}" for m in motors) if motors else "no motor"
    return f"J{joint:02d} -> {motor_text}"


class JointPidCheckUi:
    def __init__(self, port: Optional[str] = None, joint: int = 10):
        self.root = tk.Tk()
        self.root.title("Simple Joint PID Check - All Joints")
        self.root.geometry("680x540")

        self.comm: Optional[LowerComputerComm] = None
        self.model = None
        self.target_cache: List[float] = [0.0] * ENCODER_COUNT
        self.target_cache_ready = False

        self.port_var = tk.StringVar(value=port or "")
        self.joint_var = tk.IntVar(value=joint)
        self.joint_select_var = tk.StringVar(value=format_joint_option(joint))
        self.target_var = tk.StringVar(value="0.0")
        self.status_var = tk.StringVar(value="Disconnected")

        self.value_vars = {
            "pid_actual": tk.StringVar(value="-"),
            "sensor_mapped": tk.StringVar(value="-"),
            "actual_source": tk.StringVar(value="-"),
            "target_dbg": tk.StringVar(value="-"),
            "error": tk.StringVar(value="-"),
            "loop1": tk.StringVar(value="-"),
            "loop2_actual": tk.StringVar(value="-"),
            "loop2": tk.StringVar(value="-"),
            "cmd_valid": tk.StringVar(value="-"),
            "cmd_pos": tk.StringVar(value="-"),
            "motor": tk.StringVar(value="-"),
            "servo_abs": tk.StringVar(value="-"),
            "servo_raw": tk.StringVar(value="-"),
            "servo_speed": tk.StringVar(value="-"),
            "servo_load": tk.StringVar(value="-"),
            "servo_online": tk.StringVar(value="-"),
            "sensor_ok": tk.StringVar(value="-"),
        }

        self._build_ui()
        self._refresh_ports()
        self.root.protocol("WM_DELETE_WINDOW", self._on_close)
        self.root.after(80, self._poll_comm)

    def _build_ui(self) -> None:
        pad = {"padx": 8, "pady": 5}

        top = ttk.LabelFrame(self.root, text="Connection")
        top.pack(fill="x", padx=10, pady=8)
        ttk.Label(top, text="Port").grid(row=0, column=0, sticky="w", **pad)
        self.port_combo = ttk.Combobox(top, textvariable=self.port_var, width=18)
        self.port_combo.grid(row=0, column=1, sticky="w", **pad)
        ttk.Button(top, text="Refresh", command=self._refresh_ports).grid(row=0, column=2, **pad)
        ttk.Button(top, text="Connect", command=self._connect).grid(row=0, column=3, **pad)
        ttk.Button(top, text="Disconnect", command=self._disconnect).grid(row=0, column=4, **pad)
        ttk.Button(top, text="Rebase All Abs", command=self._rebase_all_abs).grid(row=1, column=1, **pad)
        ttk.Label(top, text="Use after servo power-cycle while P4 stayed on").grid(
            row=1, column=2, columnspan=3, sticky="w", **pad
        )

        ctrl = ttk.LabelFrame(self.root, text="PID Target")
        ctrl.pack(fill="x", padx=10, pady=8)
        ttk.Label(ctrl, text="Joint").grid(row=0, column=0, sticky="w", **pad)
        joint_combo = ttk.Combobox(
            ctrl,
            textvariable=self.joint_select_var,
            values=[format_joint_option(i) for i in range(ENCODER_COUNT)],
            width=20,
            state="readonly",
        )
        joint_combo.grid(row=0, column=1, sticky="w", **pad)
        joint_combo.bind("<<ComboboxSelected>>", self._on_joint_selected)
        ttk.Label(ctrl, text="Select any calibrated joint / mapped servo").grid(
            row=0, column=2, columnspan=3, sticky="w", **pad
        )
        ttk.Label(ctrl, text="Target deg").grid(row=1, column=0, sticky="w", **pad)
        ttk.Entry(ctrl, textvariable=self.target_var, width=12).grid(row=1, column=1, sticky="w", **pad)
        ttk.Button(ctrl, text="Sync Hold", command=self._sync_hold_from_feedback).grid(row=1, column=2, **pad)
        ttk.Button(ctrl, text="Send Target", command=self._send_target).grid(row=1, column=3, **pad)
        ttk.Button(ctrl, text="STOP", command=self._stop).grid(row=1, column=4, **pad)

        steps = ttk.Frame(ctrl)
        steps.grid(row=2, column=0, columnspan=5, sticky="w", **pad)
        for label, delta in (("-5 deg", -5.0), ("-1 deg", -1.0), ("+1 deg", 1.0), ("+5 deg", 5.0)):
            ttk.Button(steps, text=label, command=lambda d=delta: self._step_target(d)).pack(side="left", padx=4)

        live = ttk.LabelFrame(self.root, text="Live Feedback")
        live.pack(fill="both", expand=True, padx=10, pady=8)

        rows = [
            ("Selected motor", "motor"),
            ("Sensor OK", "sensor_ok"),
            ("PID calibrated actual deg", "pid_actual"),
            ("Sensor mapped deg", "sensor_mapped"),
            ("Actual source", "actual_source"),
            ("Firmware target deg", "target_dbg"),
            ("Error deg", "error"),
            ("Outer PID output", "loop1"),
            ("Inner actual abs", "loop2_actual"),
            ("Inner PID output", "loop2"),
            ("Cmd valid", "cmd_valid"),
            ("Cmd target pos", "cmd_pos"),
            ("Servo abs", "servo_abs"),
            ("Servo raw", "servo_raw"),
            ("Servo speed", "servo_speed"),
            ("Servo load", "servo_load"),
            ("Servo online", "servo_online"),
        ]
        for r, (label, key) in enumerate(rows):
            ttk.Label(live, text=label).grid(row=r, column=0, sticky="w", padx=10, pady=3)
            ttk.Label(live, textvariable=self.value_vars[key], width=32).grid(
                row=r, column=1, sticky="w", padx=10, pady=3
            )

        status = ttk.Frame(self.root)
        status.pack(fill="x", padx=10, pady=(0, 8))
        ttk.Label(status, textvariable=self.status_var).pack(side="left")

    def _refresh_ports(self) -> None:
        ports = list_ports()
        values = [device for device, _desc in ports]
        self.port_combo["values"] = values
        if not self.port_var.get() and values:
            self.port_var.set(values[0])

    def _connect(self) -> None:
        if self.comm:
            return
        port = self.port_var.get().strip()
        if not port:
            messagebox.showerror("Port", "Please select a serial port.")
            return
        try:
            self.comm = LowerComputerComm(port)
            self._send_joint_mask()
            self.status_var.set(f"Connected: {port}")
        except Exception as exc:
            self.comm = None
            messagebox.showerror("Connect failed", str(exc))

    def _disconnect(self) -> None:
        if self.comm:
            try:
                self.comm.send_command("stop")
                self.comm.send_command(("joint_pid_mask", 0))
                self.comm.disconnect()
            finally:
                self.comm = None
        self.status_var.set("Disconnected")

    def _rebase_all_abs(self) -> None:
        if not self.comm:
            messagebox.showerror("Serial", "Connect first.")
            return
        self.comm.send_command("stop")
        self.comm.send_command(("joint_pid_mask", 0))
        for motor in range(MOTOR_COUNT):
            self.comm.send_command(("reset_motor_abs", motor))
        self.target_cache_ready = False
        self.status_var.set("STOP + rebase all servo absolute counters sent. Press Sync Hold before moving.")

    def _on_close(self) -> None:
        self._disconnect()
        self.root.destroy()

    def _poll_comm(self) -> None:
        if self.comm:
            latest = None
            while True:
                try:
                    latest = self.comm.rx_queue.get_nowait()
                except queue.Empty:
                    break
            if latest is not None:
                self.model = latest
                if not self.target_cache_ready:
                    self._sync_cache_from_model(send=False, update_entry=True)
                self._update_feedback()
        self.root.after(80, self._poll_comm)

    def _selected_joint(self) -> int:
        text = self.joint_select_var.get().strip()
        if text.startswith("J") and len(text) >= 3:
            try:
                joint = int(text[1:3])
                self.joint_var.set(joint)
                return max(0, min(ENCODER_COUNT - 1, joint))
            except ValueError:
                pass
        try:
            joint = int(self.joint_var.get())
        except Exception:
            joint = 10
        return max(0, min(ENCODER_COUNT - 1, joint))

    def _on_joint_selected(self, _event=None) -> None:
        joint = self._selected_joint()
        self._send_joint_mask()
        actual = self._actual_deg(joint)
        if actual is not None:
            self.target_var.set(f"{max(0.0, actual):.3f}")
        self._update_feedback()

    def _send_joint_mask(self) -> None:
        if not self.comm:
            return
        joint = self._selected_joint()
        self.comm.send_command(("joint_pid_mask", 1 << joint))

    def _selected_motor(self, joint: int) -> Optional[int]:
        motors = JOINT_TO_MOTORS.get(joint, [])
        return motors[0] if motors else None

    def _actual_deg(self, joint: int) -> Optional[float]:
        actual, _source = self._actual_deg_with_source(joint)
        return actual

    def _actual_deg_with_source(self, joint: int) -> tuple[Optional[float], str]:
        if not self.model:
            return None, "-"
        if joint < len(self.model.joint_debug_valid) and self.model.joint_debug_valid[joint]:
            return float(self.model.joint_debug_actual_deg[joint]), "jointDebug.magActualDeg"
        if getattr(self.model, "has_sensor_data", False) and joint < len(self.model.angles):
            return float(self.model.angles[joint]), "sensor mapped count"
        return None, "-"

    def _sensor_mapped_deg(self, joint: int) -> Optional[float]:
        if not self.model or not getattr(self.model, "has_sensor_data", False):
            return None
        if joint >= len(self.model.angles):
            return None
        return float(self.model.angles[joint])

    def _sync_cache_from_model(self, send: bool, update_entry: bool = False) -> bool:
        if not self.model or not getattr(self.model, "has_sensor_data", False):
            self.status_var.set("Waiting for magnetic encoder feedback.")
            return False

        angles = self.model.angles
        copied = 0
        for i in range(min(ENCODER_COUNT, len(angles))):
            enc = self.model.encoders[i]
            if not getattr(enc, "error", False):
                self.target_cache[i] = max(0.0, float(angles[i]))
                copied += 1

        self.target_cache_ready = copied > 0
        joint = self._selected_joint()
        actual = self._actual_deg(joint)
        if update_entry and actual is not None:
            self.target_var.set(f"{max(0.0, actual):.3f}")

        if send and self.comm and self.target_cache_ready:
            self._send_joint_mask()
            self.comm.send_command(("angle_live", list(self.target_cache)))
            self.comm.send_command("start")
            self.status_var.set(f"Single-joint hold sent from feedback ({copied} valid joints).")
        else:
            self.status_var.set(f"Target cache synced from feedback ({copied} valid joints).")
        return self.target_cache_ready

    def _sync_hold_from_feedback(self) -> None:
        self._sync_cache_from_model(send=True, update_entry=True)

    def _read_target_deg(self) -> Optional[float]:
        try:
            value = float(self.target_var.get())
        except ValueError:
            messagebox.showerror("Target", "Target deg must be a number.")
            return None
        return max(0.0, value)

    def _send_target(self) -> None:
        if not self.comm:
            messagebox.showerror("Serial", "Connect first.")
            return
        target = self._read_target_deg()
        if target is None:
            return

        if not self.target_cache_ready:
            # First command initializes all other joints to the current measured
            # pose. After that, step buttons only update the selected joint, so
            # non-selected joints are not re-targeted on every click.
            if not self._sync_cache_from_model(send=False, update_entry=False):
                return

        joint = self._selected_joint()
        self.target_cache[joint] = target
        self._send_joint_mask()
        self.comm.send_command(("angle_live", list(self.target_cache)))
        self.comm.send_command("start")

        motor = self._selected_motor(joint)
        motor_text = f"M{motor:02d}" if motor is not None else "M??"
        self.status_var.set(f"Sent J{joint:02d}/{motor_text} target {target:.3f} deg.")

    def _step_target(self, delta: float) -> None:
        current = self._read_target_deg()
        if current is None:
            return
        self.target_var.set(f"{max(0.0, current + delta):.3f}")
        self._send_target()

    def _stop(self) -> None:
        if self.comm:
            self.comm.send_command("stop")
            self.status_var.set("STOP sent.")

    def _fmt_float(self, value: Optional[float], digits: int = 3) -> str:
        if value is None:
            return "-"
        return f"{value:.{digits}f}"

    def _update_feedback(self) -> None:
        if not self.model:
            return
        joint = self._selected_joint()
        motor = self._selected_motor(joint)
        self.value_vars["motor"].set(f"J{joint:02d} -> M{motor:02d}" if motor is not None else f"J{joint:02d} -> none")

        sensor_ok = "-"
        if joint < len(self.model.encoders):
            sensor_ok = "1" if not self.model.encoders[joint].error else "0"
        self.value_vars["sensor_ok"].set(sensor_ok)

        actual, source = self._actual_deg_with_source(joint)
        sensor_mapped = self._sensor_mapped_deg(joint)
        debug_target = None
        if joint < len(self.model.joint_debug_target_deg):
            debug_target = float(self.model.joint_debug_target_deg[joint])
        self.value_vars["pid_actual"].set(self._fmt_float(actual))
        self.value_vars["sensor_mapped"].set(self._fmt_float(sensor_mapped))
        self.value_vars["actual_source"].set(source)
        self.value_vars["target_dbg"].set(self._fmt_float(debug_target))
        if actual is not None and debug_target is not None:
            self.value_vars["error"].set(f"{debug_target - actual:.3f}")
        else:
            self.value_vars["error"].set("-")

        if joint < len(self.model.joint_debug_valid) and self.model.joint_debug_valid[joint]:
            self.value_vars["loop1"].set(self._fmt_float(self.model.joint_debug_loop1_output[joint]))
            self.value_vars["loop2_actual"].set(self._fmt_float(self.model.joint_debug_loop2_actual[joint], 1))
            self.value_vars["loop2"].set(self._fmt_float(self.model.joint_debug_loop2_output[joint]))
            self.value_vars["cmd_valid"].set("1" if self.model.joint_debug_cmd_valid[joint] else "0")
            self.value_vars["cmd_pos"].set(str(self.model.joint_debug_cmd_target_pos[joint]))
        else:
            for key in ("loop1", "loop2_actual", "loop2", "cmd_valid", "cmd_pos"):
                self.value_vars[key].set("-")

        if motor is not None and 0 <= motor < MOTOR_COUNT:
            self.value_vars["servo_abs"].set(str(self.model.servo_angles[motor]))
            self.value_vars["servo_raw"].set(str(self.model.servo_raw_positions[motor]))
            self.value_vars["servo_speed"].set(str(self.model.servo_speed[motor]))
            raw_load = self.model.servo_load[motor]
            self.value_vars["servo_load"].set(
                f"{raw_load}  mag={load_mag(raw_load)} dir={load_dir(raw_load)}"
            )
            online = (
                self.model.servo_online[motor]
                or self.model.servo_raw_online[motor]
                or self.model.servo_telem_online[motor]
            )
            self.value_vars["servo_online"].set("1" if online else "0")

    def run(self) -> None:
        self.root.mainloop()


def main() -> None:
    parser = argparse.ArgumentParser(description="Small PID check UI for calibrated joint control.")
    parser.add_argument("-p", "--port", default=None, help="Serial port, for example COM19")
    parser.add_argument("-j", "--joint", type=int, default=10, help="Joint index, default J10/M8")
    args = parser.parse_args()
    joint = max(0, min(ENCODER_COUNT - 1, int(args.joint)))
    app = JointPidCheckUi(port=args.port, joint=joint)
    app.run()


if __name__ == "__main__":
    main()
