import argparse
import csv
import time
from datetime import datetime
from pathlib import Path

import serial

from protocol import (
    BAUDRATE,
    ENCODER_COUNT,
    MOTOR_ABS_CMD_MAX,
    MOTOR_ABS_CMD_MIN,
    MOTOR_COUNT,
    SENSOR_STREAM_MODE_SIGNED_I16,
    build_motor_pos_abs_cmd,
    build_reset_motor_abs_cmd,
    build_start_cmd,
    build_stop_cmd,
    build_stream_mode_cmd,
    parse_frame,
    parse_joint_debug_packet,
    parse_sensor_packet,
    parse_servo_angle_packet,
    parse_servo_raw_packet,
    parse_servo_telem_packet,
)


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

CSV_FIELDS = [
    "time",
    "elapsed_ms",
    "dt_ms",
    "packet_index",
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
    "load_raw",
    "load_mag",
    "load_dir",
    "speed",
    "voltage",
    "temperature",
    "sensor_angle",
    "sensor_ok",
    "pid_actual_deg",
    "pid_target_deg",
    "pid_loop1",
    "pid_loop2_actual",
    "pid_loop2",
    "pid_cmd_valid",
    "pid_cmd_pos",
    "note",
]


def _clamp_abs(value: int) -> int:
    return max(MOTOR_ABS_CMD_MIN, min(MOTOR_ABS_CMD_MAX, int(value)))


def _decode_load(raw_load: int) -> tuple[int, int]:
    raw = int(raw_load)
    return raw & 0x03FF, 1 if (raw & 0x0400) else 0


def _fmt_float(value) -> str:
    if value is None:
        return ""
    try:
        return f"{float(value):.3f}"
    except Exception:
        return ""


def _wait_for_abs(ser, state, rx_buf: bytearray, timeout_s: float) -> bytearray:
    deadline = time.perf_counter() + timeout_s
    while time.perf_counter() < deadline:
        chunk = ser.read(ser.in_waiting or 1)
        if chunk:
            rx_buf.extend(chunk)
            packets, rx_buf = parse_frame(bytes(rx_buf))
            _update_state_from_packets(state, packets)
            if all(v is not None for v in state["servo_abs"]):
                return rx_buf
        else:
            time.sleep(0.001)
    return rx_buf


def _update_state_from_packets(state, packets):
    for pkt_type, payload in packets:
        if pkt_type == 0x01:
            angles, errors = parse_sensor_packet(payload)
            for i in range(min(ENCODER_COUNT, len(angles))):
                state["sensor_angle"][i] = int(angles[i])
                state["sensor_ok"][i] = not bool(errors[i]) if i < len(errors) else False
        elif pkt_type == 0x03:
            parsed = parse_servo_angle_packet(payload)
            if parsed is not None:
                values, online = parsed
                for i in range(min(MOTOR_COUNT, len(values))):
                    state["servo_abs"][i] = int(values[i])
                    state["servo_online"][i] = bool(online[i]) if i < len(online) else False
        elif pkt_type == 0x09:
            parsed = parse_servo_raw_packet(payload)
            if parsed is not None:
                values, online = parsed
                for i in range(min(MOTOR_COUNT, len(values))):
                    state["servo_raw"][i] = int(values[i])
                    state["raw_online"][i] = bool(online[i]) if i < len(online) else False
        elif pkt_type == 0x04:
            parsed = parse_joint_debug_packet(payload)
            if parsed is not None:
                (
                    joint,
                    valid,
                    target_deg,
                    actual_deg,
                    loop1,
                    loop2_actual,
                    loop2,
                    cmd_valid,
                    cmd_pos,
                ) = parsed
                if 0 <= joint < ENCODER_COUNT:
                    state["pid_valid"][joint] = bool(valid)
                    state["pid_target_deg"][joint] = float(target_deg)
                    state["pid_actual_deg"][joint] = float(actual_deg)
                    state["pid_loop1"][joint] = float(loop1)
                    state["pid_loop2_actual"][joint] = float(loop2_actual)
                    state["pid_loop2"][joint] = float(loop2)
                    state["pid_cmd_valid"][joint] = bool(cmd_valid)
                    state["pid_cmd_pos"][joint] = int(cmd_pos)


def _new_state():
    return {
        "servo_abs": [None] * MOTOR_COUNT,
        "servo_raw": [None] * MOTOR_COUNT,
        "servo_online": [False] * MOTOR_COUNT,
        "raw_online": [False] * MOTOR_COUNT,
        "sensor_angle": [None] * ENCODER_COUNT,
        "sensor_ok": [False] * ENCODER_COUNT,
        "pid_valid": [False] * ENCODER_COUNT,
        "pid_target_deg": [None] * ENCODER_COUNT,
        "pid_actual_deg": [None] * ENCODER_COUNT,
        "pid_loop1": [None] * ENCODER_COUNT,
        "pid_loop2_actual": [None] * ENCODER_COUNT,
        "pid_loop2": [None] * ENCODER_COUNT,
        "pid_cmd_valid": [False] * ENCODER_COUNT,
        "pid_cmd_pos": [None] * ENCODER_COUNT,
    }


def _write_telem_row(writer, state, args, telem, elapsed_ms, dt_ms, packet_index, command_target, note):
    motor = int(args.motor)
    joint = MOTOR_TO_JOINT[motor]
    bus, servo_id = MOTOR_TO_BUS_SERVO[motor]
    speeds, loads, volts, temps, online = telem
    raw_load = int(loads[motor]) if motor < len(loads) else 0
    load_mag, load_dir = _decode_load(raw_load)
    writer.writerow({
        "time": datetime.now().strftime("%H:%M:%S.%f")[:-3],
        "elapsed_ms": f"{elapsed_ms:.3f}",
        "dt_ms": "" if dt_ms is None else f"{dt_ms:.3f}",
        "packet_index": packet_index,
        "motor": f"M{motor:02d}",
        "joint": f"J{joint:02d}",
        "bus": f"bus{bus}",
        "servo_id": servo_id,
        "direction": args.direction,
        "command_target_abs": "" if command_target is None else int(command_target),
        "servo_abs": "" if state["servo_abs"][motor] is None else int(state["servo_abs"][motor]),
        "servo_raw": "" if state["servo_raw"][motor] is None else int(state["servo_raw"][motor]),
        "servo_online": int(bool(online[motor])) if motor < len(online) else 0,
        "raw_online": int(bool(state["raw_online"][motor])),
        "load_raw": raw_load,
        "load_mag": load_mag,
        "load_dir": load_dir,
        "speed": int(speeds[motor]) if motor < len(speeds) else "",
        "voltage": int(volts[motor]) if motor < len(volts) else "",
        "temperature": int(temps[motor]) if motor < len(temps) else "",
        "sensor_angle": "" if state["sensor_angle"][joint] is None else int(state["sensor_angle"][joint]),
        "sensor_ok": int(bool(state["sensor_ok"][joint])),
        "pid_actual_deg": _fmt_float(state["pid_actual_deg"][joint]),
        "pid_target_deg": _fmt_float(state["pid_target_deg"][joint]),
        "pid_loop1": _fmt_float(state["pid_loop1"][joint]),
        "pid_loop2_actual": _fmt_float(state["pid_loop2_actual"][joint]),
        "pid_loop2": _fmt_float(state["pid_loop2"][joint]),
        "pid_cmd_valid": int(bool(state["pid_cmd_valid"][joint])),
        "pid_cmd_pos": "" if state["pid_cmd_pos"][joint] is None else int(state["pid_cmd_pos"][joint]),
        "note": note,
    })


def run(args) -> int:
    motor = int(args.motor)
    if motor < 0 or motor >= MOTOR_COUNT:
        raise SystemExit(f"--motor must be 0..{MOTOR_COUNT - 1}")

    out_path = Path(args.out or f"fast_load_M{motor:02d}_{datetime.now().strftime('%Y%m%d_%H%M%S')}.csv")
    state = _new_state()
    rx_buf = bytearray()
    command_target = None
    hold_abs = None
    motion_start_abs = None
    motion_final_abs = None
    next_command_time = None
    command_count = 0
    direction_sign = 1 if args.direction == "M+" else -1
    move_counts = abs(int(args.total_counts))
    command_period_s = max(0.005, float(args.command_period_ms) / 1000.0)
    counts_per_period = max(1.0, abs(float(args.speed_cps)) * command_period_s)

    with serial.Serial(args.port, args.baud, timeout=0.002) as ser, out_path.open("w", newline="", encoding="utf-8-sig") as f:
        writer = csv.DictWriter(f, fieldnames=CSV_FIELDS)
        writer.writeheader()

        ser.write(build_stream_mode_cmd(SENSOR_STREAM_MODE_SIGNED_I16))
        if args.rebase_all:
            ser.write(build_stop_cmd())
            time.sleep(0.05)
            for idx in range(MOTOR_COUNT):
                ser.write(build_reset_motor_abs_cmd(idx))
                time.sleep(0.01)

        rx_buf = _wait_for_abs(ser, state, rx_buf, max(0.2, float(args.wait_abs_seconds)))
        if move_counts > 0:
            if any(v is None for v in state["servo_abs"]):
                raise SystemExit("No full ServoAbs snapshot yet; rerun after telemetry is visible.")
            hold_abs = [_clamp_abs(v) for v in state["servo_abs"]]
            motion_start_abs = int(hold_abs[motor])
            motion_final_abs = _clamp_abs(motion_start_abs + direction_sign * move_counts)
            ser.write(build_motor_pos_abs_cmd(hold_abs))
            ser.write(build_start_cmd())
            command_target = motion_start_abs
            next_command_time = time.perf_counter()

        start_time = time.perf_counter()
        last_telem_time = None
        packet_index = 0
        deadline = start_time + max(0.1, float(args.seconds))
        note = "sample"

        try:
            while time.perf_counter() < deadline:
                now = time.perf_counter()
                if move_counts > 0 and next_command_time is not None and now >= next_command_time:
                    command_count += 1
                    delta = min(move_counts, int(round(command_count * counts_per_period)))
                    command_target = _clamp_abs(motion_start_abs + direction_sign * delta)
                    targets = list(hold_abs)
                    targets[motor] = command_target
                    ser.write(build_motor_pos_abs_cmd(targets))
                    note = "command"
                    if command_target == motion_final_abs:
                        next_command_time = None
                    else:
                        next_command_time += command_period_s

                chunk = ser.read(ser.in_waiting or 1)
                if not chunk:
                    continue
                rx_buf.extend(chunk)
                packets, rx_buf = parse_frame(bytes(rx_buf))
                _update_state_from_packets(state, packets)
                for pkt_type, payload in packets:
                    if pkt_type != 0x05:
                        continue
                    telem = parse_servo_telem_packet(payload)
                    if telem is None:
                        continue
                    packet_index += 1
                    row_time = time.perf_counter()
                    elapsed_ms = (row_time - start_time) * 1000.0
                    dt_ms = None if last_telem_time is None else (row_time - last_telem_time) * 1000.0
                    last_telem_time = row_time
                    _write_telem_row(
                        writer,
                        state,
                        args,
                        telem,
                        elapsed_ms,
                        dt_ms,
                        packet_index,
                        command_target,
                        note,
                    )
                    note = "sample"
        finally:
            if args.stop_at_end:
                ser.write(build_stop_cmd())

    print(f"Wrote {out_path}")
    print("Tip: check dt_ms; the median should be close to the firmware servoTelem period.")
    return 0


def main() -> int:
    parser = argparse.ArgumentParser(description="High-rate servo load sampler using raw protocol packets.")
    parser.add_argument("-p", "--port", required=True, help="Serial port, e.g. COM19")
    parser.add_argument("--baud", type=int, default=BAUDRATE)
    parser.add_argument("--seconds", type=float, default=10.0)
    parser.add_argument("--motor", type=int, default=8, help="Motor index Mxx to record, default M08")
    parser.add_argument("--out", default="")
    parser.add_argument("--direction", choices=("M+", "M-"), default="M+")
    parser.add_argument("--total-counts", type=int, default=0, help="0 = sample only; >0 = run direct abs motion")
    parser.add_argument("--speed-cps", type=float, default=400.0)
    parser.add_argument("--command-period-ms", type=float, default=20.0)
    parser.add_argument("--wait-abs-seconds", type=float, default=2.0)
    parser.add_argument("--rebase-all", action="store_true", help="STOP, reset all motor abs counters, then sample/run")
    parser.add_argument("--stop-at-end", action="store_true", help="Send STOP before closing the serial port")
    return run(parser.parse_args())


if __name__ == "__main__":
    raise SystemExit(main())
