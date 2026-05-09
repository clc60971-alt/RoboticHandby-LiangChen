import argparse
import sys
import time
from typing import Dict, List, Optional

try:
    from comm_layer import LowerComputerComm, list_ports
    from protocol import (
        DISCONNECT_SENTINEL,
        ENCODER_COUNT,
        MOTOR_COUNT,
        MOTOR_ABS_CMD_MAX,
        MOTOR_ABS_CMD_MIN,
        parse_frame,
        parse_sensor_packet,
    )
except ModuleNotFoundError as exc:
    missing = exc.name or str(exc)
    print(f"Missing Python dependency: {missing}")
    print("Run: python -m pip install pyserial")
    raise


DEFAULT_PORT = None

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

JOINT_TO_MOTORS: Dict[int, List[int]] = {}
for _motor, _joint in enumerate(MOTOR_TO_JOINT):
    JOINT_TO_MOTORS.setdefault(_joint, []).append(_motor)


def _load_mag(raw_load: int) -> int:
    return int(raw_load) & 0x03FF


def _load_dir(raw_load: int) -> str:
    return "+" if (int(raw_load) & 0x0400) else "-"


def _clamp_abs(value: int) -> int:
    return max(MOTOR_ABS_CMD_MIN, min(MOTOR_ABS_CMD_MAX, int(value)))


def _validate_joint(joint: int) -> int:
    joint = int(joint)
    if joint < 0 or joint >= ENCODER_COUNT:
        raise ValueError(f"joint must be 0..{ENCODER_COUNT - 1}")
    return joint


def _validate_motor(motor: int) -> int:
    motor = int(motor)
    if motor < 0 or motor >= MOTOR_COUNT:
        raise ValueError(f"motor must be 0..{MOTOR_COUNT - 1}")
    return motor


def _resolve_port(port: Optional[str]) -> str:
    if port:
        return str(port).strip()
    ports = list_ports()
    if not ports:
        raise RuntimeError("No serial port found. Use --port COMx after connecting the P4.")
    if len(ports) == 1:
        return ports[0][0]
    available = ", ".join(p for p, _desc in ports)
    raise RuntimeError(f"Multiple serial ports found: {available}. Please specify --port COMx.")


def _latest_model(comm: LowerComputerComm, timeout_s: float = 3.0):
    deadline = time.time() + timeout_s
    last = None
    while time.time() < deadline:
        try:
            model = comm.rx_queue.get(timeout=0.1)
            last = model
            if getattr(model, "has_servo_angle_data", False) and getattr(model, "has_sensor_data", False):
                return model
        except Exception:
            pass
    return last


def _fmt_motor(model, idx: int) -> str:
    abs_now = model.servo_angles[idx] if idx < len(model.servo_angles) else 0
    raw_now = model.servo_raw_positions[idx] if idx < len(model.servo_raw_positions) else 0
    online = model.servo_online[idx] if idx < len(model.servo_online) else False
    raw_online = model.servo_raw_online[idx] if idx < len(model.servo_raw_online) else False
    telem_online = model.servo_telem_online[idx] if idx < len(model.servo_telem_online) else False
    speed = model.servo_speed[idx] if idx < len(model.servo_speed) else 0
    load = model.servo_load[idx] if idx < len(model.servo_load) else 0
    volt = model.servo_voltage[idx] if idx < len(model.servo_voltage) else 0
    temp = model.servo_temperature[idx] if idx < len(model.servo_temperature) else 0
    overload = model.servo_overload_fault[idx] if idx < len(model.servo_overload_fault) else False
    bus, sid = MOTOR_TO_BUS_SERVO[idx]
    joint = MOTOR_TO_JOINT[idx]
    return (
        f"M{idx:02d}(J{joint:02d},bus{bus}/ID{sid:02d}): "
        f"abs={abs_now:7d} raw={raw_now:5d} online={int(online)} rawOnline={int(raw_online)} "
        f"telem={int(telem_online)} speed={speed:5d} loadRaw={load:5d} "
        f"load={_load_mag(load):4d}{_load_dir(load)} V={volt:3d} T={temp:3d} overload={int(overload)}"
    )


def _fmt_joint(model, joint: int) -> str:
    actual = model.angles[joint] if joint < len(model.angles) else 0.0
    sensor_ok = False
    if joint < len(model.encoders):
        sensor_ok = not bool(model.encoders[joint].error)
    dbg_valid = model.joint_debug_valid[joint] if joint < len(model.joint_debug_valid) else False
    target = model.joint_debug_target_deg[joint] if joint < len(model.joint_debug_target_deg) else 0.0
    dbg_actual = model.joint_debug_actual_deg[joint] if joint < len(model.joint_debug_actual_deg) else 0.0
    loop1 = model.joint_debug_loop1_output[joint] if joint < len(model.joint_debug_loop1_output) else 0.0
    loop2_actual = model.joint_debug_loop2_actual[joint] if joint < len(model.joint_debug_loop2_actual) else 0.0
    loop2 = model.joint_debug_loop2_output[joint] if joint < len(model.joint_debug_loop2_output) else 0.0
    cmd_valid = model.joint_debug_cmd_valid[joint] if joint < len(model.joint_debug_cmd_valid) else False
    cmd_pos = model.joint_debug_cmd_target_pos[joint] if joint < len(model.joint_debug_cmd_target_pos) else 0
    release_fault = (
        model.joint_reverse_release_fault[joint]
        if joint < len(model.joint_reverse_release_fault)
        else False
    )
    motor_bits = []
    for motor in JOINT_TO_MOTORS.get(joint, []):
        abs_now = model.servo_angles[motor] if motor < len(model.servo_angles) else 0
        online = model.servo_online[motor] if motor < len(model.servo_online) else False
        motor_bits.append(f"M{motor:02d}={abs_now}/{int(online)}")
    motors = " ".join(motor_bits) if motor_bits else "-"
    return (
        f"J{joint:02d}: angle={actual:8.3f} sensorOk={int(sensor_ok)} "
        f"dbgValid={int(dbg_valid)} dbgActual={dbg_actual:8.3f} target={target:8.3f} "
        f"loop1={loop1:8.3f} loop2Actual={loop2_actual:8.1f} loop2={loop2:8.3f} "
        f"cmdValid={int(cmd_valid)} cmdPos={cmd_pos:6d} releaseFault={int(release_fault)} motors[{motors}]"
    )


def print_snapshot(model, joint: Optional[int] = None, motor: Optional[int] = None, all_motors: bool = False) -> None:
    packet_status = (
        f"packets: sensor={int(bool(getattr(model, 'has_sensor_data', False)))} "
        f"servoAbs={int(bool(getattr(model, 'has_servo_angle_data', False)))} "
        f"servoRaw={int(bool(getattr(model, 'has_servo_raw_data', False)))}"
    )
    if not (
        getattr(model, "has_sensor_data", False)
        or getattr(model, "has_servo_angle_data", False)
        or getattr(model, "has_servo_raw_data", False)
    ):
        packet_status += "  WARNING: only heartbeat/fault packets or no useful telemetry; values below are defaults."
    print(packet_status)
    if motor is not None:
        print(_fmt_motor(model, motor))
        mapped_joint = MOTOR_TO_JOINT[motor]
        print(_fmt_joint(model, mapped_joint))
    elif joint is not None:
        print(_fmt_joint(model, joint))
        for motor_idx in JOINT_TO_MOTORS.get(joint, []):
            print("  " + _fmt_motor(model, motor_idx))
    else:
        for joint_idx in range(ENCODER_COUNT):
            print(_fmt_joint(model, joint_idx))
        if all_motors:
            print("Motors:")
            for motor_idx in range(MOTOR_COUNT):
                print("  " + _fmt_motor(model, motor_idx))
    print("-" * 120)


def _build_safe_targets(model, joint: int, target_deg: float):
    if not getattr(model, "has_sensor_data", False):
        raise RuntimeError("No joint angle packet yet; refuse to start joint feedback without angle feedback.")
    targets = [0.0] * ENCODER_COUNT
    for i in range(ENCODER_COUNT):
        if i < len(model.angles):
            targets[i] = float(model.angles[i])
    targets[joint] = float(target_deg)
    return targets


def cmd_get(args) -> int:
    joint = _validate_joint(args.joint) if args.joint is not None else None
    motor = _validate_motor(args.motor) if args.motor is not None else None
    comm = LowerComputerComm(_resolve_port(args.port), args.baud)
    try:
        end_at = None if args.seconds <= 0 else time.time() + args.seconds
        while True:
            model = _latest_model(comm, timeout_s=2.0)
            if not model:
                print("No telemetry yet.")
            else:
                print_snapshot(model, joint=joint, motor=motor, all_motors=args.all_motors)
            if end_at is not None and time.time() >= end_at:
                break
            time.sleep(max(0.05, args.interval))
    finally:
        comm.disconnect()
    return 0


def cmd_set(args) -> int:
    joint = _validate_joint(args.joint)
    comm = LowerComputerComm(_resolve_port(args.port), args.baud)
    try:
        model = _latest_model(comm, timeout_s=args.wait)
        if not model:
            raise RuntimeError("No telemetry received from lower controller.")

        current = float(model.angles[joint]) if joint < len(model.angles) else 0.0
        target = float(args.target_deg) if args.target_deg is not None else current + float(args.delta_deg)

        targets = _build_safe_targets(model, joint, target)
        print("Before set:")
        print_snapshot(model, joint=joint)
        print(f"Send J{joint:02d} target={target:.3f} deg (current={current:.3f}, delta={target - current:.3f})")

        # Cache safe joint targets first. START comes after, so the solver does
        # not run one cycle with stale zero targets.
        comm.send_command(("angle_live", targets))
        time.sleep(0.1)
        comm.send_command("start")
        print(f"START sent. J{joint:02d} joint feedback is now enabled.")

        if args.monitor > 0:
            end_at = time.time() + args.monitor
            while time.time() < end_at:
                model = _latest_model(comm, timeout_s=1.0)
                if model:
                    print_snapshot(model, joint=joint)
                time.sleep(max(0.05, args.interval))
    finally:
        comm.disconnect()
    return 0


def cmd_stop(args) -> int:
    comm = LowerComputerComm(_resolve_port(args.port), args.baud)
    try:
        comm.send_command("stop")
        time.sleep(0.1)
        print("STOP sent.")
    finally:
        comm.disconnect()
    return 0


def cmd_move(args) -> int:
    motor = _validate_motor(args.motor)
    total_counts = abs(int(args.counts))
    speed_cps = abs(float(args.speed_cps))
    period_ms = abs(float(args.period_ms))
    if total_counts <= 0:
        raise ValueError("--counts must be non-zero")
    if speed_cps <= 0.0:
        raise ValueError("--speed-cps must be greater than 0")
    if period_ms <= 0.0:
        raise ValueError("--period-ms must be greater than 0")

    direction = 1 if int(args.counts) > 0 else -1
    comm = LowerComputerComm(_resolve_port(args.port), args.baud)
    try:
        model = _latest_model(comm, timeout_s=args.wait)
        if not model:
            raise RuntimeError("No telemetry received from lower controller.")
        if len(model.servo_angles) != MOTOR_COUNT:
            raise RuntimeError("No complete ServoAbs packet yet.")
        if not model.servo_online[motor]:
            raise RuntimeError(f"M{motor:02d} is not online.")

        hold_abs = [_clamp_abs(v) for v in model.servo_angles]
        start_abs = int(model.servo_angles[motor])
        final_abs = _clamp_abs(start_abs + direction * total_counts)
        move_counts = abs(final_abs - start_abs)
        if move_counts == 0:
            raise RuntimeError("Target is already at command limit; try the opposite direction.")

        print("Before move:")
        print_snapshot(model, motor=motor)
        print(
            f"Move M{motor:02d}: start={start_abs}, target={final_abs}, "
            f"delta={final_abs - start_abs}, speed={speed_cps:g} counts/s, period={period_ms:g} ms"
        )

        comm.send_command(("motor_pos_abs", hold_abs))
        time.sleep(0.1)
        comm.send_command("start")
        time.sleep(0.1)

        counts_per_tick = speed_cps * period_ms / 1000.0
        sent_counts = 0.0
        seq = 0
        last_print = 0.0
        while sent_counts < move_counts:
            sent_counts = min(move_counts, sent_counts + counts_per_tick)
            command_counts = int(round(sent_counts))
            target_abs = _clamp_abs(start_abs + direction * command_counts)
            hold_abs[motor] = target_abs
            comm.send_command(("motor_pos_abs", hold_abs))
            seq += 1

            now = time.time()
            if args.monitor and (now - last_print >= args.print_interval or sent_counts >= move_counts):
                last_print = now
                latest = _latest_model(comm, timeout_s=0.2)
                if latest:
                    print_snapshot(latest, motor=motor)
                else:
                    print(f"seq={seq} target={target_abs}")
            time.sleep(period_ms / 1000.0)

        time.sleep(0.2)
        final_model = _latest_model(comm, timeout_s=1.0)
        if final_model:
            actual_abs = final_model.servo_angles[motor] if motor < len(final_model.servo_angles) else 0
            print(f"Move done: M{motor:02d} target={final_abs}, actual={actual_abs}")
            print_snapshot(final_model, motor=motor)
        else:
            print(f"Move done: M{motor:02d} target={final_abs}, actual=unknown")
    finally:
        comm.disconnect()
    return 0


def cmd_ports(_args) -> int:
    for port, desc in list_ports():
        print(f"{port}\t{desc}")
    return 0


def cmd_sniff(args) -> int:
    try:
        import serial
    except ModuleNotFoundError:
        print("Missing Python dependency: serial")
        print("Run: python -m pip install pyserial")
        return 1

    port = _resolve_port(args.port)
    counts: Dict[int, int] = {}
    buf = bytearray()
    deadline = time.time() + max(0.5, float(args.seconds))
    with serial.Serial(port, args.baud, timeout=0.05) as ser:
        while time.time() < deadline:
            chunk = ser.read(ser.in_waiting or 1)
            if not chunk:
                continue
            packets, buf = parse_frame(bytes(buf) + bytes(chunk))
            for pkt_type, _payload in packets:
                counts[pkt_type] = counts.get(pkt_type, 0) + 1

    names = {
        0x01: "sensor",
        0x03: "servoAbs",
        0x04: "jointDebug",
        0x05: "servoTelem",
        0x07: "overloadFault",
        0x08: "releaseFault",
        0x09: "servoRaw",
    }
    if not counts:
        print("No protocol packets decoded.")
        return 0
    for pkt_type in sorted(counts):
        print(f"0x{pkt_type:02X} {names.get(pkt_type, 'unknown')}: {counts[pkt_type]}")
    return 0


def cmd_sensorraw(args) -> int:
    try:
        import serial
    except ModuleNotFoundError:
        print("Missing Python dependency: serial")
        print("Run: python -m pip install pyserial")
        return 1

    port = _resolve_port(args.port)
    buf = bytearray()
    latest_payload = None
    sensor_count = 0
    deadline = time.time() + max(0.5, float(args.seconds))

    with serial.Serial(port, args.baud, timeout=0.05) as ser:
        while time.time() < deadline:
            chunk = ser.read(ser.in_waiting or 1)
            if not chunk:
                continue
            packets, buf = parse_frame(bytes(buf) + bytes(chunk))
            for pkt_type, payload in packets:
                if pkt_type == 0x01:
                    sensor_count += 1
                    latest_payload = payload

    if latest_payload is None:
        print("No 0x01 sensor packet decoded.")
        print("If Arduino Serial Monitor is open, close it first; only one program should use the COM port.")
        return 0

    angles, errors = parse_sensor_packet(latest_payload)
    valid_count = sum(1 for err in errors if not err)
    print(
        f"sensor packets={sensor_count}, latest payload bytes={len(latest_payload)}, "
        f"valid={valid_count}/{ENCODER_COUNT}, error={ENCODER_COUNT - valid_count}/{ENCODER_COUNT}"
    )
    print("Jxx  raw_hex  signed  parsed_angle  ok  note")

    for i in range(ENCODER_COUNT):
        off = i * 2
        if off + 1 >= len(latest_payload):
            print(f"J{i:02d}  <missing>")
            continue
        raw_u16 = (latest_payload[off] << 8) | latest_payload[off + 1]
        signed = raw_u16 - 0x10000 if raw_u16 & 0x8000 else raw_u16
        is_error = raw_u16 == DISCONNECT_SENTINEL or (i < len(errors) and errors[i])
        parsed = angles[i] if i < len(angles) else 0
        note = "DISCONNECT_SENTINEL" if raw_u16 == DISCONNECT_SENTINEL else ""
        print(f"J{i:02d}  0x{raw_u16:04X}  {signed:6d}  {parsed:12d}  {int(not is_error)}  {note}")

    if valid_count == 0:
        print("Result: all channels are invalid in the upstream sensor packet.")
        print("This points to lower firmware marking CAN/magnetic encoder data invalid, or no valid CAN encoder input.")
    elif valid_count < ENCODER_COUNT:
        print("Result: only part of the encoder channels are valid. Check the listed invalid joints first.")
    else:
        print("Result: sensor packet is valid; if UI still shows 0, focus on desktop parsing/display path.")
    return 0


def _with_counts_sign(args, sign: int):
    args.counts = abs(int(args.counts)) * (1 if sign >= 0 else -1)
    return args


def build_parser() -> argparse.ArgumentParser:
    parser = argparse.ArgumentParser(
        description="Joint feedback CLI: get joint/motor data, set joint targets, or move one motor by counts."
    )
    parser.add_argument("--port", "-p", default=DEFAULT_PORT, help="Serial port, e.g. COM19. Auto-selects when only one port exists.")
    parser.add_argument("--baud", type=int, default=921600, help="Serial baudrate")

    sub = parser.add_subparsers(dest="command", required=True)

    get_p = sub.add_parser("get", help="Print joint and motor telemetry.")
    get_p.add_argument("--joint", type=int, default=None, help="Only print one joint, e.g. --joint 16")
    get_p.add_argument("--motor", type=int, default=None, help="Only print one motor, e.g. --motor 16")
    get_p.add_argument("--all-motors", action="store_true", help="When printing all joints, also print all detailed motor rows")
    get_p.add_argument("--interval", type=float, default=0.3, help="Print interval in seconds")
    get_p.add_argument("--seconds", type=float, default=0.0, help="Run duration; 0 means forever")
    get_p.set_defaults(func=cmd_get)

    set_p = sub.add_parser("set", help="Start joint negative-feedback control for one joint.")
    set_p.add_argument("--joint", type=int, default=16, help="Joint index 0..20; default J16")
    set_p.add_argument("--target-deg", type=float, default=None, help="Absolute target angle in deg")
    set_p.add_argument("--delta-deg", type=float, default=0.0, help="Offset from current joint angle")
    set_p.add_argument("--wait", type=float, default=3.0, help="Telemetry wait timeout before starting")
    set_p.add_argument("--monitor", type=float, default=5.0, help="Monitor seconds after START")
    set_p.add_argument("--interval", type=float, default=0.3, help="Monitor print interval")
    set_p.set_defaults(func=cmd_set)

    stop_p = sub.add_parser("stop", help="Send STOP.")
    stop_p.set_defaults(func=cmd_stop)

    move_p = sub.add_parser("move", help="Move one motor by a relative pulse count in direct-motor mode.")
    move_p.add_argument("--motor", type=int, required=True, help="Motor index 0..21")
    move_p.add_argument("--counts", type=int, required=True, help="Relative pulse count. Positive=M+, negative=M-")
    move_p.add_argument("--speed-cps", type=float, default=80.0, help="Command speed in counts/s")
    move_p.add_argument("--period-ms", type=float, default=50.0, help="Command update period in ms")
    move_p.add_argument("--wait", type=float, default=3.0, help="Telemetry wait timeout before moving")
    move_p.add_argument("--monitor", action="store_true", help="Print snapshots during motion")
    move_p.add_argument("--print-interval", type=float, default=0.3, help="Monitor print interval in seconds")
    move_p.set_defaults(func=cmd_move)

    mplus_p = sub.add_parser("mplus", help="Shortcut: move selected motor in positive direction.")
    mplus_p.add_argument("--motor", type=int, required=True, help="Motor index 0..21")
    mplus_p.add_argument("--counts", type=int, required=True, help="Positive pulse count")
    mplus_p.add_argument("--speed-cps", type=float, default=80.0, help="Command speed in counts/s")
    mplus_p.add_argument("--period-ms", type=float, default=50.0, help="Command update period in ms")
    mplus_p.add_argument("--wait", type=float, default=3.0, help="Telemetry wait timeout before moving")
    mplus_p.add_argument("--monitor", action="store_true", help="Print snapshots during motion")
    mplus_p.add_argument("--print-interval", type=float, default=0.3, help="Monitor print interval in seconds")
    mplus_p.set_defaults(func=lambda a: cmd_move(_with_counts_sign(a, 1)))

    mminus_p = sub.add_parser("mminus", help="Shortcut: move selected motor in negative direction.")
    mminus_p.add_argument("--motor", type=int, required=True, help="Motor index 0..21")
    mminus_p.add_argument("--counts", type=int, required=True, help="Positive pulse count; command sends negative movement")
    mminus_p.add_argument("--speed-cps", type=float, default=80.0, help="Command speed in counts/s")
    mminus_p.add_argument("--period-ms", type=float, default=50.0, help="Command update period in ms")
    mminus_p.add_argument("--wait", type=float, default=3.0, help="Telemetry wait timeout before moving")
    mminus_p.add_argument("--monitor", action="store_true", help="Print snapshots during motion")
    mminus_p.add_argument("--print-interval", type=float, default=0.3, help="Monitor print interval in seconds")
    mminus_p.set_defaults(func=lambda a: cmd_move(_with_counts_sign(a, -1)))

    ports_p = sub.add_parser("ports", help="List serial ports.")
    ports_p.set_defaults(func=cmd_ports)

    sniff_p = sub.add_parser("sniff", help="Count raw upstream packet types for diagnostics.")
    sniff_p.add_argument("--seconds", type=float, default=3.0, help="Sniff duration")
    sniff_p.set_defaults(func=cmd_sniff)

    sensorraw_p = sub.add_parser("sensorraw", help="Print latest raw 0x01 sensor packet values for all 21 joints.")
    sensorraw_p.add_argument("--seconds", type=float, default=3.0, help="Capture duration")
    sensorraw_p.set_defaults(func=cmd_sensorraw)

    return parser


def main() -> int:
    parser = build_parser()
    args = parser.parse_args()
    try:
        return int(args.func(args))
    except KeyboardInterrupt:
        print("\nInterrupted.")
        return 130
    except Exception as exc:
        print(f"ERROR: {exc}", file=sys.stderr)
        return 1


if __name__ == "__main__":
    raise SystemExit(main())
