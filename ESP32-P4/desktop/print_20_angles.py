import argparse
import sys
import time

try:
    import serial
    import serial.tools.list_ports
except ImportError:
    print("Missing dependency: pyserial. Install with: pip install pyserial")
    raise

from protocol import BAUDRATE, PACKET_TYPE_SENSOR, parse_frame, parse_sensor_packet


DEFAULT_PORT = "COM19"
PRINT_COUNT = 20
PRINT_INTERVAL_S = 0.3
RAW_TO_DEG = 360.0 / 16384.0


def list_ports() -> None:
    ports = list(serial.tools.list_ports.comports())
    if not ports:
        print("No serial ports found.")
        return
    print("Available serial ports:")
    for port in ports:
        print(f"  {port.device}: {port.description}")


def format_angle(count: int, is_error: bool) -> str:
    if is_error:
        return "NA"
    return f"{count * RAW_TO_DEG:8.3f}"


def run(port: str, baud: int) -> int:
    print(f"Opening {port} at {baud} baud...")
    print(f"Waiting for PACKET_TYPE_SENSOR(0x01), printing J00..J{PRINT_COUNT - 1:02d} every {PRINT_INTERVAL_S:.1f}s.")

    rx_buffer = bytearray()
    packet_count = 0
    last_counts = []
    last_errors = []
    last_print = 0.0

    with serial.Serial(port, baud, timeout=0.1) as ser:
        ser.reset_input_buffer()

        while True:
            chunk = ser.read(ser.in_waiting or 1)
            if chunk:
                rx_buffer.extend(chunk)

            packets, rx_buffer = parse_frame(bytes(rx_buffer))
            for packet_type, payload in packets:
                if packet_type != PACKET_TYPE_SENSOR:
                    continue

                counts, errors = parse_sensor_packet(payload)
                if not counts:
                    continue

                last_counts = counts
                last_errors = errors
                packet_count += 1

            now = time.time()
            if not last_counts or now - last_print < PRINT_INTERVAL_S:
                continue

            last_print = now
            fields = []
            limit = min(PRINT_COUNT, len(last_counts), len(last_errors))
            for index in range(limit):
                value = format_angle(last_counts[index], last_errors[index])
                fields.append(f"J{index:02d}={value}")
            print(f"[ANGLE20] packets={packet_count:08d} " + " ".join(fields))


def main() -> int:
    parser = argparse.ArgumentParser(
        description="Read P4 0x01 sensor packets and print the first 20 joint angles every 0.3s."
    )
    parser.add_argument("--port", "-p", default=DEFAULT_PORT, help="Serial port, e.g. COM19")
    parser.add_argument("--baud", "-b", type=int, default=BAUDRATE, help="Serial baudrate")
    parser.add_argument("--list", action="store_true", help="List available serial ports and exit")
    args = parser.parse_args()

    if args.list:
        list_ports()
        return 0

    try:
        return run(args.port, args.baud)
    except KeyboardInterrupt:
        print("\nStopped.")
        return 0
    except serial.SerialException as exc:
        print(f"Serial error: {exc}", file=sys.stderr)
        print("Tip: close Arduino Serial Monitor / upper computer before running this script.", file=sys.stderr)
        return 2


if __name__ == "__main__":
    raise SystemExit(main())
