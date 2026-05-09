import argparse
import time

from s48_tactile import S48_COLS, S48_ROWS, S48SerialBridge, list_s48_ports


def _render_device(state) -> str:
    lines = []
    lines.append(f"Device 0x{state.device_id:04X}  frame={state.frame_count}")
    if state.resultant is not None:
        r = state.resultant
        lines.append(f"Resultant: X={r.x:+4d}  Y={r.y:+4d}  Z={r.z:4d}")
    else:
        lines.append("Resultant: -")
    lines.append("-" * 62)

    mat = state.force_matrix()
    for row in range(S48_ROWS - 1, -1, -1):
        cells = []
        for col in range(S48_COLS):
            fx, fy, fz = mat[row, col]
            cells.append(f"({fx:+4d},{fy:+4d},{fz:4d})")
        lines.append(f"R{row}: " + " ".join(cells))
    return "\n".join(lines)


def main():
    parser = argparse.ArgumentParser(description="S48 tactile terminal monitor")
    parser.add_argument("--port", "-p", default="", help="Serial port, e.g. COM19")
    parser.add_argument("--enable-resultant", action="store_true", help="Enable resultant-force push after connect")
    args = parser.parse_args()

    port = args.port.strip()
    if not port:
        ports = list_s48_ports()
        if not ports:
            print("No serial ports found.")
            return
        port = ports[0][0]
        print(f"Auto selected port: {port}")

    bridge = S48SerialBridge(port)
    if not bridge.connect():
        print(f"Failed to connect to {port}")
        return

    if args.enable_resultant:
        bridge.enable_resultant_push(channel=1, enable=True)

    print(f"Connected to {port}. Press Ctrl+C to exit.\n")
    try:
        last_seen_frame = {}
        while True:
            printed = False
            for device_id, state in sorted(bridge.devices.items()):
                if last_seen_frame.get(device_id) == state.frame_count:
                    continue
                last_seen_frame[device_id] = state.frame_count
                print("\033[2J\033[H", end="")
                print(_render_device(state))
                printed = True
            if not printed:
                time.sleep(0.05)
    except KeyboardInterrupt:
        pass
    finally:
        bridge.disconnect()


if __name__ == "__main__":
    main()
