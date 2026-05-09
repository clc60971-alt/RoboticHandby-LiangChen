import struct
import threading
import time
from dataclasses import dataclass, field
from typing import Callable, Dict, List, Optional, Tuple

import numpy as np
import serial
import serial.tools.list_ports


CAN_USB_PACKET_SIZE = 76

FUNC_DATA = 0x00
FUNC_CONFIG_ID = 0x01
FUNC_CONFIG_RATE = 0x02
FUNC_CONFIG_SEND_MODE = 0x03
FUNC_RESULTANT_FORCE = 0x04
FUNC_RUNTIME_CALIBRATE = 0x05
FUNC_VERSION_QUERY = 0x07

CONFIG_CAN_ID_P2P = 0x0000FE07
CONFIG_CAN_ID_BROADCAST = 0x0000FE06

S48_PRODUCT_TYPE = 0x01
S48_COLS = 6
S48_ROWS = 8
S48_3D_BLOCKS = S48_ROWS * S48_COLS
S48_NUM_PACKETS = 3
S48_PACKET_PAYLOAD_BYTES = 64

SERIAL_BAUDRATE = 115200
SERIAL_TIMEOUT = 0.001

DEVICE_ID_MIN = 0x0001
DEVICE_ID_MAX = 0x7FFE
RESULTANT_SUBFUNC_ENABLE = 0x01


def list_s48_ports() -> List[Tuple[str, str]]:
    return [(p.device, p.description) for p in serial.tools.list_ports.comports()]


@dataclass
class S48Force3D:
    x: int = 0
    y: int = 0
    z: int = 0

    @property
    def magnitude(self) -> float:
        return float((self.x ** 2 + self.y ** 2 + self.z ** 2) ** 0.5)


@dataclass
class S48CANUSBPacket:
    frame_type: int
    channel: int
    id_type: int
    data_length: int
    can_id: int
    payload: bytes
    timestamp: int

    @classmethod
    def from_bytes(cls, raw: bytes) -> Optional["S48CANUSBPacket"]:
        if len(raw) < CAN_USB_PACKET_SIZE:
            return None
        frame_type, channel, id_type, data_length = struct.unpack("BBBB", raw[0:4])
        can_id = struct.unpack("<I", raw[4:8])[0]
        payload = bytes(raw[8:72])
        timestamp = struct.unpack("<I", raw[72:76])[0]
        return cls(frame_type, channel, id_type, data_length, can_id, payload, timestamp)


def parse_s48_can_id(can_id: int) -> Tuple[int, int, int, int]:
    """
    29-bit ID layout from the S48 docs:
    [28:26] FuncCode(3)
    [25:20] ProductType(6)
    [19:5]  DeviceID(15)
    [4:3]   Reserved(2)
    [2:0]   PacketSeq(3)
    """
    func_code = (can_id >> 26) & 0x07
    product_type = (can_id >> 20) & 0x3F
    device_id = (can_id >> 5) & 0x7FFF
    packet_seq = can_id & 0x07
    return func_code, product_type, device_id, packet_seq


def decode_s48_force_word(force_word: int) -> S48Force3D:
    x_mag = force_word & 0x3FF
    y_mag = (force_word >> 10) & 0x3FF
    z_val = (force_word >> 20) & 0x3FF
    sign_bits = (force_word >> 30) & 0x03
    x_val = -x_mag if ((sign_bits >> 1) & 0x01) else x_mag
    y_val = -y_mag if (sign_bits & 0x01) else y_mag
    return S48Force3D(x=x_val, y=y_val, z=z_val)


def build_s48_config_payload(target_device_id: int, func_code: int, parameter: bytes = b"") -> bytes:
    target = max(DEVICE_ID_MIN, min(DEVICE_ID_MAX, int(target_device_id)))
    payload = bytearray(S48_PACKET_PAYLOAD_BYTES)
    payload[0:2] = struct.pack("<H", target)
    payload[2] = func_code & 0xFF
    if parameter:
        payload[3 : 3 + min(len(parameter), S48_PACKET_PAYLOAD_BYTES - 3)] = parameter[
            : S48_PACKET_PAYLOAD_BYTES - 3
        ]
    return bytes(payload)


def build_s48_canusb_packet(channel: int, can_id: int, payload: bytes) -> bytes:
    pkt = bytearray(CAN_USB_PACKET_SIZE)
    pkt[0] = 1
    pkt[1] = int(channel) & 0xFF
    pkt[2] = 1
    pkt[3] = S48_PACKET_PAYLOAD_BYTES
    struct.pack_into("<I", pkt, 4, int(can_id) & 0x1FFFFFFF)
    pkt[8 : 8 + min(len(payload), S48_PACKET_PAYLOAD_BYTES)] = payload[:S48_PACKET_PAYLOAD_BYTES]
    return bytes(pkt)


def build_s48_device_id_command(channel: int, target_device_id: int, new_device_id: int, broadcast: bool = False) -> bytes:
    new_id = max(DEVICE_ID_MIN, min(DEVICE_ID_MAX, int(new_device_id)))
    payload = build_s48_config_payload(target_device_id, FUNC_CONFIG_ID, struct.pack("<H", new_id))
    can_id = CONFIG_CAN_ID_BROADCAST if broadcast else CONFIG_CAN_ID_P2P
    return build_s48_canusb_packet(channel, can_id, payload)


def build_s48_resultant_push_command(channel: int, enable: bool) -> bytes:
    payload = bytearray(S48_PACKET_PAYLOAD_BYTES)
    payload[0:2] = struct.pack("<H", 0x7FFF)
    payload[2] = FUNC_RESULTANT_FORCE
    payload[3] = RESULTANT_SUBFUNC_ENABLE
    payload[4] = 0x01 if enable else 0x00
    return build_s48_canusb_packet(channel, CONFIG_CAN_ID_BROADCAST, bytes(payload))


@dataclass
class S48DeviceState:
    device_id: int
    product_type: int = S48_PRODUCT_TYPE
    forces: List[S48Force3D] = field(default_factory=lambda: [S48Force3D() for _ in range(S48_3D_BLOCKS)])
    resultant: Optional[S48Force3D] = None
    frame_count: int = 0
    last_seen: float = field(default_factory=time.time)
    _pending: Dict[int, bytes] = field(default_factory=dict)

    def add_data_packet(self, packet_seq: int, payload: bytes) -> bool:
        self.last_seen = time.time()
        self._pending[int(packet_seq)] = bytes(payload[:S48_PACKET_PAYLOAD_BYTES])
        if len(self._pending) < S48_NUM_PACKETS:
            return False
        if not all(i in self._pending for i in range(S48_NUM_PACKETS)):
            return False

        decoded: List[S48Force3D] = [S48Force3D() for _ in range(S48_3D_BLOCKS)]
        for packet_id in range(S48_NUM_PACKETS):
            packet_data = self._pending[packet_id]
            for i in range(16):
                offset = i * 4
                if offset + 4 > len(packet_data):
                    continue
                force_word = struct.unpack("<I", packet_data[offset : offset + 4])[0]
                idx = packet_id * 16 + i
                if idx >= S48_3D_BLOCKS:
                    continue
                decoded[idx] = decode_s48_force_word(force_word)

        self.forces = decoded
        self.frame_count += 1
        self._pending.clear()
        return True

    def update_resultant_from_payload(self, payload: bytes) -> None:
        self.last_seen = time.time()
        if len(payload) < 4:
            return
        force_word = struct.unpack("<I", payload[:4])[0]
        self.resultant = decode_s48_force_word(force_word)

    def force_matrix(self) -> np.ndarray:
        mat = np.zeros((S48_ROWS, S48_COLS, 3), dtype=np.int16)
        for row in range(S48_ROWS):
            for col in range(S48_COLS):
                idx = row * S48_COLS + col
                force = self.forces[idx]
                mat[row, col, 0] = force.x
                mat[row, col, 1] = force.y
                mat[row, col, 2] = force.z
        return mat

    def z_map(self) -> np.ndarray:
        return self.force_matrix()[:, :, 2]


class S48SerialBridge:
    """
    Reusable S48 tactile receiver/config sender.

    This is intentionally independent from the existing hand serial protocol:
    S48 uses an ENSCAN USB-CAN bridge with fixed 76-byte frames at 115200 baud.
    """

    def __init__(self, port: str, baudrate: int = SERIAL_BAUDRATE):
        self.port = (port or "").strip()
        self.baudrate = int(baudrate)
        self.serial: Optional[serial.Serial] = None
        self.running = False
        self.devices: Dict[int, S48DeviceState] = {}
        self.callbacks: List[Callable[[S48DeviceState], None]] = []
        self._rx_thread: Optional[threading.Thread] = None
        self._tx_lock = threading.Lock()
        self._rx_buffer = bytearray()

    def connect(self) -> bool:
        if self.serial and getattr(self.serial, "is_open", False):
            return True
        try:
            self.serial = serial.Serial(self.port, self.baudrate, timeout=SERIAL_TIMEOUT)
            self.running = True
            self._rx_buffer = bytearray()
            self._rx_thread = threading.Thread(target=self._rx_loop, daemon=True)
            self._rx_thread.start()
            return True
        except Exception:
            self.serial = None
            self.running = False
            return False

    def disconnect(self) -> None:
        self.running = False
        if self.serial and self.serial.is_open:
            self.serial.close()
        self.serial = None

    def register_callback(self, callback: Callable[[S48DeviceState], None]) -> None:
        self.callbacks.append(callback)

    def write_raw(self, payload: bytes) -> None:
        if not self.serial or not self.serial.is_open:
            return
        with self._tx_lock:
            self.serial.write(payload)
            self.serial.flush()

    def enable_resultant_push(self, channel: int = 1, enable: bool = True) -> None:
        self.write_raw(build_s48_resultant_push_command(channel, enable))

    def set_device_id(
        self,
        channel: int,
        target_device_id: int,
        new_device_id: int,
        broadcast: bool = False,
    ) -> None:
        self.write_raw(build_s48_device_id_command(channel, target_device_id, new_device_id, broadcast))

    def _rx_loop(self) -> None:
        while self.running and self.serial and self.serial.is_open:
            try:
                waiting = self.serial.in_waiting
                if waiting > 0:
                    self._rx_buffer.extend(self.serial.read(waiting))
                while len(self._rx_buffer) >= CAN_USB_PACKET_SIZE:
                    raw = bytes(self._rx_buffer[:CAN_USB_PACKET_SIZE])
                    self._rx_buffer = self._rx_buffer[CAN_USB_PACKET_SIZE:]
                    packet = S48CANUSBPacket.from_bytes(raw)
                    if packet is not None:
                        self._process_packet(packet)
                time.sleep(0.001)
            except Exception:
                break

    def _process_packet(self, packet: S48CANUSBPacket) -> None:
        if packet.frame_type != 1:
            return
        if packet.can_id in (CONFIG_CAN_ID_P2P, CONFIG_CAN_ID_BROADCAST):
            return

        func_code, product_type, device_id, packet_seq = parse_s48_can_id(packet.can_id)
        state = self.devices.get(device_id)
        if state is None:
            state = S48DeviceState(device_id=device_id, product_type=product_type)
            self.devices[device_id] = state

        updated = False
        if func_code == FUNC_DATA:
            updated = state.add_data_packet(packet_seq, packet.payload)
        elif func_code == FUNC_RESULTANT_FORCE:
            state.update_resultant_from_payload(packet.payload)
            updated = True

        if updated:
            for callback in self.callbacks:
                try:
                    callback(state)
                except Exception:
                    pass

