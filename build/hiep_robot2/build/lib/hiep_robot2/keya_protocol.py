"""KEYA KYDAS serial protocol helpers.

Implemented from the KYDAS4850-1E V1.8 serial command documentation:
  * Fixed 12-byte binary frames.
  * Control frame starts with 0xE0.
  * Query frame/response starts with 0xED.
  * Unsolicited heartbeat starts with 0xEE.
  * Speed setpoint range -10000..+10000 corresponds to
    -rated_speed_rpm..+rated_speed_rpm.

4.33: added the RS485 frames of the KYDAS-S2A manual V2.3 (KYDAS4402A). They are NOT the RS232 frames:
  RS232  control  E0 EN 00 00  A(int32) B(int32)          query  ED Q  + 10 x 00      reply  ED Q  data(10)
  RS485  control  E0 ID EN     A(int32) B(int32)  SUM     query  ED ID Q + 8 x 00 SUM reply  ED ID Q data(8) SUM
  SUM = low byte of the sum of the first 11 bytes.  ``Codec`` hides the difference.

This module intentionally contains no ROS code.
"""

from __future__ import annotations

from dataclasses import dataclass
import struct

FRAME_LEN = 12
CONTROL_START = 0xE0
QUERY_START = 0xED
HEARTBEAT_START = 0xEE

QUERY_CONTROL_STATUS = 0x00
QUERY_SPEED = 0x02
QUERY_CURRENT = 0x03
QUERY_VOLTAGE = 0x05
QUERY_TEMPERATURE = 0x06
QUERY_FAULT = 0x07
QUERY_ENCODER = 0x08
QUERY_VERSION = 0x09


@dataclass(frozen=True)
class KeyaEncoder:
    motor1_count: int
    motor2_count: int


@dataclass(frozen=True)
class KeyaSpeed:
    motor1_rpm: int
    motor2_rpm: int


@dataclass(frozen=True)
class KeyaFault:
    motor1_code: int
    motor2_code: int


def _clamp_command(value: int) -> int:
    return max(-10000, min(10000, int(value)))


def build_speed_frame(motor1_command: int, motor2_command: int, enable_mask: int = 0x03) -> bytes:
    """Build the documented 12-byte E0 control frame.

    enable_mask:
      0x00 = disable both
      0x01 = enable motor 1
      0x02 = enable motor 2
      0x03 = enable both
    """
    if enable_mask not in (0x00, 0x01, 0x02, 0x03):
        raise ValueError("enable_mask must be 0x00..0x03")

    m1 = _clamp_command(motor1_command)
    m2 = _clamp_command(motor2_command)
    return bytes((CONTROL_START, enable_mask, 0x00, 0x00)) + struct.pack(">ii", m1, m2)


def build_disable_frame() -> bytes:
    return build_speed_frame(0, 0, enable_mask=0x00)


def build_query_frame(query_code: int) -> bytes:
    if not 0 <= int(query_code) <= 0xFF:
        raise ValueError("query_code must fit in one byte")
    return bytes((QUERY_START, int(query_code))) + bytes(10)


def speed_rpm_to_command(rpm: float, rated_speed_rpm: float) -> int:
    if rated_speed_rpm <= 0.0:
        raise ValueError("rated_speed_rpm must be > 0")
    return _clamp_command(round((float(rpm) / float(rated_speed_rpm)) * 10000.0))


def command_to_speed_rpm(command: int, rated_speed_rpm: float) -> float:
    return (_clamp_command(command) / 10000.0) * float(rated_speed_rpm)


def parse_encoder_response(frame: bytes) -> KeyaEncoder:
    _validate_query_response(frame, QUERY_ENCODER)
    m1, m2 = struct.unpack(">ii", frame[2:10])
    return KeyaEncoder(m1, m2)


def parse_speed_response(frame: bytes) -> KeyaSpeed:
    _validate_query_response(frame, QUERY_SPEED)
    m1, m2 = struct.unpack(">hh", frame[2:6])
    return KeyaSpeed(m1, m2)


@dataclass(frozen=True)
class KeyaCurrent:
    motor1_raw: int
    motor2_raw: int


def parse_current_response(frame: bytes) -> KeyaCurrent:
    _validate_query_response(frame, QUERY_CURRENT)
    m1, m2 = struct.unpack('>hh', frame[2:6])
    return KeyaCurrent(m1, m2)


def parse_fault_response(frame: bytes) -> KeyaFault:
    _validate_query_response(frame, QUERY_FAULT)
    # Manual examples encode each motor fault in two bytes.
    m1, m2 = struct.unpack(">HH", frame[2:6])
    return KeyaFault(m1, m2)


def parse_voltage_response(frame: bytes) -> int:
    _validate_query_response(frame, QUERY_VOLTAGE)
    return int(frame[2])


def parse_temperature_response(frame: bytes) -> int:
    _validate_query_response(frame, QUERY_TEMPERATURE)
    # Manual example: ED 06 00 22 ... => 0x22 = 34 C.
    return int(frame[3])


def _validate_query_response(frame: bytes, expected_code: int) -> None:
    if len(frame) != FRAME_LEN:
        raise ValueError(f"KEYA frame must be {FRAME_LEN} bytes")
    if frame[0] != QUERY_START:
        raise ValueError("not a KEYA query response")
    if frame[1] != expected_code:
        raise ValueError(f"unexpected query response code 0x{frame[1]:02X}")


# ---------------------------------------------------------------- 4.33: KYDAS-S2A V2.3
# Fault word: bit 0 = 1 flash ... bit 15 = 16 flashes (manual, chapter 10)
FAULT_NAMES = ("disabled", "overvoltage", "hardware overcurrent", "EEPROM", "undervoltage", "brake", "software overcurrent",
               "control mode", "phase loss", "mixed mode", "driver temperature", "Hall / encoder", "current sensor",
               "motor temperature", "CAN lost", "serial lost")
DISABLED_BIT = 0x0001              # normal state of a motor that is not enabled: not a fault
COMM_BITS = 0xC000                 # nobody was talking to the driver: clears by itself once commands arrive


def real_faults(code: int) -> int:
    return int(code) & 0xFFFF & ~DISABLED_BIT


def fault_text(code: int) -> str:
    return ", ".join(FAULT_NAMES[i] for i in range(16) if real_faults(code) >> i & 1)


def checksum(data: bytes) -> int:
    return sum(data) & 0xFF


@dataclass(frozen=True)
class Reply:
    code: int                      # query code, or -1 for the RS232 heartbeat (EE)
    data: bytes                    # payload, at least 8 bytes


class Codec:
    """Frame builder and stream parser for one driver on RS232 or RS485."""

    def __init__(self, transport: str = "rs485", node_id: int = 1) -> None:
        if transport not in ("rs232", "rs485"):
            raise ValueError("transport must be 'rs232' or 'rs485'")
        if not 1 <= int(node_id) <= 0x7F:
            raise ValueError("node id must be 1..127")
        self.rs485, self.node_id = transport == "rs485", int(node_id)
        self._buf = bytearray()
        self.echo_seen = False     # the USB adapter returns what we send
        self.bad = 0               # bytes / frames thrown away (noise, wrong checksum)

    def _sum(self, body: bytes) -> bytes:
        return body + bytes((checksum(body),))

    def speed(self, motor1_command: int, motor2_command: int, enable_mask: int = 0x03) -> bytes:
        f = build_speed_frame(motor1_command, motor2_command, enable_mask)
        return self._sum(bytes((CONTROL_START, self.node_id, enable_mask)) + f[4:]) if self.rs485 else f

    def disable(self) -> bytes:
        return self.speed(0, 0, 0x00)

    def query(self, code: int) -> bytes:
        return self._sum(bytes((QUERY_START, self.node_id, int(code))) + bytes(8)) if self.rs485 else build_query_frame(code)

    def reset(self) -> None:
        self._buf.clear()

    def feed(self, chunk: bytes) -> list[Reply]:
        """Bytes in, complete replies out. An echoed query looks like an all-zero answer: see the node option."""
        self._buf += chunk
        out: list[Reply] = []
        b = self._buf
        while b:
            if b[0] not in (QUERY_START, HEARTBEAT_START) or (self.rs485 and b[0] == HEARTBEAT_START):
                if b[0] == CONTROL_START and len(b) >= FRAME_LEN and self.rs485 and checksum(b[:11]) == b[11]:
                    del b[:FRAME_LEN]
                    self.echo_seen = True
                    continue
                if b[0] == CONTROL_START and self.rs485 and len(b) < FRAME_LEN:
                    break
                del b[0]; self.bad += 1
                continue
            if len(b) < FRAME_LEN:
                break
            f = bytes(b[:FRAME_LEN])
            if self.rs485:
                if f[1] != self.node_id or f[2] > QUERY_VERSION or checksum(f[:11]) != f[11]:
                    del b[0]; self.bad += 1    # not a frame start: look at the next byte
                    continue
                del b[:FRAME_LEN]
                out.append(Reply(f[2], f[3:11]))
            else:
                if f[0] == QUERY_START and f[1] > QUERY_VERSION:
                    del b[0]; self.bad += 1
                    continue
                del b[:FRAME_LEN]
                out.append(Reply(-1, f[1:]) if f[0] == HEARTBEAT_START else Reply(f[1], f[2:]))
        return out


def is_zero(r: Reply) -> bool:
    return not any(r.data)


def decode_encoder(r: Reply) -> tuple[int, int]:
    return struct.unpack(">ii", r.data[:8])


def decode_pair(r: Reply) -> tuple[int, int]:
    """Speed (rpm) or current (A), signed 16 bit each."""
    return struct.unpack(">hh", r.data[:4])


def decode_fault(r: Reply) -> tuple[int, int]:
    return struct.unpack(">HH", r.data[:4])


def decode_heartbeat_fault(r: Reply) -> int:
    """RS232 heartbeat: EE angle1(2) fault1(2) temp volt angle2(2) ... - only motor 1 has a fault word there."""
    return struct.unpack(">H", r.data[2:4])[0]


def decode_temperature(r: Reply, rs485: bool) -> tuple[int, int | None, int | None]:
    """(driver, motor A, motor B) in degC. A motor without a sensor reads about -28 or 0 -> None."""
    drv = struct.unpack(">h", r.data[:2])[0]
    a, b = struct.unpack(">hh", r.data[2:6]) if rs485 else struct.unpack(">bb", r.data[2:4])
    ok = lambda t: t if 0 < t < 200 else None  # noqa: E731
    return drv, ok(a), ok(b)


def max_wheel_speed_mps(rated_motor_rpm: float, gear_ratio: float, wheel_radius_m: float) -> float:
    """Wheel speed at 100 % command (10000)."""
    return rated_motor_rpm / gear_ratio / 60.0 * 2.0 * 3.141592653589793 * wheel_radius_m
