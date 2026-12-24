"""ASCII + CRC-8 protocol (v0.6.0) for the Mega2560 PLC I/O controller (IOTPLC-A02).

Every line in both directions carries a trailing CRC-8/SMBUS (poly 0x07, init 0x00)
checksum formatted as ``*XX`` (two uppercase hex digits):

    <PAYLOAD>*<CRC8_HEX>\n

Host -> PLC (RS485 Master)
--------------------------
POLL,<seq>*XX
HB,<seq>*XX
DISCOVER,<seq>*XX
CV,<seq>,<id>,<R|S|X>,<speed_pct>,<duration_ms>*XX
LED,<seq>,<mask>*XX
AUX,<seq>,<mask>*XX
STOPALL,<seq>*XX
FORK,<seq>,<U|D|S>,<speed_pct>*XX

PLC -> Host (RS485 Slave)
-------------------------
ID,AGV_PLC_MEGA2560,<fw_version>*XX
ACK,<seq>,<cmd>,<detail>*XX
NACK,<seq>,<cmd>,<reason>*XX
COMM,<ONLINE|OFFLINE>,<uptime_ms>*XX
PSTAT,<seq>,<uptime_ms>,<sensor_mask>,<bumper_mask>,<emg>,<start>,<stop>,
      <cargo_mask>,<running_mask>,<fault_mask>,<led_mask>,<m1>,<m2>,<m3>,<m4>*XX
FSTAT,<seq>,<height_counts>,<top>,<bottom>,<moving>,<fault>*XX
LSTAT,<uptime_ms>,<online>,<heartbeat_age_ms>,<last_seq>,<rx_count>,<nack_count>[,<crc_err_count>]*XX
"""

from dataclasses import dataclass
from typing import Optional


PLC_DEVICE_ID = "AGV_PLC_MEGA2560"
PROTOCOL_VERSION = "0.6.0"

MODE_IDLE = 0
MODE_RECEIVE = 1
MODE_SEND = 2
MODE_FAULT = 3

_MODE_NAMES = {
    MODE_IDLE: "idle",
    MODE_RECEIVE: "receive",
    MODE_SEND: "send",
    MODE_FAULT: "fault",
}


def crc8(data: bytes) -> int:
    """CRC-8/SMBUS (poly=0x07, init=0x00, no reflect, xorout=0x00)."""
    crc = 0x00
    for byte in data:
        crc ^= byte
        for _ in range(8):
            if crc & 0x80:
                crc = ((crc << 1) ^ 0x07) & 0xFF
            else:
                crc = (crc << 1) & 0xFF
    return crc


def append_crc(payload: str) -> bytes:
    """Append ``*XX\n`` CRC-8 trailer to an ASCII payload."""
    raw = payload.encode("ascii")
    return f"{payload}*{crc8(raw):02X}\n".encode("ascii")


def strip_and_verify_crc(line: str, require_crc: bool = True) -> tuple[Optional[str], bool]:
    """Strip and validate ``*XX`` CRC-8 suffix.

    Returns ``(payload, crc_ok)``.
    If ``require_crc`` is True and the checksum is missing or invalid, returns ``(None, False)``.
    If ``require_crc`` is False and no ``*`` is present (legacy v0.5.0), returns ``(text, True)``.
    """
    text = line.strip()
    if not text:
        return None, False

    star_idx = text.rfind("*")
    if star_idx < 0:
        if require_crc:
            return None, False
        return text, True

    payload = text[:star_idx]
    hex_part = text[star_idx + 1:]
    if len(hex_part) != 2:
        return None, False
    try:
        received = int(hex_part, 16)
    except ValueError:
        return None, False

    try:
        expected = crc8(payload.encode("ascii"))
    except UnicodeEncodeError:
        return None, False

    if received != expected:
        return None, False
    return payload, True


@dataclass(frozen=True)
class PlcStatus:
    sequence: int
    uptime_ms: int
    sensor_mask: int
    bumper_mask: int
    emergency_stop: bool
    start_button: bool
    stop_button: bool
    cargo_mask: int
    running_mask: int
    fault_mask: int
    led_mask: int
    modes: tuple[int, int, int, int]

    def sensor(self, sensor_id: int) -> bool:
        if not 1 <= sensor_id <= 8:
            raise ValueError("sensor_id must be 1..8")
        return bool(self.sensor_mask & (1 << (sensor_id - 1)))

    def bumper(self, side: str) -> bool:
        side = side.lower().strip()
        if side == "left":
            return bool(self.bumper_mask & 0x01)
        if side == "right":
            return bool(self.bumper_mask & 0x02)
        raise ValueError("side must be 'left' or 'right'")

    def cargo(self, conveyor_id: int) -> bool:
        if not 1 <= conveyor_id <= 4:
            raise ValueError("conveyor_id must be 1..4")
        return bool(self.cargo_mask & (1 << (conveyor_id - 1)))

    def running(self, conveyor_id: int) -> bool:
        if not 1 <= conveyor_id <= 4:
            raise ValueError("conveyor_id must be 1..4")
        return bool(self.running_mask & (1 << (conveyor_id - 1)))

    def fault(self, conveyor_id: int) -> bool:
        if not 1 <= conveyor_id <= 4:
            raise ValueError("conveyor_id must be 1..4")
        return bool(self.fault_mask & (1 << (conveyor_id - 1)))

    def mode_name(self, conveyor_id: int) -> str:
        if not 1 <= conveyor_id <= 4:
            raise ValueError("conveyor_id must be 1..4")
        return _MODE_NAMES.get(self.modes[conveyor_id - 1], "unknown")


@dataclass(frozen=True)
class PlcAck:
    ok: bool
    sequence: int
    command: str
    detail: str


@dataclass(frozen=True)
class PlcLinkStatus:
    uptime_ms: int
    online: bool
    heartbeat_age_ms: int
    last_seq: int
    rx_count: int
    nack_count: int
    crc_error_count: int = 0


# ---------------------------------------------------------------------------
# Encoders (Host -> PLC)
# ---------------------------------------------------------------------------
def encode_poll(sequence: int) -> bytes:
    return append_crc(f"POLL,{int(sequence)}")


def encode_heartbeat(sequence: int) -> bytes:
    return append_crc(f"HB,{int(sequence)}")


def encode_discover(sequence: int) -> bytes:
    return append_crc(f"DISCOVER,{int(sequence)}")


def encode_conveyor_command(
    sequence: int,
    conveyor_id: int,
    mode: str,
    speed_percent: int,
    duration_seconds: float,
) -> bytes:
    if not 1 <= conveyor_id <= 4:
        raise ValueError("conveyor_id must be 1..4")

    mode_key = mode.lower().strip()
    mode_code = {
        "receive": "R",
        "send": "S",
        "stop": "X",
    }.get(mode_key)
    if mode_code is None:
        raise ValueError("mode must be receive, send, or stop")

    speed = max(0, min(100, int(speed_percent)))
    duration_ms = max(0, int(round(float(duration_seconds) * 1000.0)))
    if mode_code == "X":
        speed = 0
        duration_ms = 0

    return append_crc(f"CV,{int(sequence)},{conveyor_id},{mode_code},{speed},{duration_ms}")


def encode_light_command(sequence: int, mask: int) -> bytes:
    return append_crc(f"LED,{int(sequence)},{int(mask) & 0x0F}")


def encode_aux_command(sequence: int, mask: int) -> bytes:
    return append_crc(f"AUX,{int(sequence)},{int(mask) & 0x0F}")


def encode_horn_command(sequence: int, duration_ms: int) -> bytes:
    """HORN,<seq>,<ms>*XX (fw >= 0.7.0). Firmware tự tắt còi, tối đa 5000 ms; 0 = tắt ngay."""
    return append_crc(f"HORN,{int(sequence)},{max(0, min(5000, int(duration_ms)))}")


def encode_stop_all(sequence: int) -> bytes:
    return append_crc(f"STOPALL,{int(sequence)}")


def encode_fork_command(sequence: int, direction: str, speed_percent: int) -> bytes:
    """FORK,<seq>,<U|D|S>,<0..100>*XX. Firmware stops fork after ~0.4 s without refresh."""
    d = direction.upper()[:1]
    if d not in ("U", "D", "S"):
        raise ValueError("direction must be U, D or S")
    return append_crc(f"FORK,{int(sequence)},{d},{max(0, min(100, int(speed_percent)))}")


# ---------------------------------------------------------------------------
# Parsers (PLC -> Host)
# ---------------------------------------------------------------------------
def parse_device_identity(line: str, require_crc: bool = True) -> Optional[tuple[str, str]]:
    payload, ok = strip_and_verify_crc(line, require_crc=require_crc)
    if not ok or payload is None:
        return None
    fields = payload.split(",")
    if len(fields) != 3 or fields[0] != "ID":
        return None
    return fields[1], fields[2]


def parse_ack(line: str, require_crc: bool = True) -> Optional[PlcAck]:
    payload, ok = strip_and_verify_crc(line, require_crc=require_crc)
    if not ok or payload is None:
        return None
    fields = payload.split(",")
    if len(fields) != 4 or fields[0] not in ("ACK", "NACK"):
        return None
    try:
        seq = int(fields[1])
    except ValueError:
        return None
    return PlcAck(
        ok=(fields[0] == "ACK"),
        sequence=seq,
        command=fields[2],
        detail=fields[3],
    )


@dataclass(frozen=True)
class PlcRawIo:
    x_mask: int          # bit n = Xn có tín hiệu
    y_mask: int          # bit n = Yn đang bật
    charge_contact: bool
    relay_fault: bool
    horn: bool


def parse_raw_io(line: str, require_crc: bool = True) -> Optional[PlcRawIo]:
    """XSTAT,<seq>,<x hex>,<y hex>,<flags>*XX (fw >= 0.7.0)."""
    payload, ok = strip_and_verify_crc(line, require_crc=require_crc)
    fields = payload.split(",") if ok and payload else []
    if len(fields) != 5 or fields[0] != "XSTAT":
        return None
    try:
        x, y, flags = int(fields[2], 16), int(fields[3], 16), int(fields[4])
    except ValueError:
        return None
    return PlcRawIo(x & 0xFFFFFF, y & 0xFFFFF, bool(flags & 1), bool(flags & 2), bool(flags & 4))


def parse_link_status(line: str, require_crc: bool = True) -> Optional[PlcLinkStatus]:
    payload, ok = strip_and_verify_crc(line, require_crc=require_crc)
    if not ok or payload is None:
        return None
    fields = payload.split(",")
    if fields[0] != "LSTAT" or len(fields) not in (7, 8):
        return None
    try:
        vals = [int(v) for v in fields[1:]]
    except ValueError:
        return None
    return PlcLinkStatus(
        uptime_ms=vals[0],
        online=bool(vals[1]),
        heartbeat_age_ms=vals[2],
        last_seq=vals[3],
        rx_count=vals[4],
        nack_count=vals[5],
        crc_error_count=vals[6] if len(vals) >= 7 else 0,
    )


def parse_comm_event(line: str, require_crc: bool = True) -> Optional[tuple[str, int]]:
    payload, ok = strip_and_verify_crc(line, require_crc=require_crc)
    if not ok or payload is None:
        return None
    fields = payload.split(",")
    if len(fields) != 3 or fields[0] != "COMM":
        return None
    try:
        return fields[1], int(fields[2])
    except ValueError:
        return None


def parse_plc_status(line: str, require_crc: bool = True) -> Optional[PlcStatus]:
    payload, ok = strip_and_verify_crc(line, require_crc=require_crc)
    if not ok or payload is None:
        return None
    fields = payload.split(",")
    if len(fields) != 16 or fields[0] != "PSTAT":
        return None

    try:
        values = [int(value) for value in fields[1:]]
    except ValueError:
        return None

    return PlcStatus(
        sequence=values[0],
        uptime_ms=values[1],
        sensor_mask=values[2] & 0xFF,
        bumper_mask=values[3] & 0x03,
        emergency_stop=bool(values[4]),
        start_button=bool(values[5]),
        stop_button=bool(values[6]),
        cargo_mask=values[7] & 0x0F,
        running_mask=values[8] & 0x0F,
        fault_mask=values[9] & 0x0F,
        led_mask=values[10] & 0x0F,
        modes=(values[11], values[12], values[13], values[14]),
    )


def parse_fork_status(line: str, require_crc: bool = True) -> Optional[dict]:
    """FSTAT,<seq>,<height_counts>,<top>,<bottom>,<moving>,<fault>*XX -> dict or None."""
    payload, ok = strip_and_verify_crc(line, require_crc=require_crc)
    if not ok or payload is None:
        return None
    parts = payload.split(",")
    if len(parts) != 7 or parts[0] != "FSTAT":
        return None
    try:
        return {
            "sequence": int(parts[1]),
            "height_counts": int(parts[2]),
            "top": parts[3] == "1",
            "bottom": parts[4] == "1",
            "moving": parts[5] == "1",
            "fault": int(parts[6]),
        }
    except ValueError:
        return None
