"""4.30.0 — giao thức pin Tabos LH (model có "COM"): mã hoá / giải mã CAN và RS232 / RS485. Python thuần, không ROS.

Nguồn: tài liệu "Communication Protocol" của Tabos (BMU thế hệ 1, 2025.07.18 và thế hệ 2, 2026.04.03).
CAN    : 2.0A 11 bit, 500 kbps cố định, ID 0x460 + số công tắc xoay; hỏi và trả lời dùng CHUNG một ID; số nhiều byte: byte thấp trước.
Serial : 19200 8N1, khung AF FA | ADDR | LEN | CMD | 60 | dữ liệu | CHK | AF A0; số nhiều byte: byte cao trước.
"""
from __future__ import annotations

import struct
import time
from dataclasses import dataclass, field

CAN_BASE_ID = 0x460
CAN_BITRATE = 500000
SERIAL_BAUD = 19200
MIN_PERIOD_S = 0.5                      # tài liệu: hỏi cách nhau ít nhất 500 ms

# Thanh ghi trạng thái (bit -> khoá)
STATUS_BITS = ("over_voltage", "under_voltage", "charge_over_current", "discharge_over_current",
               "over_temperature", "under_temperature", "bmu_error", "fan_error")


def status_flags(bits: int | None) -> list[str]:
    return [] if not bits else [k for i, k in enumerate(STATUS_BITS) if bits >> i & 1]


@dataclass
class TabosReading:
    voltage_v: float | None = None
    current_a: float | None = None        # dương = sạc, âm = xả
    status: int | None = None
    time_to_full_min: int | None = None
    time_to_empty_min: int | None = None
    soc_pct: int | None = None
    soh_pct: int | None = None
    remaining_ah: float | None = None
    remaining_wh: float | None = None
    temperature_c: float | None = None
    cycles: int | None = None             # chỉ BMU thế hệ 2
    part_number: str = ""
    cells: int | None = None
    fw_version: int | None = None
    t: dict = field(default_factory=dict)   # nhóm -> thời điểm nhận (đồng hồ đơn điệu)

    def main_age(self, now: float) -> float | None:
        """Tuổi của điện áp / dòng và SOC, lấy số cũ hơn. None = chưa đủ."""
        if "vi" not in self.t or "soc" not in self.t:
            return None
        return now - min(self.t["vi"], self.t["soc"])


def _u16_na(v: int) -> int | None:
    return None if v == 0xFFFF else v


# ───────────────────────────────────────── CAN ─────────────────────────────────────────
class CanCodec:
    def __init__(self, address: int = 0):
        if not 0 <= address <= 15:
            raise ValueError("địa chỉ pin phải từ 0 tới 15 (công tắc xoay 0–F)")
        self.can_id, self.head = CAN_BASE_ID + address, 0x60 + address
        self._pn: dict[int, bytes] = {}

    def request_status(self) -> bytes:
        return bytes((self.head, 0x00)) + bytes(6)          # pin trả 3 khung, số 1..3

    def request_cycles(self) -> bytes:
        return bytes((self.head, 0x40)) + bytes(6)

    def request_info(self) -> bytes:
        self._pn.clear()
        return bytes((0x80, 0x00)) + bytes(6)

    def decode(self, can_id: int, d: bytes, r: TabosReading, now: float) -> str | None:
        """Tên nhóm dữ liệu vừa cập nhật; None = không phải khung trả lời hợp lệ."""
        if can_id != self.can_id or len(d) != 8:
            return None
        if d[0] == self.head and d[1] == 1:
            v, i, st = struct.unpack_from("<HhH", d, 2)
            r.voltage_v, r.current_a, r.status = v / 100, i / 100, st
            r.t["vi"] = now
            return "vi"
        if d[0] == self.head and d[1] == 2:
            ttf, tte = struct.unpack_from("<HH", d, 2)
            if d[6] > 100 or d[7] > 100:
                return None
            r.time_to_full_min, r.time_to_empty_min, r.soc_pct, r.soh_pct = _u16_na(ttf), _u16_na(tte), d[6], d[7]
            r.t["soc"] = now
            return "soc"
        if d[0] == self.head and d[1] == 3:
            rc, ae, t = struct.unpack_from("<HHh", d, 2)
            r.remaining_ah, r.remaining_wh, r.temperature_c = rc / 100, ae / 10, t / 10
            r.t["cap"] = now
            return "cap"
        if d[0] == self.head and d[1] == 4:
            r.cycles = _u16_na(struct.unpack_from("<H", d, 2)[0])
            r.t["cycles"] = now
            return "cycles"
        if d[0] == 0x88 and d[1] in (1, 2):
            # Tài liệu thế hệ 1 ghi cả hai khung đều số 1 -> khung số 1 thứ hai được hiểu là khung 2.
            part = 2 if d[1] == 2 or 1 in self._pn else 1
            self._pn[part] = d[2:8]
            if len(self._pn) == 2:
                r.part_number = _ascii(self._pn[1] + self._pn[2][:4])
                r.cells, r.fw_version = self._pn[2][4], self._pn[2][5]
                r.t["info"] = now
            return "info"
        return None


def _ascii(b: bytes) -> str:
    s = "".join(chr(c) for c in b if 32 <= c < 127).strip()
    return "" if "NO=DATA" in s else s                          # 5.4.1: pin thật chưa lưu mã hàng trả về "==NO=DATA="


# ──────────────────────────────────────── Serial ───────────────────────────────────────
HEAD, TAIL = b"\xAF\xFA", b"\xAF\xA0"
CMD_STATUS, CMD_STATUS_REPLY, CMD_ERROR, CMD_INFO, CMD_INFO_REPLY = 0x01, 0x03, 0x1F, 0xDA, 0xDB
# Thứ tự dữ liệu trong khung trả lời = thứ tự bit của Kind1 rồi Kind2, mỗi mục 2 byte. Tối đa 20 byte nên phải chia hai lần hỏi.
KIND1 = ("voltage", "current", "soc", "status", "ttf", "tte", "temperature")
KIND2 = ("soh", "rc", "ae", "cycles")
ASK_MAIN, ASK_CAPACITY = (0x7F, 0x00), (0x00, 0x07)
ASK_CYCLES = (0x00, 0x08)                # hỏi riêng: BMU thế hệ 1 không có


def items_of(kind: tuple[int, int]) -> list[str]:
    return [n for i, n in enumerate(KIND1) if kind[0] >> i & 1] + [n for i, n in enumerate(KIND2) if kind[1] >> i & 1]


class SerialCodec:
    def __init__(self, address: int = 0):
        if not 0 <= address <= 15:
            raise ValueError("địa chỉ pin phải từ 0 tới 15 (công tắc xoay 0–F)")
        self.addr = 0x60 + address

    def build(self, cmd: int, data: bytes) -> bytes:
        body = bytes((self.addr, len(data) + 3, cmd, 0x60)) + data
        return HEAD + body + bytes((sum(body) & 0xFF,)) + TAIL

    def request(self, kind: tuple[int, int]) -> bytes:
        return self.build(CMD_STATUS, bytes(kind))

    def request_info(self) -> bytes:
        return self.build(CMD_INFO, b"\x00\x00")

    def decode_status(self, data: bytes, kind: tuple[int, int], r: TabosReading, now: float) -> bool:
        items = items_of(kind)
        if len(data) != 2 * len(items):
            return False
        v = {n: struct.unpack_from(">H", data, 2 * i)[0] for i, n in enumerate(items)}
        signed = lambda x: x - 0x10000 if x & 0x8000 else x
        if v.get("soc", 0) > 100 or v.get("soh", 0) > 100:
            return False
        if "voltage" in v: r.voltage_v = v["voltage"] / 100; r.t["vi"] = now
        if "current" in v: r.current_a = signed(v["current"]) / 100
        if "soc" in v: r.soc_pct = v["soc"]; r.t["soc"] = now
        if "status" in v: r.status = v["status"]
        if "ttf" in v: r.time_to_full_min = _u16_na(v["ttf"])
        if "tte" in v: r.time_to_empty_min = _u16_na(v["tte"])
        if "temperature" in v: r.temperature_c = signed(v["temperature"]) / 10; r.t["cap"] = now
        if "soh" in v: r.soh_pct = v["soh"]
        if "rc" in v: r.remaining_ah = v["rc"] / 100
        if "ae" in v: r.remaining_wh = v["ae"] / 10
        if "cycles" in v: r.cycles = _u16_na(v["cycles"]); r.t["cycles"] = now
        return True

    @staticmethod
    def decode_info(data: bytes, r: TabosReading, now: float) -> None:
        """10 ký tự mã hàng, số cell, phiên bản (đã đối chiếu với khung của pin thật 25/12/2026)."""
        r.part_number = _ascii(data[:10])
        if len(data) >= 12:
            r.cells, r.fw_version = data[10], data[11]
        r.t["info"] = now


class SerialParser:
    """Tách khung từ luồng byte. Dữ liệu có thể chứa AF A0 nên dựa vào LEN, không tìm đuôi."""

    def __init__(self, address: int = 0):
        self.addr, self.buf, self.bad = 0x60 + address, bytearray(), 0
        self.last_bad = b""

    def feed(self, chunk: bytes) -> list[tuple[int, bytes]]:
        self.buf += chunk
        out = []
        while True:
            i = self.buf.find(HEAD)
            if i < 0:
                del self.buf[:max(0, len(self.buf) - 1)]
                return out
            del self.buf[:i]
            if len(self.buf) < 4:
                return out
            n = self.buf[3]                                   # CMD .. CHK
            if not 3 <= n <= 40:
                self._reject(2)
                continue
            total = 4 + n + 2
            if len(self.buf) < total:
                return out
            f = bytes(self.buf[:total])
            if f[-2:] != TAIL or f[-3] != sum(f[2:-3]) & 0xFF:
                self.last_bad = f
                self._reject(2)
                continue
            del self.buf[:total]
            if f[2] == self.addr and (f[5] == 0x60 or f[4] == CMD_INFO_REPLY):   # 5.4.1: pin thật để 00 ở khung mã hàng
                out.append((f[4], f[6:-3]))

    def _reject(self, n: int):
        self.bad += 1
        del self.buf[:n]


# ───────────────────────────────────── suy ra trạng thái ───────────────────────────────
class ChargeDetector:
    """Đang sạc = dòng dương liên tục. Hãm tái sinh cũng cho dòng dương nhưng chỉ vài giây."""

    def __init__(self, on_a: float = 0.5, off_a: float = 0.1, on_s: float = 3.0, off_s: float = 3.0):
        self.on_a, self.off_a, self.on_s, self.off_s = on_a, off_a, on_s, off_s
        self.charging, self._since = False, None

    def update(self, current_a: float | None, now: float) -> bool:
        if current_a is None:
            self.charging, self._since = False, None
            return False
        want = current_a >= self.on_a if not self.charging else current_a < self.off_a
        if not want:
            self._since = None
        elif self._since is None:
            self._since = now
        elif now - self._since >= (self.off_s if self.charging else self.on_s):
            self.charging, self._since = not self.charging, None
        return self.charging


def sanity(r: TabosReading) -> list[str]:
    """Kiểm tra số đọc có hợp lý với pin 25 V (7 cell NCM) hay không; dùng cho công cụ kiểm tra."""
    out = []
    n = r.cells if r.cells in (7, 14) else (14 if (r.voltage_v or 0) > 35 else 7)
    if r.voltage_v is not None and not 2.5 * n <= r.voltage_v <= 4.25 * n:
        out.append(f"điện áp {r.voltage_v:.2f} V ngoài khoảng {2.5 * n:.1f}–{4.25 * n:.1f} V của pin {n} cell")
    if r.current_a is not None and abs(r.current_a) > 300:
        out.append(f"dòng {r.current_a:.1f} A quá lớn")
    if r.temperature_c is not None and not -30 <= r.temperature_c <= 80:
        out.append(f"nhiệt độ {r.temperature_c:.1f} °C vô lý")
    if r.remaining_ah and r.remaining_wh and r.voltage_v and not 0.6 < r.remaining_wh / (r.remaining_ah * r.voltage_v) < 1.4:
        out.append(f"Wh ({r.remaining_wh:.0f}) không khớp Ah × V ({r.remaining_ah * r.voltage_v:.0f})")
    return out
