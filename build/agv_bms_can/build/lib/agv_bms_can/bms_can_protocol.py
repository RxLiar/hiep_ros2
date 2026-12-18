"""Giải mã khung CAN BMS (pure Python, không phụ thuộc ROS).

Hỗ trợ sẵn 3 profile phổ biến cho xe AGV/AMR pin 24V/48V LiFePO4:
  - daly_can    : Daly Smart BMS CAN (Extended ID 0x18900140 / 0x18904001, 250 kbps)
  - jbd_can     : JBD / Xiaoxiang BMS CAN (Standard ID 0x100, 0x101, 250/500 kbps)
  - generic_can : Khung CAN công nghiệp chuẩn (Standard ID cấu hình được: V/I/SOC/Temp/Fault)
"""
from __future__ import annotations
from dataclasses import dataclass
import struct
from typing import Optional


@dataclass
class BmsReading:
    voltage_v: Optional[float] = None
    current_a: Optional[float] = None       # Dương = đang sạc, Âm = đang xả (hoặc đổi dấu qua current_sign)
    soc_pct: Optional[float] = None         # 0..100 %
    temperature_c: Optional[float] = None
    charging: bool = False
    fault_bits: int = 0
    cell_min_v: Optional[float] = None
    cell_max_v: Optional[float] = None


class BmsCanDecoder:
    def __init__(self, profile: str = "daly_can", current_sign: float = 1.0,
                 generic_status_id: int = 0x100, generic_temp_id: int = 0x101):
        self.profile = profile.lower().strip()
        self.current_sign = float(current_sign)
        self.generic_status_id = int(generic_status_id)
        self.generic_temp_id = int(generic_temp_id)
        self.reading = BmsReading()

    def build_poll_frames(self) -> list[tuple[int, bytes, bool]]:
        """Trả về danh sách (arbitration_id, data, is_extended_id) cần gửi định kỳ nếu BMS kiểu Request/Response."""
        if self.profile == "daly_can":
            return [
                (0x18900140, bytes(8), True),  # SOC, Total Voltage, Current
                (0x18910140, bytes(8), True),  # Min/Max Cell Voltage
                (0x18920140, bytes(8), True),  # Min/Max Temperature
                (0x18980140, bytes(8), True),  # Fault flags
            ]
        return []

    def decode(self, arb_id: int, data: bytes) -> bool:
        if len(data) < 8:
            return False
        if self.profile == "daly_can":
            return self._decode_daly(arb_id, data)
        if self.profile == "jbd_can":
            return self._decode_jbd(arb_id, data)
        if self.profile == "generic_can":
            return self._decode_generic(arb_id, data)
        return False

    def _decode_daly(self, arb_id: int, data: bytes) -> bool:
        # Daly response ID: 0x18<CMD>4001
        if arb_id == 0x18904001:
            cum_v, _gather_v, raw_i, raw_soc = struct.unpack(">HHHH", data[:8])
            self.reading.voltage_v = round(cum_v * 0.1, 2)
            # Daly offset 30000 -> (raw - 30000) * 0.1 A (dương: sạc, âm: xả)
            cur = (raw_i - 30000) * 0.1 * self.current_sign
            self.reading.current_a = round(cur, 2)
            self.reading.soc_pct = max(0.0, min(100.0, round(raw_soc * 0.1, 1)))
            self.reading.charging = cur > 0.3
            return True
        if arb_id == 0x18914001:
            max_mv, _max_idx, min_mv, _min_idx = struct.unpack(">HBHB", data[:6])
            self.reading.cell_max_v = round(max_mv / 1000.0, 3)
            self.reading.cell_min_v = round(min_mv / 1000.0, 3)
            return True
        if arb_id == 0x18924001:
            max_t = data[0] - 40
            self.reading.temperature_c = float(max_t)
            return True
        if arb_id == 0x18984001:
            self.reading.fault_bits = int.from_bytes(data[:8], "big")
            return True
        return False

    def _decode_jbd(self, arb_id: int, data: bytes) -> bool:
        if arb_id == 0x100:
            raw_v, raw_i, _rem_cap = struct.unpack(">HhH", data[:6])
            self.reading.voltage_v = round(raw_v * 0.01, 2)
            cur = raw_i * 0.01 * self.current_sign
            self.reading.current_a = round(cur, 2)
            self.reading.charging = cur > 0.3
            return True
        if arb_id == 0x101:
            _full_cap, _cycles, raw_soc = struct.unpack(">HHH", data[:6])
            self.reading.soc_pct = max(0.0, min(100.0, float(raw_soc)))
            return True
        if arb_id == 0x105:
            t1 = struct.unpack(">H", data[:2])[0]
            self.reading.temperature_c = round((t1 - 2731) * 0.1, 1)
            return True
        return False

    def _decode_generic(self, arb_id: int, data: bytes) -> bool:
        # Frame status: uint16 voltage (0.01V), int16 current (0.01A), uint16 soc (0.1%), uint16 fault
        if arb_id == self.generic_status_id:
            raw_v, raw_i, raw_soc, fault = struct.unpack("<HhHH", data[:8])
            self.reading.voltage_v = round(raw_v * 0.01, 2)
            cur = raw_i * 0.01 * self.current_sign
            self.reading.current_a = round(cur, 2)
            self.reading.soc_pct = max(0.0, min(100.0, round(raw_soc * 0.1, 1)))
            self.reading.fault_bits = int(fault)
            self.reading.charging = cur > 0.3
            return True
        if arb_id == self.generic_temp_id:
            t_raw = struct.unpack("<h", data[:2])[0]
            self.reading.temperature_c = round(t_raw * 0.1, 1)
            return True
        return False
