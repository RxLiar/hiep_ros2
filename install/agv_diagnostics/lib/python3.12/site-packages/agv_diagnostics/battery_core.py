"""battery_core.py - battery state, low / critical thresholds with hysteresis, BMS timeout (pure Python).

The BMS adapter (a later phase) publishes sensor_msgs/BatteryState. This monitor turns it into:
  pct (0-100 or None), source (bms | voltage_estimate | unknown), and three error conditions:
  E007 BMS silent, E301 low, E302 critical.
"""
from __future__ import annotations

import math

# Open-circuit voltage per LiFePO4 cell -> state of charge %. The curve is flat in the middle, so a voltage
# estimate is rough (and drops under load). It is only a fallback when the BMS gives no percentage.
LIFEPO4_CELL_SOC = [(2.50, 0.0), (2.90, 5.0), (3.10, 10.0), (3.20, 20.0), (3.25, 30.0), (3.27, 40.0), (3.29, 50.0),
                    (3.30, 60.0), (3.32, 70.0), (3.33, 80.0), (3.35, 90.0), (3.40, 99.0), (3.45, 100.0)]


# 4.30: NCM / NMC (pin Tabos LH, 7 cell = 25,8 V). Giá trị điển hình khi không tải, KHÔNG phải số của Tabos.
NCM_CELL_SOC = [(3.00, 0.0), (3.40, 5.0), (3.50, 10.0), (3.57, 20.0), (3.62, 30.0), (3.66, 40.0), (3.71, 50.0),
                (3.80, 60.0), (3.89, 70.0), (3.98, 80.0), (4.08, 90.0), (4.18, 100.0)]
CHEMISTRY = {"lifepo4": (3.2, LIFEPO4_CELL_SOC), "ncm": (3.68, NCM_CELL_SOC)}     # điện áp danh định mỗi cell, bảng SOC


def soc_from_voltage(pack_voltage_v: float, cells: int, chemistry: str = "lifepo4") -> float:
    v = pack_voltage_v / max(1, cells)
    table = CHEMISTRY[chemistry][1]
    if v <= table[0][0]:
        return 0.0
    if v >= table[-1][0]:
        return 100.0
    for (v0, s0), (v1, s1) in zip(table, table[1:]):
        if v0 <= v <= v1:
            return s0 + (s1 - s0) * (v - v0) / (v1 - v0)
    return 0.0


def normalize_percentage(value: float) -> float | None:
    """BatteryState.percentage is a 0..1 fraction (ROS), some drivers send 0..100. NaN / negative = unknown."""
    if value is None or isinstance(value, bool) or not isinstance(value, (int, float)) or math.isnan(value) or value < 0:
        return None
    pct = value * 100.0 if value <= 1.0 else value
    return min(100.0, pct)


class BatteryMonitor:
    def __init__(self, start: float, low_pct: float = 20.0, critical_pct: float = 10.0, hysteresis_pct: float = 2.0,
                 comm_timeout_s: float = 5.0, nominal_voltage_v: float = 25.6, chemistry: str = "lifepo4", expect_bms: bool = True):
        if critical_pct >= low_pct:
            raise ValueError("critical_pct phải nhỏ hơn low_pct")
        self.start, self.low, self.critical, self.hyst = start, low_pct, critical_pct, hysteresis_pct
        self.comm_timeout_s = comm_timeout_s
        if chemistry not in CHEMISTRY:
            raise ValueError(f"chemistry phải là một trong {sorted(CHEMISTRY)}")
        self.chemistry = chemistry
        self.expect_bms = expect_bms            # 4.30: False = xe chưa có pin truyền thông; chưa từng có số liệu thì không báo E007
        self.cells = max(1, round(nominal_voltage_v / CHEMISTRY[chemistry][0]))
        self._last_rx: float | None = None
        self.pct: float | None = None
        self.source = "unknown"
        self.voltage_v: float | None = None
        self.current_a: float | None = None
        self._low = False
        self._critical = False

    def update(self, now: float, voltage_v: float | None = None, percentage: float | None = None,
               current_a: float | None = None) -> None:
        self._last_rx = now
        self.voltage_v, self.current_a = voltage_v, current_a
        pct = normalize_percentage(percentage)
        if pct is not None:
            self.pct, self.source = pct, "bms"
        elif voltage_v is not None and voltage_v > 0:
            self.pct, self.source = soc_from_voltage(voltage_v, self.cells, self.chemistry), "voltage_estimate"
        else:
            self.pct, self.source = None, "unknown"
        if self.pct is not None:
            if self.pct <= self.critical:
                self._critical = True
            elif self.pct >= self.critical + self.hyst:
                self._critical = False
            if self.pct <= self.low:
                self._low = True
            elif self.pct >= self.low + self.hyst:
                self._low = False

    def comm_lost(self, now: float) -> bool:
        if self._last_rx is None:
            return self.expect_bms and now - self.start >= self.comm_timeout_s
        return now - self._last_rx > self.comm_timeout_s

    def conditions(self, now: float) -> dict[str, tuple[bool, str]]:
        """{code: (present, detail)} for E007 / E301 / E302."""
        lost = self.comm_lost(now)
        pct = "?" if self.pct is None else f"{self.pct:.0f}%"
        return {
            "E007": (lost, "không nhận được BatteryState" if lost else ""),
            "E301": (self._low and not self._critical and not lost, f"pin {pct}" if self._low else ""),
            "E302": (self._critical and not lost, f"pin {pct}" if self._critical else ""),
        }
