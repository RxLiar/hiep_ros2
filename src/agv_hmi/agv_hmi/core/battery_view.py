"""4.30.0 — dữ liệu cho màn hình pin: gộp /agv/battery (mức pin chung của hệ thống) và /agv/bms/state (chi tiết BMU).
Không phụ thuộc Qt / ROS."""
from __future__ import annotations

import math
import time
from dataclasses import dataclass

from agv_hmi.ui.i18n import T

STALE_S = 6.0
LOW_PCT = 15

BMS_FIELDS = ("online", "transport", "detail", "age_s", "rx_count", "tx_count", "error_count", "voltage_v", "current_a",
              "temperature_c", "soc_pct", "soh_pct", "remaining_ah", "remaining_wh", "time_to_full_min", "time_to_empty_min",
              "cycles", "charging", "status_bits", "part_number", "cells", "fw_version")
CHARGING = 1                                    # sensor_msgs/BatteryState.POWER_SUPPLY_STATUS_CHARGING


def bms_from_msg(m) -> dict:
    return {f: getattr(m, f) for f in BMS_FIELDS}


def battery_from_msg(m) -> dict:
    num = lambda v: None if v is None or math.isnan(float(v)) else float(v)  # noqa: E731
    p = num(m.percentage)
    return {"pct": None if p is None or p < 0 else min(100, int(round(p * 100))), "voltage_v": num(m.voltage),
            "current_a": num(m.current), "charging": int(m.power_supply_status) == CHARGING}


def status_items(bits: int) -> list[tuple[str, str, str]]:
    """[(khoá, câu hiển thị, mức)] cho các bit trạng thái đang bật."""
    table = (("over_voltage", T("Điện áp pin quá cao"), "error"), ("under_voltage", T("Điện áp pin quá thấp"), "error"),
             ("charge_over_current", T("Dòng sạc quá lớn"), "error"), ("discharge_over_current", T("Dòng xả quá lớn"), "error"),
             ("over_temperature", T("Pin quá nóng"), "critical"), ("under_temperature", T("Pin quá lạnh"), "warn"),
             ("bmu_error", T("Mạch quản lý pin (BMU) báo lỗi"), "critical"), ("fan_error", T("Quạt pin bị lỗi"), "warn"))
    return [row for i, row in enumerate(table) if bits >> i & 1]


ALL_STATUS = ("over_voltage", "under_voltage", "charge_over_current", "discharge_over_current", "over_temperature",
              "under_temperature", "bmu_error", "fan_error")


def duration_text(minutes) -> str:
    if minutes is None or minutes < 0:
        return "—"
    h, m = divmod(int(minutes), 60)
    return T("{} giờ {} phút", h, m) if h else T("{} phút", m)


@dataclass
class BatteryView:
    bat: dict | None = None
    t_bat: float = 0.0
    bms: dict | None = None
    t_bms: float = 0.0
    own: bool = False                           # 5.4.1: node đọc pin do HMI tự mở
    seen: bool = False                          # đã từng có số liệu pin
    program: str = ""                           # battery_proc.problem

    def feed_battery(self, d: dict, now: float | None = None):
        self.seen = True
        self.bat, self.t_bat = d, time.monotonic() if now is None else now

    def feed_bms(self, d: dict, now: float | None = None):
        self.seen = self.seen or d["online"]
        self.bms, self.t_bms = d, time.monotonic() if now is None else now

    def _fresh(self, t: float, now: float | None) -> bool:
        return (time.monotonic() if now is None else now) - t <= STALE_S

    def live(self, now=None) -> dict | None:
        """Mức pin còn mới, hoặc None. /agv/battery trước; không có battery_monitor thì lấy thẳng từ BMU (5.4.1)."""
        if self.bat is not None and self._fresh(self.t_bat, now):
            return self.bat
        m = self.bms_live(now)
        return None if m is None else {"pct": m["soc_pct"] if m["soc_pct"] >= 0 else None, "voltage_v": m["voltage_v"],
                                       "current_a": m["current_a"], "charging": m["charging"]}

    def bms_live(self, now=None) -> dict | None:
        return self.bms if self.bms is not None and self._fresh(self.t_bms, now) and self.bms["online"] else None

    def lost(self, now=None) -> bool:
        """Đã từng có node pin hoặc số liệu pin mà nay không còn. Node do HMI tự mở mà chưa từng thấy pin thì không tính."""
        if self.own and not self.seen:
            return False
        return (self.bat is not None or self.bms is not None) and self.live(now) is None

    def headline(self, now=None) -> tuple[str, str]:
        """(câu trạng thái, mức)"""
        b, m = self.live(now), self.bms_live(now)
        if b is None:
            return (T("Mất dữ liệu pin"), "bad") if self.lost(now) else (T("Chưa nhận được dữ liệu pin"), "off")
        if b["charging"]:
            t = m["time_to_full_min"] if m else -1
            return (T("Đang sạc, đầy sau khoảng {}", duration_text(t)) if t >= 0 else T("Đang sạc")), "ok"
        t = m["time_to_empty_min"] if m else -1
        level = "off" if b["pct"] is None else "bad" if b["pct"] < LOW_PCT else "warn" if b["pct"] < 25 else "ok"
        return (T("Đang dùng pin, còn khoảng {}", duration_text(t)) if t >= 0 else T("Đang dùng pin")), level

    def hints(self, now=None) -> list[str]:
        """Lời khuyên cho kỹ sư."""
        out = []
        m = self.bms_live(now)
        if m is None:
            if self.bms is not None and self._fresh(self.t_bms, now) and self.bms["detail"]:
                out.append(T("Lý do: {}", self.bms["detail"]))
            elif self.bms is not None:
                out.append(T("Node đọc pin đã dừng"))
            elif self.program == "missing":
                out.append(T("Chưa cài chương trình đọc pin (agv_bms_can)"))
            return out
        if m["charging"] and m["current_a"] < 2.0 and 0 <= m["soc_pct"] < 90:
            out.append(T("Dòng sạc chỉ còn {:.1f} A khi pin mới {}%: kiểm tra điện áp bộ sạc (pin này cần khoảng 29 V)",
                         m["current_a"], m["soc_pct"]))
        if m["cells"] > 0 and m["cells"] != 7:
            out.append(T("Pin báo {} cell, khác loại 25 V (7 cell)", m["cells"]))
        return out
