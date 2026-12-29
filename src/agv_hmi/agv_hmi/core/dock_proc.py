"""dock_proc.py (5.5.0) — HMI tự mở chương trình vào giá (agv_docking/conveyor_dock_node) khi chưa ai mở.

Khác chương trình đọc pin: chỉ mở khi CẦN (đang mở màn hình cài đặt điểm nhận hàng, hoặc lộ trình đang chạy có điểm như vậy),
vì nó xử lý hai lidar liên tục. Có bản khác đang chạy (robot_edge_bringup) thì nhường.
"""
from __future__ import annotations

import os

from agv_hmi.core.battery_proc import BatteryProgram


def params_file() -> str:
    try:
        from ament_index_python.packages import get_package_share_directory
        p = os.path.join(get_package_share_directory("agv_docking"), "config", "conveyor_dock.yaml")
    except Exception:
        return ""
    return p if os.path.exists(p) else ""


class DockProgram(BatteryProgram):
    MODULE, CHILD = "agv_docking.conveyor_dock_node", "AGV_DOCK_CHILD"

    def __init__(self, params=params_file, log="~/.agv_hmi/logs/docking.log", **kw):
        super().__init__(params=params, log=log, **kw)
        self.wanted = False

    def want(self):
        """Cần dùng ngay: không chờ 4 giây như lúc mở HMI."""
        if not self.wanted:
            self.wanted, self._next = True, self._clock() + 1.0
        self.tick()

    def alive(self) -> bool:
        return self._readers is not None and self._readers() > 0

    def tick(self):
        if self.wanted:
            super().tick()
