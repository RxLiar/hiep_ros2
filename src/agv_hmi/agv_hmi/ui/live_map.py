"""live_map.py (5.5.5) — MỘT chỗ duy nhất biết xe đang chạy trên bản đồ nào.

Xe đi thang máy thì executive nạp bản đồ tầng mới thẳng vào map_server, HMI không tham gia. Trước 5.5.5 HMI vẫn coi xe ở bản đồ tầng cũ:
Đi tới trạm, Về sạc, Khôi phục vị trí dùng toạ độ tầng cũ trên tầng mới; HMI mở lại giữa chừng còn báo sai bản đồ cho ACS.

Nguồn: nội dung /map (tin nhất), tệp map_server trả lời (đúng tới khi có người gọi load_map), /fleet/map_context của executive (chỉ để biết thêm tệp).
"""
from __future__ import annotations

import json
import os

from PyQt6.QtCore import QObject, pyqtSignal

from agv_hmi.core import map_match as MM
from agv_hmi.ui import map_widget as MW


class LiveMap(QObject):
    changed = pyqtSignal(str, str)           # (tệp mới, tệp cũ); "" = Nav2 đã tắt

    def __init__(self, win):
        super().__init__(win)
        self._w = win; self.path = ""; self._probe = ""; self._ctx = ""; self._grid = None

    # nguồn --------------------------------------------------------------------------------
    def on_probe(self, path: str):
        """Tệp yaml map_server đang khai; "" = map_server đã tắt."""
        self._probe = path or ""
        if not path:
            self._ctx = ""; self._grid = None; self._set(""); return
        self._resolve()

    def on_grid(self, msg):
        try:
            i = msg.info
            self._grid = MM.of_grid(i.width, i.height, i.resolution, i.origin.position.x, i.origin.position.y, msg.data)
        except (AttributeError, ValueError, TypeError):
            return
        if self._probe:
            self._resolve()

    def on_context(self, payload: str):
        """Executive vừa đổi bản đồ trong thang (bản tin latched, HMI mở lại vẫn nhận được)."""
        try:
            d = json.loads(payload)
        except ValueError:
            return
        if isinstance(d, dict) and str(d.get("source") or "").startswith("executive") and d.get("map_path"):
            self._ctx = str(d["map_path"])
            if self._probe:
                self._resolve()

    # kết luận -------------------------------------------------------------------------------
    def _known(self):
        yield from (self.path, self._probe, self._ctx)
        try:
            for r in self._w._fleet_map_registry.list_maps():
                yield str(r.get("active_yaml") or "")
        except Exception:
            return

    def _resolve(self):
        if self._grid is None:
            self._set(self._probe); return
        p = MM.find(self._grid, self._known())
        if p:
            self._set(p)
        elif not self.path:                    # /map lạ (đang quét bản đồ): giữ điều đã biết
            self._set(self._probe)

    def _set(self, path: str):
        if path == self.path or path and MM.same_file(path, self.path):
            return
        old, self.path = self.path, path
        MW.LIVE["path"] = path
        self.changed.emit(path, old)

    def off(self, path: str) -> bool:
        """Bản đồ này KHÔNG phải bản đồ xe đang chạy (chưa biết thì coi là đúng)."""
        return MW.off_live(path)
