"""pose_memory.py (4.25) — nhớ vị trí cuối của xe để khôi phục cho AMCL sau khi khởi động (có người xác nhận).
Không phụ thuộc Qt. File: ~/.agv_hmi/last_pose.json  {"x","y","yaw","map","t"}"""
from __future__ import annotations

import json
import os
import time

POSE_FILE = os.path.expanduser("~/.agv_hmi/last_pose.json")
MAX_AGE_S = 7 * 24 * 3600


def _same_map(a: str, b: str) -> bool:
    """5.5.5: bản đồ trong kho Fleet đều tên active.yaml, so tên tệp thì tầng nào cũng như nhau."""
    if a == b:
        return True
    from agv_hmi.core.stations import map_key
    return map_key(a).upper() == map_key(b).upper()


class PoseMemory:
    def __init__(self, path: str | None = None, min_interval_s: float = 3.0, min_move_m: float = 0.05):
        self.path = path or POSE_FILE
        self.min_interval_s, self.min_move_m = min_interval_s, min_move_m
        self._last_save = 0.0
        self._last_xy = None

    def update(self, x: float, y: float, yaw: float, map_id: str, good: bool, now: float | None = None) -> bool:
        """Ghi khi định vị TỐT, cách lần ghi trước đủ lâu và xe đã nhúc nhích. Trả True nếu đã ghi."""
        now = time.time() if now is None else now
        if not good or now - self._last_save < self.min_interval_s:
            return False
        if self._last_xy is not None and abs(x - self._last_xy[0]) + abs(y - self._last_xy[1]) < self.min_move_m:
            return False
        os.makedirs(os.path.dirname(self.path), exist_ok=True)
        tmp = self.path + ".tmp"
        with open(tmp, "w", encoding="utf-8") as fh:
            json.dump({"x": round(x, 4), "y": round(y, 4), "yaw": round(yaw, 5), "map": map_id or "", "t": now}, fh)
        os.replace(tmp, self.path)
        self._last_save, self._last_xy = now, (x, y)
        return True

    def load(self) -> dict | None:
        try:
            with open(self.path, encoding="utf-8") as fh:
                d = json.load(fh)
            return d if isinstance(d, dict) and all(k in d for k in ("x", "y", "yaw")) else None
        except (OSError, ValueError):
            return None

    def candidate(self, current_map: str, now: float | None = None) -> dict | None:
        """Vị trí nên đề nghị khôi phục: cùng map (so theo tên file), chưa quá cũ."""
        d = self.load()
        now = time.time() if now is None else now
        if not d or now - float(d.get("t", 0)) > MAX_AGE_S:
            return None
        if current_map and d.get("map") and not _same_map(d["map"], current_map):
            return None
        return d
