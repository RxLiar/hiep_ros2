"""loc_quality.py (4.25) — chất lượng định vị: scan có khớp map không + độ bất định AMCL. Không phụ thuộc ROS.

    match = tỉ lệ điểm scan (trong tầm max_range_m) rơi gần ô CÓ VẬT của map (≤ tol_m)
    cov   = sqrt(max(var_x, var_y)) từ /amcl_pose

    ok        match ≥ match_ok      và cov ≤ cov_ok
    degraded  match ≥ match_lost    và cov ≤ cov_lost         (safety giới hạn tốc độ)
    lost      còn lại                                         (safety đi chậm + executive PAUSE)
    unknown   chưa có map / pose / scan                       (không giới hạn; HMI không cho bắt đầu route)

Có trễ chuyển trạng thái: xấu đi phải kéo dài ``worsen_s``, tốt lên phải kéo dài ``recover_s`` (tránh nhấp nháy khi
có người đi ngang che lidar).
"""
from __future__ import annotations

import math
from dataclasses import dataclass
from typing import Optional

import numpy as np

ORDER = {"ok": 0, "degraded": 1, "lost": 2}


@dataclass
class LocCfg:
    tol_m: float = 0.10
    max_range_m: float = 12.0
    min_points: int = 40
    match_ok: float = 0.55
    match_lost: float = 0.30
    cov_ok: float = 0.15
    cov_lost: float = 0.40
    worsen_s: float = 1.0
    recover_s: float = 2.0


class MapIndex:
    """Ô có vật của OccupancyGrid, nới rộng thêm tol (để tra 'gần tường' bằng một phép lấy chỉ số)."""

    def __init__(self, data, width: int, height: int, resolution: float, origin_x: float, origin_y: float,
                 origin_yaw: float = 0.0, tol_m: float = 0.10, occ_thresh: int = 65):
        grid = np.asarray(data, dtype=np.int16).reshape(height, width)
        occ = grid >= occ_thresh
        k = max(0, int(math.ceil(tol_m / resolution)))
        near = occ.copy()
        for dy in range(-k, k + 1):                       # nới rộng hình vuông k ô (đủ cho tol nhỏ)
            for dx in range(-k, k + 1):
                if dx == 0 and dy == 0:
                    continue
                sh = np.zeros_like(occ)
                ys = slice(max(dy, 0), height + min(dy, 0)); yd = slice(max(-dy, 0), height + min(-dy, 0))
                xs = slice(max(dx, 0), width + min(dx, 0)); xd = slice(max(-dx, 0), width + min(-dx, 0))
                sh[ys, xs] = occ[yd, xd]
                near |= sh
        self.near = near
        self.res, self.ox, self.oy = float(resolution), float(origin_x), float(origin_y)
        self.c, self.s = math.cos(-origin_yaw), math.sin(-origin_yaw)
        self.w, self.h = width, height
        self.n_occ = int(occ.sum())

    def hits(self, xy_map: np.ndarray) -> np.ndarray:
        x = xy_map[:, 0] - self.ox
        y = xy_map[:, 1] - self.oy
        gx = ((x * self.c - y * self.s) / self.res).astype(np.int64)
        gy = ((x * self.s + y * self.c) / self.res).astype(np.int64)
        inside = (gx >= 0) & (gx < self.w) & (gy >= 0) & (gy < self.h)
        out = np.zeros(len(xy_map), dtype=bool)
        out[inside] = self.near[gy[inside], gx[inside]]
        return out


def scan_points_in_map(ranges, angle_min: float, angle_inc: float, range_min: float, range_max: float,
                       sensor_pose_map: tuple, max_range_m: float) -> np.ndarray:
    """Điểm scan (khung cảm biến) -> khung map, với pose cảm biến trong map (x, y, yaw)."""
    r = np.asarray(ranges, dtype=float)
    a = angle_min + angle_inc * np.arange(len(r))
    ok = np.isfinite(r) & (r > max(range_min, 0.01)) & (r < min(range_max, max_range_m))
    r, a = r[ok], a[ok]
    sx, sy, syaw = sensor_pose_map
    return np.stack([sx + r * np.cos(a + syaw), sy + r * np.sin(a + syaw)], axis=1)


def match_ratio(index: MapIndex, pts_map: np.ndarray, min_points: int) -> Optional[float]:
    if pts_map is None or len(pts_map) < min_points:
        return None
    return float(index.hits(pts_map).mean())


def instant_state(match: Optional[float], cov: Optional[float], c: LocCfg) -> str:
    if match is None or cov is None:
        return "unknown"
    if match >= c.match_ok and cov <= c.cov_ok:
        return "ok"
    if match >= c.match_lost and cov <= c.cov_lost:
        return "degraded"
    return "lost"


class Hysteresis:
    def __init__(self, c: LocCfg):
        self.c = c
        self.state = "unknown"
        self._cand, self._since = None, 0.0

    def update(self, now: float, inst: str) -> str:
        if inst == "unknown":
            self.state, self._cand = "unknown", None
            return self.state
        if self.state == "unknown":
            self.state, self._cand = inst, None
            return self.state
        if inst == self.state:
            self._cand = None
            return self.state
        if inst != self._cand:
            self._cand, self._since = inst, now
        need = self.c.worsen_s if ORDER[inst] > ORDER[self.state] else self.c.recover_s
        if now - self._since >= need:
            self.state, self._cand = inst, None
        return self.state
