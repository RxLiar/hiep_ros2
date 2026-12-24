"""speed_guard.py (4.25) — giới hạn tốc độ THEO KHOẢNG TRỐNG phía trước / phía sau robot.

Ý tưởng (giống "field switching" của safety scanner, nhưng liên tục): robot chỉ được chạy với tốc độ v mà
quãng dừng của nó vừa nằm trong khoảng trống d tới vật cản gần nhất trong HÀNH LANG di chuyển:

    quãng dừng(v) = v² / (2·a) + v·t + lề              a = giảm tốc phanh thực (m/s²), t = thời gian phản ứng (s)
    v_cho_phép(d) = -a·t + sqrt((a·t)² + 2·a·max(0, d − lề))

- d đo từ MÉP thân xe (phía trước khi tiến, phía sau khi lùi), trong hành lang rộng bằng thân xe + vùng chậm hai bên.
- Ngoài tầm tin cậy của lidar (``range_m``) coi như có vật: v_cho_phép(range_m) là TRẦN TỐC ĐỘ AN TOÀN của xe
  dù có đặt tốc độ tối đa cao hơn.
- Chỉ HẠ tốc độ, không bao giờ tăng; vùng STOP/SLOW tĩnh như cũ vẫn chạy song song.
- Khi tốc độ ĐO (odom) lớn hơn v_cho_phép + dung sai -> lệnh 0 (để phanh), vì lệnh giảm dần có thể không kịp.

Không phụ thuộc ROS (test được).
"""
from __future__ import annotations

import math
from dataclasses import dataclass
from typing import Optional

import numpy as np


@dataclass
class GuardCfg:
    enabled: bool = True
    decel_mps2: float = 0.3          # giảm tốc phanh ĐO ĐƯỢC (có tải). Mặc định = agv_config hiện tại (chưa đo)
    reaction_s: float = 0.3          # độ trễ lidar + xử lý + driver
    margin_m: float = 0.15           # khoảng còn lại sau khi dừng
    range_m: float = 3.0             # tầm lidar tin cậy cho vật thấp/hẹp (chân người, càng xe nâng)
    overspeed_tol_mps: float = 0.10  # tốc độ đo vượt v_cho_phép bao nhiêu thì lệnh dừng

    @classmethod
    def from_dict(cls, d: Optional[dict]) -> "GuardCfg":
        g = cls()
        if not isinstance(d, dict):
            return g

        def num(k, lo, hi, cur):
            try:
                v = float(d[k])
                return cur if not math.isfinite(v) else max(lo, min(hi, v))
            except (KeyError, TypeError, ValueError):
                return cur
        g.enabled = bool(d.get("enabled", g.enabled))
        g.decel_mps2 = num("decel_mps2", 0.1, 3.0, g.decel_mps2)
        g.reaction_s = num("reaction_s", 0.05, 1.5, g.reaction_s)
        g.margin_m = num("margin_m", 0.0, 1.0, g.margin_m)
        g.range_m = num("range_m", 0.5, 10.0, g.range_m)
        g.overspeed_tol_mps = num("overspeed_tol_mps", 0.02, 0.5, g.overspeed_tol_mps)
        return g

    def to_dict(self) -> dict:
        return {"enabled": self.enabled, "decel_mps2": self.decel_mps2, "reaction_s": self.reaction_s,
                "margin_m": self.margin_m, "range_m": self.range_m, "overspeed_tol_mps": self.overspeed_tol_mps}


def stopping_distance(v: float, g: GuardCfg) -> float:
    v = abs(v)
    return v * v / (2.0 * g.decel_mps2) + v * g.reaction_s + g.margin_m


def allowed_speed(d: float, g: GuardCfg) -> float:
    """Tốc độ lớn nhất mà quãng dừng ≤ d."""
    free = max(0.0, d - g.margin_m)
    at = g.decel_mps2 * g.reaction_s
    return max(0.0, -at + math.sqrt(at * at + 2.0 * g.decel_mps2 * free))


def speed_ceiling(g: GuardCfg) -> float:
    """Trần tốc độ an toàn khi không thấy vật nào (giới hạn bởi tầm lidar tin cậy)."""
    return allowed_speed(g.range_m, g)


def clearances(points: Optional[np.ndarray], footprint, side_m: float, range_m: float) -> tuple:
    """(khoảng trống phía trước, phía sau) tính từ mép thân xe trong hành lang rộng thân xe + side_m mỗi bên.
    Không thấy gì trong tầm -> range_m."""
    fx0, fx1, fy0, fy1 = footprint
    if points is None or len(points) == 0:
        return range_m, range_m
    x, y = points[:, 0], points[:, 1]
    lane = (y >= fy0 - side_m) & (y <= fy1 + side_m)
    ahead = lane & (x > fx1)
    behind = lane & (x < fx0)
    df = float((x[ahead] - fx1).min()) if ahead.any() else range_m
    dr = float((fx0 - x[behind]).min()) if behind.any() else range_m
    return min(df, range_m), min(dr, range_m)


def guard(lin: float, ang: float, d_front: float, d_rear: float, g: GuardCfg,
          measured_lin: Optional[float] = None, extra_cap: Optional[float] = None) -> tuple:
    """Áp giới hạn: trả (lin, ang, info). info = {v_allow_fwd, v_allow_rev, ceiling, limited, overspeed}."""
    v_f = allowed_speed(d_front, g)
    v_r = allowed_speed(d_rear, g)
    if extra_cap is not None:                       # vd: định vị kém
        v_f, v_r = min(v_f, extra_cap), min(v_r, extra_cap)
    info = {"v_allow_fwd": round(v_f, 3), "v_allow_rev": round(v_r, 3), "ceiling": round(speed_ceiling(g), 3),
            "d_front": round(d_front, 3), "d_rear": round(d_rear, 3), "limited": False, "overspeed": False}
    if not g.enabled:
        return lin, ang, info
    out = lin
    if lin > 0.0 and lin > v_f:
        out = v_f
    elif lin < 0.0 and -lin > v_r:
        out = -v_r
    info["limited"] = abs(out - lin) > 1e-6
    if measured_lin is not None:
        if (measured_lin > v_f + g.overspeed_tol_mps and lin >= 0.0) or \
           (measured_lin < -(v_r + g.overspeed_tol_mps) and lin <= 0.0):
            out = 0.0
            info["overspeed"] = True
    return out, ang, info
