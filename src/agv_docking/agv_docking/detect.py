"""Bộ dò vị trí so với băng tải (4.23). Mỗi bộ dò trả ``Measurement`` giống nhau -> bộ điều khiển không đổi khi đổi bộ dò.

* LidarLineDetector: khớp đường thẳng mặt bên băng tải từ điểm laser phía ``side`` (RANSAC + bình phương tối thiểu),
  tuỳ chọn tìm tấm phản quang (cường độ cao) để biết vị trí dọc.
* QrDetector: KHUNG cho camera nhìn mã QR/DataMatrix dán sàn hoặc trên băng tải (TODO khi có camera).

So sánh (để chọn về sau):
  Lidar mặt băng tải + phản quang: không thêm phần cứng; ±1–2 cm nếu mặt băng tải phẳng, đủ dài (≥ 0.8 m) và laser
  nhìn thấy rõ; kém khi mặt bị che / thưa (chân băng tải), vật lạ đặt cạnh.
  QR (camera nhìn xuống sàn/vạch): ±2–5 mm, ổn định, độc lập hình dạng băng tải; cần camera + đèn, mã dán phải giữ sạch,
  hiệu chỉnh camera. Hợp khi cần chính xác hơn 1 cm hoặc mặt băng tải không phẳng.
"""
from __future__ import annotations

import math
import random
from dataclasses import dataclass
from typing import Iterable, Optional

from agv_docking.profile import DockProfile


@dataclass
class Measurement:
    ok: bool
    lateral_m: float = float("nan")      # khoảng cách vuông góc tâm robot -> mặt băng tải
    angle_rad: float = float("nan")      # góc mặt băng tải trong khung robot (0 = song song)
    reflector_x_m: Optional[float] = None
    center_m: float = float("nan")       # front/rear: giữa mặt băng tải theo y (khung robot)
    n_points: int = 0
    rms_m: float = float("nan")
    detail: str = ""


def scan_to_points(ranges: list[float], angle_min: float, angle_inc: float, intensities: Optional[list[float]] = None,
                   laser_pose: tuple[float, float, float] = (0.0, 0.0, 0.0), range_min: float = 0.05,
                   range_max: float = 30.0) -> list[tuple[float, float, float]]:
    """LaserScan -> [(x, y, intensity)] trong khung robot (laser_pose = x, y, yaw của laser trên robot)."""
    lx, ly, lyaw = laser_pose
    c, s = math.cos(lyaw), math.sin(lyaw)
    out = []
    for i, r in enumerate(ranges):
        if not (range_min <= r <= range_max) or math.isinf(r) or math.isnan(r):
            continue
        a = angle_min + i * angle_inc
        px, py = r * math.cos(a), r * math.sin(a)
        it = float(intensities[i]) if intensities and i < len(intensities) else 0.0
        out.append((lx + c * px - s * py, ly + s * px + c * py, it))
    return out


def _fit(pts: list[tuple[float, float]]) -> tuple[float, float]:
    """y = a x + b (bình phương tối thiểu)."""
    n = len(pts)
    sx = sum(p[0] for p in pts)
    sy = sum(p[1] for p in pts)
    sxx = sum(p[0] * p[0] for p in pts)
    sxy = sum(p[0] * p[1] for p in pts)
    den = n * sxx - sx * sx
    if abs(den) < 1e-12:
        return 0.0, sy / max(n, 1)
    a = (n * sxy - sx * sy) / den
    return a, (sy - a * sx) / n


class LidarLineDetector:
    def __init__(self, profile: DockProfile, iterations: int = 60, inlier_m: float = 0.02, seed: int = 7) -> None:
        self.p = profile
        self.iterations, self.inlier_m = iterations, inlier_m
        self._rng = random.Random(seed)

    def measure(self, pts: Iterable[tuple[float, float, float]]) -> Measurement:
        if self.p.is_end:
            return self._measure_end(pts)
        p = self.p
        sgn = p.side_sign
        roi = [(x, y, it) for x, y, it in pts
               if p.roi_x_m[0] <= x <= p.roi_x_m[1] and p.roi_lateral_m[0] <= sgn * y <= p.roi_lateral_m[1]]
        if len(roi) < p.min_points:
            return Measurement(False, n_points=len(roi), detail=f"ít điểm laser phía {p.side} ({len(roi)})")
        xy = [(x, y) for x, y, _ in roi]
        best: list[tuple[float, float]] = []
        for _ in range(self.iterations):                       # RANSAC: bỏ chân băng tải, vật lẻ
            (x1, y1), (x2, y2) = self._rng.sample(xy, 2)
            if abs(x2 - x1) < 0.15:
                continue
            a = (y2 - y1) / (x2 - x1)
            b = y1 - a * x1
            k = math.sqrt(1 + a * a)
            inl = [q for q in xy if abs(q[1] - a * q[0] - b) / k <= self.inlier_m]
            if len(inl) > len(best):
                best = inl
        if len(best) < p.min_points:
            return Measurement(False, n_points=len(best), detail="không tìm thấy mặt thẳng đủ điểm")
        a, b = _fit(best)
        k = math.sqrt(1 + a * a)
        rms = math.sqrt(sum((q[1] - a * q[0] - b) ** 2 for q in best) / len(best)) / k
        span = max(q[0] for q in best) - min(q[0] for q in best)
        if rms > p.max_fit_rms_m or span < 0.5:
            return Measurement(False, n_points=len(best), rms_m=rms,
                               detail=f"mặt không đủ thẳng/dài (rms {rms*1000:.0f} mm, dài {span:.2f} m)")
        refl = None
        if p.reflector_intensity_min >= 0:
            hi = [x for x, y, it in roi if it >= p.reflector_intensity_min]
            if len(hi) >= 3:
                refl = sum(hi) / len(hi)
        return Measurement(True, lateral_m=sgn * b / k, angle_rad=math.atan(a), reflector_x_m=refl,
                           n_points=len(best), rms_m=rms, detail="lidar")


    def _measure_end(self, pts) -> Measurement:
        """front/rear: mặt băng tải vuông góc trục xe, phía trước (front) hoặc sau (rear). Khớp x = a·y + b."""
        p = self.p
        sgn = 1 if p.side == "front" else -1
        roi = [(x, y, it) for x, y, it in pts
               if p.roi_lateral_m[0] <= sgn * x <= p.roi_lateral_m[1] + 1.5 and abs(y) <= p.face_half_width_m]
        if len(roi) < p.min_points:
            return Measurement(False, n_points=len(roi), detail=f"ít điểm laser phía {p.side} ({len(roi)})")
        yx = [(y, x) for x, y, _ in roi]                       # đổi vai: khớp x theo y
        best: list[tuple[float, float]] = []
        for _ in range(self.iterations):
            (y1, x1), (y2, x2) = self._rng.sample(yx, 2)
            if abs(y2 - y1) < 0.1:
                continue
            a = (x2 - x1) / (y2 - y1)
            b = x1 - a * y1
            k = math.sqrt(1 + a * a)
            inl = [q for q in yx if abs(q[1] - a * q[0] - b) / k <= self.inlier_m]
            if len(inl) > len(best):
                best = inl
        if len(best) < p.min_points:
            return Measurement(False, n_points=len(best), detail="không tìm thấy mặt thẳng phía đầu/đuôi")
        a, b = _fit(best)
        k = math.sqrt(1 + a * a)
        rms = math.sqrt(sum((q[1] - a * q[0] - b) ** 2 for q in best) / len(best)) / k
        ys = [q[0] for q in best]
        span = max(ys) - min(ys)
        if rms > p.max_fit_rms_m or span < 0.3:
            return Measurement(False, n_points=len(best), rms_m=rms,
                               detail=f"mặt đầu/đuôi không đủ thẳng/rộng (rms {rms*1000:.0f} mm, rộng {span:.2f} m)")
        return Measurement(True, lateral_m=sgn * b / k, angle_rad=math.atan(a), center_m=(max(ys) + min(ys)) / 2,
                           n_points=len(best), rms_m=rms, detail="lidar-end")


class QrDetector:
    """TODO(camera): đọc mã QR/DataMatrix -> Measurement (lateral, angle, vị trí dọc). Giữ cùng giao diện."""

    def measure(self, *_a, **_k) -> Measurement:
        return Measurement(False, detail="QR: chưa có (4.23 chỉ có khung)")
