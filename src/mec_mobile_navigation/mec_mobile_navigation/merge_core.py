"""merge_core.py (4.32) — gộp hai lidar thành một scan 360° quanh tâm xe. Thuần numpy, test được không cần ROS.

Ba loại tia ra, đúng quy ước sensor_msgs/LaserScan:
    số     gặp vật ở khoảng cách đó
    inf    lidar nhìn về hướng đó và KHÔNG gặp gì trong tầm -> costmap được phép xoá vật cản cũ (cần inf_is_valid: true)
    nan    không lidar nào nhìn hướng đó -> không biết, không được xoá gì
Bản cũ ghi inf cho cả hai trường hợp sau, và bỏ mất cường độ phản xạ (docking bằng tấm phản quang cần).
"""
from __future__ import annotations

import numpy as np

SAME_M = 0.06        # hai điểm cùng hướng cách nhau dưới mức này là cùng một bề mặt


def merge(scans, increment: float, range_min: float, range_max: float):
    """scans: [(ranges, intensities | None, angle_min, angle_increment, (x, y, yaw) của lidar trên xe)]
    -> (angle_min, angle_increment, ranges, intensities | None)"""
    n = int(round(2 * np.pi / increment))
    step = 2 * np.pi / n
    has_i = any(it is not None and len(it) for _, it, *_ in scans)
    seen_free = np.zeros(n, dtype=bool)
    D, K, I = [], [], []
    for ranges, it, a0, da, (lx, ly, lyaw) in scans:
        r = np.asarray(ranges, dtype=np.float64)
        a = a0 + np.arange(r.size) * da + lyaw
        hit = np.isfinite(r) & (r >= range_min) & (r <= range_max)
        free = np.isposinf(r) | (np.isfinite(r) & (r > range_max))
        fx, fy = lx + range_max * np.cos(a[free]), ly + range_max * np.sin(a[free])
        seen_free[((np.arctan2(fy, fx) + np.pi) / step).astype(int) % n] = True
        x, y = lx + r[hit] * np.cos(a[hit]), ly + r[hit] * np.sin(a[hit])
        D.append(np.hypot(x, y))
        K.append(((np.arctan2(y, x) + np.pi) / step).astype(int) % n)
        I.append(np.asarray(it, dtype=np.float64)[hit] if it is not None and len(it) == r.size else np.zeros(int(hit.sum())))
    d, k, it = (np.concatenate(v) if v else np.zeros(0) for v in (D, K, I))
    k = k.astype(int)
    # Vật gần nhất thắng. Nhưng hai lidar cùng thấy MỘT mặt phẳng (cách nhau < SAME_M) thì lấy trung bình: luôn giữ điểm gần hơn
    # làm vùng hai lidar chồng nhau bị kéo lại gần cỡ một độ lệch chuẩn, mặt băng tải nghiêng theo và xe đỗ lệch 0,3-1°.
    near = np.full(n, np.inf)
    np.minimum.at(near, k, d)
    m = d <= near[k] + SAME_M
    cnt = np.bincount(k[m], minlength=n)
    with np.errstate(invalid="ignore", divide="ignore"):
        out = np.where(cnt > 0, np.bincount(k[m], weights=d[m], minlength=n) / cnt, np.nan)
    inten = None
    if has_i:
        inten = np.zeros(n)
        np.maximum.at(inten, k[m], it[m])
    out[np.isnan(out) & seen_free] = np.inf
    # 5.5.5: tâm xe cách vật xa hơn lidar gần 1 m. Vật lidar còn thấy mà tính từ tâm xe đã quá range_max thì nơi nhận bỏ cả tia,
    # vật cản cũ trên hướng đó không được xoá (cửa thang máy đã mở mà costmap vẫn còn cánh cửa). Coi là trống tới hết tầm.
    out[out > range_max] = np.inf
    # góc của tia = GIỮA ô. Bản cũ lấy đầu ô: cả scan xoay lệch nửa bước (0,42° với 320 tia / 270°), xe đỗ lệch góc theo
    return -np.pi + step / 2, step, out, inten
