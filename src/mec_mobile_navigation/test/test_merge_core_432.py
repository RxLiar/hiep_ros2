"""4.32 — gộp hai lidar: vị trí điểm, inf / nan, cường độ. Chạy: python3 -m pytest -q test"""
import math, os, sys
import numpy as np
sys.path.insert(0, os.path.join(os.path.dirname(__file__), ".."))
from mec_mobile_navigation.merge_core import merge

INC, N = 4.71238 / 319, 320
F, R = (0.9, 0.35, 0.7854), (-0.9, -0.35, 3.927)


def scan(pose, pts, inten=None, rmax=20.0):
    """lidar 270° tại pose, nhìn thấy các điểm pts (toạ độ xe)"""
    r, it = np.full(N, np.inf), np.zeros(N)
    for k, (x, y) in enumerate(pts):
        a = math.atan2(y - pose[1], x - pose[0]) - pose[2]
        a = math.atan2(math.sin(a), math.cos(a))
        i = int(round((a + 2.35619) / INC))
        if 0 <= i < N:
            r[i] = math.hypot(x - pose[0], y - pose[1]); it[i] = inten[k] if inten else 0.0
    return (r, it if inten else None, -2.35619, INC, pose)


def test_points_land_where_they_are():
    a0, da, r, it = merge([scan(F, [(3.0, 0.0), (0.0, 2.0)]), scan(R, [(-4.0, 0.5)])], INC, 0.1, 20.0)
    k = np.flatnonzero(np.isfinite(r)); a = a0 + da * k
    got = sorted((round(float(r[i] * math.cos(t)), 1), round(float(r[i] * math.sin(t)), 1)) for i, t in zip(k, a))
    assert len(got) == 3
    for g, w in zip(got, [(-4.0, 0.5), (0.0, 2.0), (3.0, 0.0)]):
        assert abs(g[0] - w[0]) <= 0.1 and abs(g[1] - w[1]) <= 0.1
    assert it is None


def test_free_is_inf_and_unseen_is_nan():
    a0, da, r, _ = merge([scan(F, [])], INC, 0.1, 20.0)          # chỉ có lidar trước
    ahead, behind = r[int((0.0 - a0) / da)], r[int((math.radians(-135) - a0) / da)]
    assert np.isposinf(ahead) and np.isnan(behind), "hướng không lidar nào nhìn phải là nan, không phải 'trống'"
    r2 = merge([scan(F, []), scan(R, [])], INC, 0.1, 20.0)[2]
    assert np.isposinf(r2).mean() > 0.95


def test_nearest_wins_with_its_own_intensity():
    a0, da, r, it = merge([scan(F, [(5.0, 0.0)], [10.0]), scan(R, [(5.0, 0.0)], [10.0]), (np.array([2.0]), np.array([200.0]), 0.0, INC, (0, 0, 0))], INC, 0.1, 20.0)
    i = int((0.0 - a0) / da)
    j = min(range(i - 1, i + 2), key=lambda q: r[q] if np.isfinite(r[q]) else 99)
    assert abs(r[j] - 2.0) < 1e-6 and it[j] == 200.0


def test_increment_covers_full_turn():
    a0, da, r, _ = merge([scan(F, [])], INC, 0.1, 20.0)
    assert abs(da * len(r) - 2 * math.pi) < 1e-9


def test_noisy_wall_seen_by_both_lidars_is_not_tilted():
    """Mặt băng tải song song xe, nhiễu 2 cm: khớp đường thẳng trên scan gộp phải ra góc ~0 (bản cũ lệch có hệ thống)."""
    rng, ang = np.random.default_rng(3), []
    for _ in range(60):
        parts = []
        for p in (F, R):
            a = -2.35619 + np.arange(N) * INC + p[2]
            with np.errstate(divide="ignore"):
                r = (-0.80 - p[1]) / np.sin(a)
            x = p[0] + r * np.cos(a)
            r = np.where((r > 0) & (np.abs(x) <= 1.0), r + rng.normal(0, 0.02, N), np.inf)
            parts.append((r, None, -2.35619, INC, p))
        a0, da, r, _ = merge(parts, INC, 0.1, 20.0)
        k = np.flatnonzero(np.isfinite(r)); t = a0 + da * k
        ang.append(math.degrees(math.atan(np.polyfit(r[k] * np.cos(t), r[k] * np.sin(t), 1)[0])))
    assert abs(np.mean(ang)) < 0.25, np.mean(ang)          # bản luôn giữ điểm gần hơn: -0,48°


def test_beyond_range_from_the_robot_centre_counts_as_free():
    """5.5.5: lidar sau thấy tường ở 19,5 m, tính từ tâm xe là 20,4 m > range_max: phải là inf (được xoá vật cản cũ), không phải số bị bỏ qua."""
    a0, da, r, _ = merge([scan(F, []), scan(R, [(-20.4, -0.35)])], INC, 0.1, 20.0)
    i = int(round((math.atan2(-0.35, -20.4) - a0) / da)) % len(r)
    assert np.isinf(r[i]) and not np.any(r[np.isfinite(r)] > 20.0)
