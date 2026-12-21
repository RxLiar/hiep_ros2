"""4.25 — chất lượng định vị: khớp scan với map + hiệp phương sai + trễ chuyển trạng thái."""
import math, os, sys
sys.path.insert(0, os.path.join(os.path.dirname(os.path.abspath(__file__)), ".."))
import numpy as np
from hiep_robot2 import loc_quality as LQ

# phòng 10 x 6 m, ô 5 cm, tường bao quanh; gốc map (-1, -1)
res, W, H = 0.05, 200, 120
grid = np.zeros((H, W), dtype=np.int16)
grid[0, :] = grid[-1, :] = 100; grid[:, 0] = grid[:, -1] = 100
idx = LQ.MapIndex(grid.ravel().tolist(), W, H, res, -1.0, -1.0, 0.0, tol_m=0.10)


def ray_scan(x, y, yaw, n=360):
    """Scan giả lập trong phòng từ pose thật (x, y, yaw)."""
    a = -math.pi + 2 * math.pi * np.arange(n) / n
    out = []
    for ang in a:
        th = ang + yaw; c, s = math.cos(th), math.sin(th)
        ts = []
        for wall, comp, d in ((-1.0, c, 0), (9.0 - 0.05, c, 0), (-1.0, s, 1), (5.0 - 0.05, s, 1)):
            if abs(comp) > 1e-9:
                t = (wall - (x if d == 0 else y)) / comp
                if t > 0: ts.append(t)
        out.append(min(ts))
    return out, -math.pi, 2 * math.pi / n


cfg = LQ.LocCfg()
r, a0, da = ray_scan(4.0, 2.0, 0.3)
good = LQ.match_ratio(idx, LQ.scan_points_in_map(r, a0, da, 0.05, 30.0, (4.0, 2.0, 0.3), 12.0), cfg.min_points)
off = LQ.match_ratio(idx, LQ.scan_points_in_map(r, a0, da, 0.05, 30.0, (4.6, 2.6, 0.3), 12.0), cfg.min_points)
# giới hạn đã biết: lệch DỌC một bức tường dài vẫn khớp một phần (điểm trên tường song song vẫn trùng)
along = LQ.match_ratio(idx, LQ.scan_points_in_map(r, a0, da, 0.05, 30.0, (4.6, 2.0, 0.3), 12.0), cfg.min_points)
rot = LQ.match_ratio(idx, LQ.scan_points_in_map(r, a0, da, 0.05, 30.0, (4.0, 2.0, 0.6), 12.0), cfg.min_points)
print(f"khớp đúng pose {good:.2f} | lệch chéo 0.6 m {off:.2f} | lệch dọc tường 0.6 m {along:.2f} | lệch 17° {rot:.2f}")
assert good > 0.95 and off < cfg.match_lost and rot < cfg.match_lost
# GIỚI HẠN ĐÃ BIẾT: lệch dọc tường chỉ làm tỉ lệ khớp giảm một phần -> phải nhờ hiệp phương sai AMCL phát hiện
assert 0.3 < along < good
assert LQ.match_ratio(idx, np.zeros((5, 2)), cfg.min_points) is None

assert LQ.instant_state(good, 0.05, cfg) == "ok"
assert LQ.instant_state(0.45, 0.05, cfg) == "degraded"
assert LQ.instant_state(good, 0.30, cfg) == "degraded"
assert LQ.instant_state(off, 0.05, cfg) == "lost" and LQ.instant_state(good, 0.9, cfg) == "lost"
assert LQ.instant_state(None, 0.05, cfg) == "unknown"

h = LQ.Hysteresis(cfg)
assert h.update(0.0, "ok") == "ok"
assert h.update(0.5, "lost") == "ok"            # người đi ngang che lidar 0.5 s: chưa đổi
assert h.update(0.9, "ok") == "ok"
assert h.update(1.0, "lost") == "ok" and h.update(2.1, "lost") == "lost"
assert h.update(3.0, "ok") == "lost" and h.update(5.1, "ok") == "ok"   # hồi phục cần 2 s
assert h.update(6.0, "unknown") == "unknown"
print("LOC QUALITY OK")
