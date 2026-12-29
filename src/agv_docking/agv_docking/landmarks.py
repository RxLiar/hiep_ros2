"""landmarks.py (5.5.0) — đo tư thế xe so với trạm bằng NHIỀU gương phản quang (hoặc mặt giá phẳng). Thuần Python.

Cách cũ (detect.py) gộp mọi điểm sáng thành một nên chỉ biết vị trí dọc. Ở đây tách từng gương, nhận ra gương nào là gương nào nhờ khoảng cách
giữa chúng, rồi tính đủ X, Y, góc. Gương bị che, tấm kim loại bóng loáng ở chỗ khác bị loại vì không khớp bố trí đã lưu.
"""
from __future__ import annotations

import math
from dataclasses import dataclass, field
from statistics import median

from agv_docking.station_geom import compose, inverse, wrap


@dataclass
class Fix:
    ok: bool
    pose: tuple = (0.0, 0.0, 0.0)          # xe trong khung trạm F
    n: int = 0                             # số gương khớp (mặt phẳng: số điểm)
    rms_m: float = 0.0
    seen: list = field(default_factory=list)
    kind: str = ""                         # full | partial (một gương: chỉ sửa vị trí) | surface (chỉ y và góc)
    detail: str = ""
    pairs: list = field(default_factory=list)      # 5.5.1: [(điểm đo khung xe (x, y, sáng, số điểm, bề ngang), điểm lưu F)]


def clusters(pts, ratio: float = 3.0, width_m: float = 0.08, rmax: float = 6.0, min_points: int = 2):
    """[(x, y, độ sáng, số điểm)] trong khung xe. Ngưỡng = ``ratio`` lần độ sáng trung vị quanh xe, nên không phải đặt theo từng loại lidar."""
    near = [p for p in pts if math.hypot(p[0], p[1]) <= rmax]
    lit = [p[2] for p in near if p[2] > 0]
    if len(lit) < 10:
        return []
    thr = max(1e-6, ratio * median(lit))
    out, gap = [], max(0.04, width_m * 0.75)
    groups = []
    for x, y, i in sorted((p for p in near if p[2] >= thr), key=lambda p: math.atan2(p[1], p[0])):
        for g in groups:                                     # số điểm sáng ít nên so thẳng, không cần cây
            if min(math.hypot(x - a, y - b) for a, b, _ in g) <= gap:
                g.append((x, y, i))
                break
        else:
            groups.append([(x, y, i)])
    for g in groups:
        if len(g) < min_points:
            continue
        span = max(math.hypot(a[0] - b[0], a[1] - b[1]) for a in g for b in g)
        if span > width_m * 1.6 + 0.05:                      # dải sáng dài: tôn bóng, không phải gương
            continue
        out.append((sum(p[0] for p in g) / len(g), sum(p[1] for p in g) / len(g), sum(p[2] for p in g) / len(g), len(g), span))
    return out


def solve(pairs):
    """[(điểm đo khung xe, điểm lưu khung F)] >= 2 -> tư thế xe trong F (bình phương tối thiểu), rms."""
    n = len(pairs)
    ax, ay = sum(a[0] for a, _ in pairs) / n, sum(a[1] for a, _ in pairs) / n
    bx, by = sum(b[0] for _, b in pairs) / n, sum(b[1] for _, b in pairs) / n
    s = sum((a[0] - ax) * (b[1] - by) - (a[1] - ay) * (b[0] - bx) for a, b in pairs)
    c = sum((a[0] - ax) * (b[0] - bx) + (a[1] - ay) * (b[1] - by) for a, b in pairs)
    t = math.atan2(s, c)
    cs, sn = math.cos(t), math.sin(t)
    pose = (bx - cs * ax + sn * ay, by - sn * ax - cs * ay, t)
    e = [math.dist(compose(pose, (a[0], a[1], 0.0))[:2], b) for a, b in pairs]
    return pose, math.sqrt(sum(v * v for v in e) / n)


def _near(p, q, dist, ang):
    return math.hypot(p[0] - q[0], p[1] - q[1]) <= dist and abs(wrap(p[2] - q[2])) <= ang


def locate(obs, mirrors, prior, gate_m: float = 0.6, gate_rad: float = math.radians(25), tol_m: float = 0.04) -> Fix:
    """obs: clusters(); mirrors: [{"id", "x", "y"}] khung F; prior: tư thế xe dự đoán. Chọn cách khớp được nhiều gương nhất, gần dự đoán nhất."""
    M = [(m["id"], (float(m["x"]), float(m["y"]))) for m in mirrors]
    best = None
    for i in range(len(obs)):
        for j in range(len(obs)):
            if i == j:
                continue
            dij = math.hypot(obs[i][0] - obs[j][0], obs[i][1] - obs[j][1])
            for a in range(len(M)):
                for b in range(len(M)):
                    if a == b or abs(math.dist(M[a][1], M[b][1]) - dij) > tol_m:
                        continue
                    p, _ = solve([(obs[i][:2], M[a][1]), (obs[j][:2], M[b][1])])
                    if not _near(p, prior, gate_m, gate_rad):
                        continue
                    pairs, ids, used = [], [], set()
                    for k, (mid, mp) in enumerate(M):
                        q = compose(inverse(p), (*mp, 0.0))[:2]
                        c = min(((math.dist(o[:2], q), n) for n, o in enumerate(obs) if n not in used), default=(9.9, -1))
                        if c[0] <= tol_m:
                            pairs.append((obs[c[1]], mp)); ids.append(mid); used.add(c[1])
                    if len(pairs) < 2:
                        continue
                    p, rms = solve(pairs)
                    if rms > tol_m * 0.6:
                        continue
                    key = (-len(pairs), math.hypot(p[0] - prior[0], p[1] - prior[1]) + 0.5 * abs(wrap(p[2] - prior[2])), rms)
                    if best is None or key < best[0]:
                        best = (key, p, rms, ids, pairs)
    if best is not None:
        _, p, rms, ids, pairs = best
        return Fix(True, p, len(ids), rms, ids, "full", pairs=pairs)
    # chỉ còn một gương: giữ góc, sửa vị trí. Cổng hẹp hơn để không nhận nhầm
    near = []
    for o in obs:
        w = compose(prior, (o[0], o[1], 0.0))
        for mid, mp in M:
            d = math.dist(w[:2], mp)
            if d <= min(0.12, gate_m):
                near.append((d, mid, mp[0] - w[0], mp[1] - w[1], o, mp))
    if near:
        d, mid, ex, ey, o, mp = min(near)
        return Fix(True, (prior[0] + ex, prior[1] + ey, prior[2]), 1, d, [mid], "partial", pairs=[(o, mp)])
    return Fix(False, prior, 0, detail=f"thấy {len(obs)} điểm sáng, không khớp bố trí tấm phản quang")


class Window:
    """5.5.1: gộp các lần thấy tấm phản quang trong quãng xe vừa chạy thành MỘT phép đo.

    Mỗi tấm chỉ có vài tia chạm vào, tâm đo được lệch tới nửa khoảng cách giữa hai tia (nhìn xiên: 1 tới 2 cm). Xe đứng yên thì đo bao nhiêu lần
    cũng lệch y như nhau. Xe đang chạy thì mỗi lần một khác, nên gộp lại mới đúng. Tấm nhìn thẳng góc (tia dày) được tin hơn tấm nhìn xiên."""
    WIN_M, NOISE_M, ODOM_ERR, BIN_M = 0.40, 0.010, 0.012, 0.01

    def __init__(self):
        self.rows: list = []                                 # (quãng đã chạy, odom, pairs)

    def add(self, d: float, odom, pairs) -> None:
        self.rows.append((d, tuple(odom), pairs))
        self.rows = [r for r in self.rows if d - r[0] <= self.WIN_M][-160:]

    def scans(self) -> int:
        return len({int(r[0] / self.BIN_M) for r in self.rows})

    def solve(self, T, d: float):
        """T = F <- odom gần đúng. -> (T đã sửa, số ô quãng đường đã dùng) hoặc None."""
        cnt: dict = {}
        for r in self.rows:
            b = int(r[0] / self.BIN_M); cnt[b] = cnt.get(b, 0) + 1
        obs = []
        for r in self.rows:
            w0 = 1.0 / cnt[int(r[0] / self.BIN_M)]           # đứng một chỗ đo 100 lần cũng chỉ tính là một
            drift = self.ODOM_ERR * (d - r[0])
            for o, m in r[2]:
                n = max(2, o[3]); q = compose(r[1], (o[0], o[1], 0.0))
                sp = (o[4] if len(o) > 4 else 0.05) / (n - 1)      # khoảng cách giữa hai tia trên tấm
                sx = math.sqrt(sp * sp / 12 + self.NOISE_M ** 2 / n + drift * drift + 4e-6)
                sy = math.sqrt(self.NOISE_M ** 2 / n + drift * drift + 4e-6)
                obs.append((q[0], q[1], m[0], m[1], w0 / (sx * sx), w0 / (sy * sy)))
        if len({(o[2], o[3]) for o in obs}) < 2:
            return None
        for _ in range(4):                                   # Gauss-Newton 3 ẩn, trọng số riêng cho dọc giá (x) và vuông góc giá (y)
            c, s = math.cos(T[2]), math.sin(T[2])
            A = [[0.0] * 3 for _ in range(3)]; g = [0.0] * 3
            for x, y, mx, my, wx, wy in obs:
                rx, ry = c * x - s * y, s * x + c * y
                ex, ey = mx - T[0] - rx, my - T[1] - ry
                h = 1.0 / (1.0 + 0.25 * (ex * ex * wx + ey * ey * wy) / 9.0)      # điểm lạc: giảm trọng số
                for J, e, w in (((1.0, 0.0, -ry), ex, wx * h), ((0.0, 1.0, rx), ey, wy * h)):
                    for i in range(3):
                        g[i] += w * J[i] * e
                        for j in range(3):
                            A[i][j] += w * J[i] * J[j]
            z = _solve3(A, g)
            if z is None:
                return None
            T = (T[0] + z[0], T[1] + z[1], wrap(T[2] + z[2]))
            if abs(z[0]) + abs(z[1]) + abs(z[2]) < 1e-6:
                break
        return T, len(cnt)


def _solve3(A, b):
    M = [r[:] + [v] for r, v in zip(A, b)]
    for i in range(3):
        k = max(range(i, 3), key=lambda r: abs(M[r][i]))
        if abs(M[k][i]) < 1e-9:
            return None
        M[i], M[k] = M[k], M[i]
        for r in range(3):
            if r != i:
                f = M[r][i] / M[i][i]
                M[r] = [a - f * c for a, c in zip(M[r], M[i])]
    return [M[i][3] / M[i][i] for i in range(3)]


class Extras:
    """5.5.1: tấm phản quang nằm trên mặt giá mà CHƯA có trong danh sách (lúc quét ở chỗ đỗ bị nhìn xiên nên sót). Gom vị trí trong khung F."""

    def __init__(self):
        self.g: list = []

    def add(self, obs, pose, points, half_width_m: float) -> None:
        for o in obs:
            x, y = compose(pose, (o[0], o[1], 0.0))[:2]
            if abs(y) > 0.08 or abs(x) > half_width_m + 0.6 or any(math.hypot(x - float(m["x"]), y - float(m.get("y", 0))) < 0.12 for m in points):
                continue
            for q in self.g:
                if math.hypot(q[0] / q[2] - x, q[1] / q[2] - y) < 0.06:
                    q[0] += x; q[1] += y; q[2] += 1
                    break
            else:
                self.g.append([x, y, 1])

    def list(self, need: int = 8) -> list:
        return sorted(([round(q[0] / q[2], 4), round(q[1] / q[2], 4), q[2]] for q in self.g if q[2] >= need), key=lambda v: v[0])


def surface(pts, half_width_m: float, prior, band_m: float = 0.15, min_points: int = 20) -> Fix:
    """Mặt giá phẳng: khớp đường thẳng quanh y = 0 của F -> y và góc. X giữ theo dự đoán (mặt phẳng không cho biết vị trí dọc)."""
    W = [compose(prior, (p[0], p[1], 0.0))[:2] for p in pts]
    W = [q for q in W if abs(q[0]) <= half_width_m and abs(q[1]) <= band_m]
    for k in (3.0, 2.0, 2.0):
        if len(W) < min_points:
            return Fix(False, prior, len(W), detail=f"ít điểm trên mặt giá ({len(W)})")
        n = len(W); mx = sum(q[0] for q in W) / n; my = sum(q[1] for q in W) / n
        sxx = sum((q[0] - mx) ** 2 for q in W)
        if sxx < 1e-6:
            return Fix(False, prior, n, detail="mặt giá quá hẹp")
        a = sum((q[0] - mx) * (q[1] - my) for q in W) / sxx
        b = my - a * mx
        r = [q[1] - a * q[0] - b for q in W]
        rms = math.sqrt(sum(v * v for v in r) / n)
        W = [q for q, v in zip(W, r) if abs(v) <= max(0.01, k * rms)]
    if rms > 0.02 or max(q[0] for q in W) - min(q[0] for q in W) < 0.4:
        return Fix(False, prior, len(W), rms, detail="mặt giá không đủ thẳng hoặc quá ngắn")
    t = -math.atan(a)                                        # đường đo được nghiêng a trong F dự đoán -> xoay F lại
    p = compose((0.0, 0.0, t), (prior[0], prior[1] - b, prior[2]))
    return Fix(True, (prior[0], p[1], p[2]), len(W), rms, [], "surface")


def measure(pts, st: dict, prior, gate_m: float = 0.6, gate_rad: float = math.radians(25)) -> Fix:
    L = st["landmark"]
    if L["type"] == "surface":
        return surface(pts, float(L.get("half_width_m") or 1.0), prior)
    if L["type"] == "reflectors":
        return locate(clusters(pts, float(L.get("ratio") or 3.0), float(L.get("width_m") or 0.08)), L["points"], prior, gate_m, gate_rad)
    return Fix(False, prior, detail="QR: chưa có camera")


def average(scans_obs, tol_m: float = 0.06, need: float = 0.5):
    """Gộp nhiều lần quét khi xe đứng yên: gương phải xuất hiện ở ít nhất ``need`` số lần. -> [(x, y, sáng, số lần)]"""
    G = []
    for obs in scans_obs:
        for x, y, i, *_ in obs:
            for g in G:
                if math.hypot(g[0] / g[3] - x, g[1] / g[3] - y) <= tol_m:
                    g[0] += x; g[1] += y; g[2] += i; g[3] += 1
                    break
            else:
                G.append([x, y, i, 1])
    k = max(1, len(scans_obs)) * need
    return [(g[0] / g[3], g[1] / g[3], g[2] / g[3], g[3]) for g in G if g[3] >= k]


def teach(found, side: str):
    """Gương thấy được (khung xe, xe đứng ĐÚNG chỗ nhận hàng) -> bố trí gương trong F và chỗ dừng.
    Chỉ lấy gương ở phía ``side`` của xe. Trục x = đường qua hai gương xa nhau nhất."""
    ux, uy = {"left": (0, 1), "right": (0, -1), "front": (1, 0), "rear": (-1, 0)}[side]
    P = [o for o in found if o[0] * ux + o[1] * uy > 0.05]
    if len(P) < 2:
        return {"ok": False, "detail": f"chỉ thấy {len(P)} tấm phản quang phía này", "n": len(P)}
    a, b = max(((p, q) for i, p in enumerate(P) for q in P[i + 1:]), key=lambda t: math.dist(t[0][:2], t[1][:2]))
    # nhìn từ xe vào giá, x tăng sang phải
    rx, ry = uy, -ux
    if (b[0] - a[0]) * rx + (b[1] - a[1]) * ry < 0:
        a, b = b, a
    F = ((a[0] + b[0]) / 2, (a[1] + b[1]) / 2, math.atan2(b[1] - a[1], b[0] - a[0]))      # khung F trong khung xe
    inv = inverse(F)
    pts = sorted((compose(inv, (p[0], p[1], 0.0))[:2] + (p[2],) for p in P), key=lambda q: q[0])
    pts = [q for q in pts if abs(q[1]) <= 0.25]              # điểm sáng nằm lệch hẳn khỏi mặt giá: không phải gương của giá này
    from agv_docking.station_geom import SIDE_YAW
    yaw = wrap(inv[2] - SIDE_YAW[side])
    return {"ok": True, "points": [{"id": f"M{k + 1}", "x": round(q[0], 4), "y": round(q[1], 4), "i": round(q[2], 1)} for k, q in enumerate(pts)],
            "stop": {"x_m": round(inv[0], 4), "dist_m": round(-inv[1], 4), "yaw_deg": round(math.degrees(yaw), 2)}, "n": len(pts)}
