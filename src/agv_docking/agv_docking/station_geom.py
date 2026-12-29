"""station_geom.py (5.5.0) — hình học của ĐIỂM NHẬN HÀNG. Thuần Python.

FILE NÀY CÓ HAI BẢN GIỐNG HỆT: agv_docking/agv_docking/ (xe chạy) và agv_hmi/agv_hmi/core/ (HMI vẽ). Sửa một bản thì chép sang bản kia,
test so từng byte.

Khung trạm F (nhìn từ trên xuống, giá hàng nằm phía TRÊN hình):
    gốc = chính giữa hai gương ngoài cùng (giá phẳng: giữa mặt giá), trục x chạy dọc mặt giá sang phải, trục y đi VÀO trong giá.
    Xe đứng trước giá nên luôn có y âm. Người dùng nhập ``dist_m`` = khoảng cách mặt giá -> tâm xe (số dương).
``side`` = giá nằm phía nào của xe -> hướng xe khi đỗ: trái 0°, phải 180°, đầu xe 90°, đuôi xe -90°; ``yaw_deg`` cộng thêm.
Tư thế = (x, y, yaw) mét, rad.
"""
from __future__ import annotations

import copy
import math

SIDE_YAW = {"left": 0.0, "right": math.pi, "front": math.pi / 2, "rear": -math.pi / 2}
MOVES = ("straight", "arc", "shift", "track")                # đoạn có chạy; track = bám mốc
KINDS = MOVES + ("rotate", "wait")
LANDMARKS = ("reflectors", "surface", "qr")
TURN_GAP = 0.25                                             # hở tối thiểu quanh vòng quay của xe: đệm Nav2 5 cm + ô bản đồ + dự phòng
V_MAX, V_TRACK_MAX, W_MAX = 0.30, 0.15, 0.5
LIMITS = {"dist": (0.05, 5.0), "radius": (0.4, 10.0), "angle": (-180.0, 180.0), "length": (0.4, 5.0), "side": (-2.0, 2.0),
          "seconds": (0.0, 120.0)}


def wrap(a: float) -> float:
    return math.atan2(math.sin(a), math.cos(a))


def compose(a, b):
    """a ∘ b: tư thế b cho trong khung a -> khung của a."""
    c, s = math.cos(a[2]), math.sin(a[2])
    return (a[0] + c * b[0] - s * b[1], a[1] + s * b[0] + c * b[1], wrap(a[2] + b[2]))


def inverse(a):
    c, s = math.cos(a[2]), math.sin(a[2])
    return (-c * a[0] - s * a[1], s * a[0] - c * a[1], wrap(-a[2]))


def default_station(side: str = "left") -> dict:
    """Mặc định an toàn: chạy thẳng dọc giá rồi bám mốc, không lùi (giá phía đuôi xe thì bắt buộc lùi)."""
    end = side in ("front", "rear")
    rev = side == "rear"
    st = {"version": 1, "side": side,
          "landmark": {"type": "reflectors", "points": [], "ratio": 3.0, "width_m": 0.08, "half_width_m": 1.0, "qr_id": ""},
          "stop": {"x_m": 0.0, "dist_m": 1.3 if end else 0.65, "yaw_deg": 0.0},
          "entry": [{"kind": "straight", "dist": 0.5 if end else 0.8, "speed": 0.20}, {"kind": "track", "dist": 0.6 if end else 0.8, "speed": 0.08}],
          "exit": [{"kind": "straight", "dist": 1.1 if end else 1.2, "speed": 0.15}],
          "tol": {"x_mm": 10.0, "y_mm": 10.0, "yaw_deg": 0.5, "retries": 2},
          "require_ready": False}
    if end:                                                  # vào bằng đầu thì chỉ ra được bằng cách ngược lại
        for s in st["entry"]:
            s["reverse"] = rev
        st["exit"][0]["reverse"] = not rev
    return st


def normalize(st: dict | None, side: str = "left") -> dict:
    """Bổ sung phần thiếu theo mặc định, giữ nguyên phần người dùng đã đặt."""
    st = copy.deepcopy(st) if isinstance(st, dict) else {}
    side = st.get("side") if st.get("side") in SIDE_YAW else side
    d = default_station(side)
    for k in ("landmark", "stop", "tol"):
        d[k].update({a: b for a, b in (st.get(k) or {}).items() if b is not None})
    for k in ("entry", "exit"):
        if isinstance(st.get(k), list) and (st[k] or k == "exit"):
            d[k] = [s for s in st[k] if isinstance(s, dict) and s.get("kind") in KINDS]
    for k, v in st.items():
        d.setdefault(k, v)
    d["require_ready"] = bool(st.get("require_ready", d["require_ready"]))
    return d


def stop_pose(st: dict):
    s = st["stop"]
    return (float(s["x_m"]), -abs(float(s["dist_m"])), wrap(SIDE_YAW[st["side"]] + math.radians(float(s["yaw_deg"]))))


def _parts(seg: dict):
    """[(chiều dài, độ cong)] của đoạn (đi tới; đoạn lùi đảo dấu quãng ở _dir)."""
    k = seg["kind"]
    if k in ("straight", "track"):
        return [(abs(float(seg.get("dist", 0.0))), 0.0)]
    if k == "arc":
        r, a = abs(float(seg.get("radius", 1.0))), math.radians(float(seg.get("angle", 0.0)))
        return [(r * abs(a), math.copysign(1.0 / r, a))] if abs(a) > 1e-6 and r > 1e-6 else []
    if k == "shift":                                         # chữ S: hai cung bằng nhau, đi được length và lệch side (+ = sang trái)
        L, D = abs(float(seg.get("length", 1.0))), float(seg.get("side", 0.0))
        if L < 1e-6:
            return []
        if abs(D) < 1e-6:
            return [(L, 0.0)]
        th = 2.0 * math.atan(abs(D) / L)
        r = L / (2.0 * math.sin(th))
        c = math.copysign(1.0 / r, D)
        return [(r * th, c), (r * th, -c)]
    return []


def direction(seg: dict) -> int:
    return -1 if seg.get("reverse") else 1


def _along(p, s: float, k: float, d: int):
    """Đi quãng s với độ cong k; d = -1: lùi. Độ cong k tính theo chiều TIẾN của quãng đi (+ = lệch sang trái thân xe khi tiến)."""
    q = d * s
    if abs(k) < 1e-9:
        return compose(p, (q, 0.0, 0.0))
    k = k * d if d < 0 else k                                # lùi: "sang trái" vẫn là bên trái thân xe
    a = k * q
    return compose(p, (math.sin(a) / k, (1.0 - math.cos(a)) / k, a))


def advance(p, seg: dict):
    """Tư thế sau khi chạy hết đoạn."""
    if seg["kind"] == "rotate":
        return (p[0], p[1], wrap(p[2] + math.radians(float(seg.get("angle", 0.0)))))
    for s, k in _parts(seg):
        p = _along(p, s, k, direction(seg))
    return p


def seg_length(seg: dict) -> float:
    return sum(s for s, _ in _parts(seg))


def chain(segs: list, p=(0.0, 0.0, 0.0)):
    for s in segs:
        p = advance(p, s)
    return p


def entry_start(st: dict):
    """Điểm chờ (khung F): đường vào luôn kết thúc ĐÚNG chỗ dừng, nên điểm chờ tính ngược từ chỗ dừng."""
    return compose(stop_pose(st), inverse(chain(st["entry"])))


def sample(seg: dict, p, step: float = 0.02):
    """[(x, y, yaw, độ cong có dấu theo hướng đi, quãng đã đi)] dọc đoạn, gồm cả hai đầu."""
    out, done, d = [(*p, 0.0, 0.0)], 0.0, direction(seg)
    for s, k in _parts(seg):
        n = max(1, int(math.ceil(s / step)))
        for i in range(1, n + 1):
            q = _along(p, s * i / n, k, d)
            out.append((*q, k * d if d < 0 else k, done + s * i / n))
        p = _along(p, s, k, d)
        done += s
    return out


def corners(p, half_len: float, half_w: float):
    return [compose(p, (a * half_len, b * half_w, 0.0))[:2] for a, b in ((1, 1), (1, -1), (-1, -1), (-1, 1))]


def clearance(st: dict, segs: list, start, half_len: float, half_w: float) -> float:
    """Khoảng hở nhỏ nhất giữa thân xe và mặt giá khi chạy các đoạn. Âm = quẹt vào giá."""
    hw = max([float(st["landmark"].get("half_width_m") or 1.0)] + [abs(float(q["x"])) + 0.1 for q in st["landmark"]["points"]])
    best, p = 9.9, start
    for seg in segs:
        pts = [q[:3] for q in sample(seg, p, 0.05)]
        if seg["kind"] == "rotate":
            a = math.radians(float(seg.get("angle", 0.0)))
            pts = [(p[0], p[1], p[2] + a * i / 12) for i in range(13)]
        for q in pts:
            c = corners(q, half_len, half_w)
            for i in range(4):
                (x0, y0), (x1, y1) = c[i], c[(i + 1) % 4]
                for t in (0.0, 0.25, 0.5, 0.75):
                    x, y = x0 + (x1 - x0) * t, y0 + (y1 - y0) * t
                    if abs(x) <= hw:
                        best = min(best, -y)
        p = advance(p, seg)
    return best


def turn_room(st: dict, p, half_len: float, half_w: float) -> float:
    """Khoảng hở với giá khi xe quay một vòng tại chỗ ở tư thế p (Nav2 có thể quay xe ở điểm chờ và sau khi ra). Âm = quẹt."""
    hw = max([float(st["landmark"].get("half_width_m") or 1.0)] + [abs(float(q["x"])) + 0.1 for q in st["landmark"]["points"]])
    return math.hypot(max(0.0, abs(p[0]) - hw), min(0.0, p[1])) - math.hypot(half_len, half_w)


def leave_at(st: dict, p, max_off: float = 0.25, max_yaw: float = math.radians(20)):
    """5.5.1: xe đang nằm đâu đó trong giá -> đường ra bắt đầu ngay từ chỗ đó: (các đoạn, đoạn thứ mấy, đầu đoạn, mẫu thứ mấy). None = xe lệch quá, phải lái tay.
    Vào tiến và ra tiến thì xe đi nốt đường vào rồi ra luôn, không lùi. Vào bằng đầu thì đường ra chính là đường vào chạy ngược."""
    ex = [s for s in st["exit"] if s["kind"] in MOVES or s["kind"] == "rotate"]
    parts = [(ex, stop_pose(st))]
    en = list(st["entry"])
    while en and en[-1]["kind"] == "wait":
        en.pop()
    tail = []                                                # phần cuối đường vào chạy liền một mạch, cùng chiều với đường ra
    for s in reversed(en):
        if s["kind"] == "wait":
            continue
        if s["kind"] not in MOVES or not ex or ex[0]["kind"] not in MOVES or direction(s) != direction(ex[0]):
            break
        tail.insert(0, {**s, "kind": "straight" if s["kind"] == "track" else s["kind"]})
    if tail:
        parts.append((tail + ex, compose(stop_pose(st), inverse(chain(tail)))))
    best = None
    for segs, q in parts:
        for k, s in enumerate(segs):
            if s["kind"] in MOVES:
                for i, a in enumerate(sample(s, q)):
                    e = compose(inverse(a[:3]), p)
                    if abs(e[2]) <= max_yaw and abs(e[1]) <= max_off:
                        d = math.hypot(e[0], e[1])
                        if best is None or d < best[0] - 1e-9:
                            best = (d, segs, k, q, i)
            q = advance(q, s)
    return best[1:] if best is not None and best[0] <= max_off else None


def inside(st: dict, p, half_len: float, half_w: float) -> bool:
    """Xe ở p sát giá tới mức không quay đầu được: Nav2 không tự đưa ra được, phải chạy đường ra."""
    return turn_room(st, p, half_len, half_w) < 0.08 and p[1] < 0.0


def fit_paths(st: dict, half_len: float, half_w: float) -> dict:
    """Kéo dài đoạn THẲNG đầu đường vào / cuối đường ra vừa đủ để xe quay đầu được ở điểm chờ và sau khi ra. Không rút ngắn, không đụng đoạn khác."""
    st = copy.deepcopy(st)
    for key, i in (("entry", 0), ("exit", -1)):
        if not st[key] or st[key][i]["kind"] != "straight":
            continue
        for _ in range(60):
            p = entry_start(st) if key == "entry" else chain(st["exit"], stop_pose(st))
            if turn_room(st, p, half_len, half_w) >= TURN_GAP or float(st[key][i].get("dist", 0)) >= LIMITS["dist"][1]:
                break
            st[key][i]["dist"] = round(float(st[key][i].get("dist", 0)) + 0.05, 2)
    return st


def mirror_view(st: dict, pose, lidars: list, fov_deg: float = 270.0) -> dict:
    """{id gương: góc tới nhỏ nhất (độ) từ một lidar nhìn thấy nó} khi xe ở ``pose``. 0° = nhìn thẳng góc. Thiếu id = không lidar nào thấy.
    lidars: [(x, y, yaw)] trên xe. Gương phẳng dán trên mặt giá: quá 60° thì sáng yếu và ít điểm."""
    out = {}
    for m in st["landmark"]["points"]:
        for l in lidars:
            L = compose(pose, l)
            dx, dy = float(m["x"]) - L[0], float(m["y"]) - L[1]
            if dy <= 0.02 or abs(wrap(math.atan2(dy, dx) - L[2])) > math.radians(fov_deg / 2):
                continue
            a = math.degrees(math.atan2(abs(dx), dy))
            out[m["id"]] = min(out.get(m["id"], 999.0), a)
    return out


def problems(st: dict, half_len: float = 0.9, half_w: float = 0.35, lidars: list | None = None) -> list:
    """[(mục, mức, mã, số liệu)]; mục = khoá của cây cài đặt, mức = "error" (không cho chạy) | "warn"."""
    out, L = [], st["landmark"]
    add = lambda sec, lvl, code, *a: out.append((sec, lvl, code, a))      # noqa: E731
    if L["type"] == "qr":
        add("qr", "error", "qr_no_camera")
    elif L["type"] == "reflectors":
        n = len(L["points"])
        if n < 2:
            add("mirrors", "error", "mirrors_few", n)
        else:
            if n == 2:
                add("mirrors", "warn", "mirrors_two")
            xs = sorted(float(q["x"]) for q in L["points"])
            gaps = [b - a for a, b in zip(xs, xs[1:])]
            if min(gaps) < 0.15:
                add("mirrors", "error", "mirrors_close")
            elif n >= 3 and max(gaps) - min(gaps) < 0.10:
                add("mirrors", "warn", "mirrors_even")
            if lidars:
                ok = [k for k, a in mirror_view(st, stop_pose(st), lidars).items() if a <= 60.0]
                if len(ok) < 2:
                    add("mirrors", "warn", "mirrors_view", len(ok))
    hs = half_w if st["side"] in ("left", "right") else half_len
    gap = abs(float(st["stop"]["dist_m"])) - hs
    if gap <= 0.02:
        add("stop", "error", "stop_hits", gap)
    elif gap < 0.10:
        add("stop", "warn", "stop_tight", gap)
    if not st["entry"] or st["entry"][-1]["kind"] != "track" or sum(s["kind"] == "track" for s in st["entry"]) != 1:
        add("entry", "error", "entry_track_last")
    elif float(st["entry"][-1].get("dist", 0)) < 0.3:
        add("entry", "warn", "entry_track_short")
    if any(s["kind"] == "track" for s in st["exit"]):
        add("exit", "error", "exit_track")
    if not any(s["kind"] in MOVES for s in st["exit"]):
        add("exit", "error", "exit_empty")
    for key, segs, start in (("entry", st["entry"], entry_start(st)), ("exit", st["exit"], stop_pose(st))):
        for i, s in enumerate(segs):
            for f, (lo, hi) in LIMITS.items():
                if f in s and not lo <= float(s[f]) <= hi:
                    add(key, "error", "seg_range", i + 1)
        c = clearance(st, segs, start, half_len, half_w)
        if c <= 0.0:
            add(key, "error", "path_hits", c)
        elif c < min(0.10, gap - 0.01):
            add(key, "warn", "path_tight", c)
        else:
            r = turn_room(st, start if key == "entry" else chain(segs, start), half_len, half_w)
            if r < TURN_GAP:
                add(key, "warn", "turn_room", r)
        if any(s.get("reverse") for s in segs) and st["side"] in ("left", "right"):
            add(key, "warn", "reverse")
    t = st["tol"]
    if min(float(t["x_mm"]), float(t["y_mm"])) < 3.0 or float(t["yaw_deg"]) < 0.2:
        add("tol", "warn", "tol_tight")
    return out
