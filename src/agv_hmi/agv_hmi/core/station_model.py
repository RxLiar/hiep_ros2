"""station_model.py (5.5.0) — ĐIỂM NHẬN HÀNG gắn vào một điểm của lộ trình: ``wp["station"]``. Thuần Python, không Qt, không ROS.

``station`` = hồ sơ của core/station_geom.py cộng ba khoá của HMI:
    map      [x, y, yaw] khung trạm F trên bản đồ (gốc đo trên mặt giá)
    use      người dùng cho dùng hay không (mặc định có)
    enabled  = use và không còn lỗi, ghi lúc lưu. True: Nav2 chỉ đưa xe tới ĐIỂM CHỜ, đoạn cuối do agv_docking chạy theo mốc.
             False: xe tới điểm như các bản trước.
Toạ độ x, y của điểm luôn là chỗ xe ĐỖ (tâm xe), để hình trên bản đồ và ACS không đổi nghĩa.
"""
from __future__ import annotations

import copy
import math
import time

from agv_hmi.core import station_geom as G


_lid: tuple = (0.0, [])


def _config_lidars() -> list:
    """Nhớ 10 giây: hình vẽ gọi liên tục, mỗi lần đọc lại tệp cấu hình thì chậm."""
    global _lid
    now = time.monotonic()
    if not _lid[0] or now - _lid[0] > 10.0:
        _lid = (now, _read_lidars())
    return _lid[1]


def _read_lidars() -> list:
    try:
        from agv_config import loader
        from agv_hmi.core.speed_config import config_robot_id
        s = loader.resolve(config_robot_id()).data["sensors"]
        return [(float(s[k]["x_m"]), float(s[k]["y_m"]), math.radians(float(s[k].get("yaw_deg") or 0.0))) for k in ("front_lidar", "rear_lidar") if s[k].get("enabled")]
    except Exception:
        return []


def body_of(profile: dict | None) -> tuple[float, float]:
    p = profile or {}
    return round(float(p.get("length_m", 1.8)) / 2, 3), round(float(p.get("width_m", 0.7)) / 2, 3)


def lidars_of(profile: dict | None) -> list:
    """[(x, y, hướng)] trên xe, lấy từ hồ sơ HMI (hai lidar riêng) hoặc agv_config (lidar đã gộp)."""
    p = profile or {}
    if p.get("lidar_mode") == "dual":
        return [(float(p.get(a + "_x_m", x)), float(p.get(a + "_y_m", 0)), math.radians(float(p.get(a + "_yaw_deg", d))))
                for a, x, d in (("lidar", .9, 0), ("lidar2", -.9, 180))]
    return _config_lidars() or [(float(p.get("lidar_x_m", .9)), float(p.get("lidar_y_m", 0)), math.radians(float(p.get("lidar_yaw_deg", 0))))]


def side_of(wp: dict, profile: dict | None = None) -> str:
    """Giá nằm phía nào của xe: theo việc băng tải của điểm, không có thì theo phía mà băng tải của xe làm được."""
    for t in wp.get("tasks") or []:
        if isinstance(t, dict) and t.get("type") == "conveyor":
            s = t.get("side") or (t.get("dock") or {}).get("side")
            if s in G.SIDE_YAW:
                return s
    from agv_hmi.core import robot_model as RM
    devs = RM.devices(profile) if profile else []
    s = (devs[0].get("sides") or ["left"])[0] if devs else "left"
    return s if s in G.SIDE_YAW else "left"


def place(st: dict, x: float, y: float, yaw: float) -> None:
    """Đặt chỗ đỗ lên bản đồ (giữ nguyên cách mốc)."""
    st["map"] = [round(v, 6) for v in G.compose((float(x), float(y), float(yaw)), G.inverse(G.stop_pose(st)))]


def has_map(st) -> bool:
    m = (st or {}).get("map")
    return isinstance(m, (list, tuple)) and len(m) == 3


def on_map(st: dict, pose):
    return G.compose(tuple(float(v) for v in st["map"]), pose)


def stop_on_map(st: dict): return on_map(st, G.stop_pose(st))
def wait_on_map(st: dict): return on_map(st, G.entry_start(st))
def exit_on_map(st: dict): return on_map(st, G.chain(st["exit"], G.stop_pose(st)))


def create(wp: dict, yaw: float, profile: dict | None = None) -> dict:
    """Hồ sơ mới cho điểm chưa có: mặc định theo xe và phía giá, đường vào ra đủ chỗ quay đầu."""
    st = G.default_station(side_of(wp, profile))
    hl, hw = body_of(profile)
    st["stop"]["dist_m"] = round((hw if st["side"] in ("left", "right") else hl) + 0.25, 2)
    st = G.fit_paths(st, hl, hw)
    st["use"], st["enabled"], st["body"] = True, False, [hl, hw]
    place(st, wp["x"], wp["y"], yaw)
    return st


def load(wp: dict, yaw: float, profile: dict | None = None) -> dict:
    if not isinstance(wp.get("station"), dict):
        return create(wp, yaw, profile)
    st = G.normalize(wp["station"])
    st["use"], st["body"] = bool(st.get("use", True)), list(body_of(profile))
    if not has_map(st):
        place(st, wp["x"], wp["y"], yaw)
    return st


def problems(st: dict, profile: dict | None = None) -> list:
    hl, hw = body_of(profile) if profile else (st.get("body") or [0.9, 0.35])
    return G.problems(st, hl, hw, lidars_of(profile) if profile else None)


def errors(st: dict, profile: dict | None = None) -> list:
    return [p for p in problems(st, profile) if p[1] == "error"]


def store(wp: dict, st: dict, profile: dict | None = None) -> bool:
    """Ghi vào điểm; x, y, hướng của điểm = chỗ đỗ. Trả về: chạy được chưa."""
    st = copy.deepcopy(st)
    st["enabled"] = bool(st.get("use", True)) and not errors(st, profile)
    wp["station"] = st
    x, y, a = stop_on_map(st)
    wp["x"], wp["y"], wp["heading"] = round(x, 4), round(y, 4), round(math.degrees(a), 2)
    return st["enabled"]


def of(wp: dict):
    """Hồ sơ đang DÙNG của điểm, None nếu điểm chạy theo cách cũ."""
    st = wp.get("station")
    return st if isinstance(st, dict) and st.get("enabled") and has_map(st) else None


def for_robot(st: dict) -> dict:
    """Phần gửi cho agv_docking (bỏ khoá chỉ HMI dùng)."""
    return {k: copy.deepcopy(v) for k, v in st.items() if k not in ("use", "enabled", "trial")}


def shift_stop(st: dict, dx_m: float = 0.0, dy_m: float = 0.0, dyaw_deg: float = 0.0) -> None:
    """Dời chỗ đỗ so với mốc; mốc đứng yên trên bản đồ. dy + = ra xa giá."""
    s = st["stop"]
    s["x_m"] = round(float(s["x_m"]) + dx_m, 4)
    s["dist_m"] = round(max(0.05, float(s["dist_m"]) + dy_m), 4)
    s["yaw_deg"] = round(float(s["yaw_deg"]) + dyaw_deg, 2)


def apply_scan(st: dict, result: dict, pose=None) -> bool:
    """Kết quả scan_mirrors: xe đang đứng ĐÚNG chỗ nhận hàng -> bố trí gương và chỗ đỗ."""
    if not result.get("ok") or not result.get("points"):
        return False
    st["landmark"]["type"] = "reflectors"
    st["landmark"]["points"] = [dict(p) for p in result["points"]]
    xs = [abs(float(p["x"])) for p in result["points"]]
    st["landmark"]["half_width_m"] = round(max(xs) + 0.10, 2)
    st["stop"].update({k: float(result["stop"][k]) for k in ("x_m", "dist_m", "yaw_deg")})
    m = result.get("map_pose") or pose                       # node vừa mở chưa có vị trí bản đồ thì dùng vị trí HMI đang biết
    if isinstance(m, (list, tuple)) and len(m) == 3:
        place(st, *m)
    return True


def add_points(st: dict, extra: list) -> int:
    """5.5.1: thêm các tấm phản quang [x, y] mà xe vừa thấy; đánh số lại từ trái sang phải."""
    P = st["landmark"]["points"]
    P += [{"id": "", "x": round(float(e[0]), 4), "y": round(float(e[1]), 4)} for e in extra]
    P.sort(key=lambda m: float(m["x"]))
    for i, m in enumerate(P):
        m["id"] = f"M{i + 1}"
    st["landmark"]["half_width_m"] = round(max([float(st["landmark"].get("half_width_m") or 0)] + [abs(float(m["x"])) + 0.10 for m in P]), 2)
    return len(extra)


def apply_live(st: dict, pose) -> None:
    """Xe đang đứng ở ``pose`` (khung F, đo theo mốc) -> lấy làm chỗ đỗ, mốc giữ nguyên."""
    st["stop"]["x_m"], st["stop"]["dist_m"] = round(float(pose[0]), 4), round(abs(float(pose[1])), 4)
    st["stop"]["yaw_deg"] = round(math.degrees(G.wrap(float(pose[2]) - G.SIDE_YAW[st["side"]])), 2)


def set_side(st: dict, side: str, profile: dict | None = None) -> dict:
    """Đổi phía giá: gương và chỗ đỗ trên bản đồ giữ nguyên, đường vào ra và khoảng cách đặt lại theo phía mới."""
    x, y, a = stop_on_map(st)
    new = G.default_station(side)
    hl, hw = body_of(profile)
    new["stop"]["dist_m"] = round((hw if side in ("left", "right") else hl) + 0.25, 2)
    for k in ("landmark", "tol", "require_ready", "use"):
        if k in st:
            new[k] = copy.deepcopy(st[k])
    new = G.fit_paths(new, hl, hw)
    new["body"], new["enabled"] = [hl, hw], False
    place(new, x, y, a)
    return new


ENTRY_KINDS = ("straight", "curve")


def preset_entry(st: dict, kind: str, half_len: float, half_w: float) -> dict:
    """Đường vào dựng sẵn: chạy thẳng dọc giá, hoặc lượn chữ S từ làn ngoài vào sát giá."""
    st = copy.deepcopy(st)
    base = G.default_station(st["side"])["entry"]
    if kind == "curve" and st["side"] in ("left", "right"):
        d = 0.6 if st["side"] == "left" else -0.6
        base = [{"kind": "shift", "length": 1.8, "side": d, "speed": 0.20}, {"kind": "straight", "dist": 0.3, "speed": 0.15}, base[-1]]
    st["entry"] = base
    return G.fit_paths(st, half_len, half_w) if base[0]["kind"] == "straight" else st


def map_shape(wp: dict):
    """Vẽ trên bản đồ chung: đường vào, đường ra, thân xe lúc đỗ (khung bản đồ). None nếu điểm không dùng."""
    st = of(wp)
    if st is None:
        return None
    def line(segs, p):
        pts = [on_map(st, p)[:2]]
        for s in segs:
            pts += [on_map(st, q[:3])[:2] for q in G.sample(s, p, 0.1)[1:]] if s["kind"] in G.MOVES else []
            p = G.advance(p, s)
        return pts
    hl, hw = st.get("body") or (0.9, 0.35)
    return {"entry": line(st["entry"], G.entry_start(st)), "exit": line(st["exit"], G.stop_pose(st)),
            "body": G.corners(stop_on_map(st), hl, hw), "mirrors": [on_map(st, (float(m["x"]), float(m["y"]), 0.0))[:2] for m in st["landmark"]["points"]]}


def standing_in(wps: list, pose):
    """Hồ sơ của điểm nhận hàng mà xe ĐANG nằm trong giá (vừa quét gương xong, hoặc lần trước bị dừng giữa chừng). None nếu không.
    Xe sát giá thì Nav2 không quay đầu được, nên phải chạy đường ra trước."""
    if pose is None:
        return None
    for w in wps:
        st = of(w)
        if st:
            p = G.compose(G.inverse(tuple(float(v) for v in st["map"])), tuple(pose))
            if G.inside(st, p, *(st.get("body") or (0.9, 0.35))) and G.leave_at(st, p) is not None:      # 5.5.1: chỗ nào trên đường vào, ra cũng được
                return st
    return None


def travel_points(wps: list) -> list:
    """[(tới, rời)] của từng điểm theo đường Nav2 chạy: điểm có hồ sơ thì tới ĐIỂM CHỜ và rời ở cuối đường ra."""
    out = []
    for w in wps:
        st = of(w)
        p = (float(w["x"]), float(w["y"]))
        out.append((wait_on_map(st)[:2], exit_on_map(st)[:2]) if st else (p, p))
    return out


# ------------------------------------------------------------------------------------------------ chạy thử
def trial_waypoints(wp: dict, st: dict, n: int, profile: dict | None = None) -> list:
    """n lần vào ra liên tiếp ở cùng một điểm, không làm việc gì (không chạy băng tải)."""
    w = {k: copy.deepcopy(v) for k, v in wp.items() if k in ("name", "type", "node")}
    w.update(x=wp["x"], y=wp["y"], tasks=[])
    store(w, {**st, "use": True}, profile)
    return [{**copy.deepcopy(w), "label": str(i + 1)} for i in range(max(1, int(n)))]


def trial_summary(rows: list, tol: dict) -> dict:
    """rows: result của agv_docking từng lần, None = lần hỏng. -> số lần đạt, lệch lớn nhất, trung bình, số bù gợi ý."""
    ok = [r for r in rows if r]
    out = {"n": len(rows), "ok": len(ok), "pass": False, "bias": None}
    if not ok:
        return out
    for k in ("x_mm", "y_mm", "yaw_deg"):
        v = [float(r.get(k, 0.0)) for r in ok]
        out[k] = (max(v, key=abs), sum(v) / len(v), max(v) - min(v))
    out["pass"] = len(ok) == len(rows) and all(abs(out[k][0]) <= float(tol[k]) for k in ("x_mm", "y_mm", "yaw_deg"))
    if len(ok) >= 3:                                         # lệch đều một phía mới gợi ý bù; lệch lung tung thì bù không giúp
        b = {k: round(-out[k][1], 1) for k in ("x_mm", "y_mm") if abs(out[k][1]) >= 2.0 and out[k][2] <= abs(out[k][1]) * 1.5}
        out["bias"] = b or None
    return out
