"""Mô hình điểm (waypoint) có LOẠI + NÚT dùng lại — thuần Python (không Qt, không ROS).

Lộ trình vẫn là danh sách tuyến tính các "lượt ghé" (visit) như cũ:
    {label, x, y, tasks, name?, station_id?}
nên MainWindow / order_builder / ExecMirror / routes_page không phải đổi.
4.15 chỉ THÊM hai khoá tuỳ chọn:

  type : junction | work | charge | home | end
  node : id của NÚT. Nhiều lượt ghé có cùng ``node`` = cùng một nút trên map
         (vd. C -> A -> B -> A: lượt 2 và lượt 4 cùng node "n2", KHÔNG cần đặt thêm waypoint).

Quy ước dùng chung cho mọi lượt ghé của một nút: x, y, name, type, station_id.
Riêng ``tasks`` là của từng lượt ghé (ghé lần 1 bốc hàng, lần 2 chỉ đi qua...).
Nút giao (junction) là điểm đi qua: không có task.
"""
from __future__ import annotations

import copy
import math
from typing import Optional

from agv_hmi.core import station_model as SM

JUNCTION, WORK, CHARGE, HOME, END = "junction", "work", "charge", "home", "end"
ELEVATOR = "elevator"          # 4.19: cửa thang máy (điểm robot chờ trước thang; ACS điều phối thang ở 4.21)

# thứ tự hiển thị trong combo chọn loại (END không chọn tay: dùng nút "Thêm điểm kết thúc")
PICKABLE = (JUNCTION, WORK, CHARGE, HOME, ELEVATOR)
NO_TASK_TYPES = (JUNCTION, ELEVATOR)   # điểm chỉ đi qua / chờ: không gắn task
ALL_TYPES = PICKABLE + (END,)
DEFAULT_TYPE = WORK            # route cũ / điểm không khai báo => hành vi như trước (có thể gắn task)

# khoá thuộc về NÚT (đồng bộ giữa các lượt ghé cùng node)
NODE_KEYS = ("x", "y", "name", "type", "station_id", "station")          # 5.5: "station" = cài đặt nhận hàng của nút


def is_end(wp: dict) -> bool:
    return str(wp.get("label", "")) == "E" or wp.get("type") == END


def type_of(wp: dict) -> str:
    """Loại của một lượt ghé; suy ra cho dữ liệu cũ."""
    t = str(wp.get("type", "") or "")
    if t in ALL_TYPES:
        return t
    if str(wp.get("label", "")) == "E":
        return END
    return DEFAULT_TYPE


def allows_tasks(wp_or_type) -> bool:
    t = wp_or_type if isinstance(wp_or_type, str) else type_of(wp_or_type)
    return t not in NO_TASK_TYPES


def next_node_id(wps: list[dict]) -> str:
    """Id nút mới, không trùng id đang có (n1, n2, ...)."""
    used = set()
    for w in wps:
        s = str(w.get("node", "") or "")
        if s.startswith("n") and s[1:].isdigit():
            used.add(int(s[1:]))
    k = 1
    while k in used:
        k += 1
    return f"n{k}"


def normalize(wps: list[dict]) -> list[dict]:
    """Bổ sung ``type`` và ``node`` cho dữ liệu cũ (sửa tại chỗ, trả về chính danh sách).

    Route cũ: mỗi điểm là một nút riêng (không tự gộp theo toạ độ — người dùng chưa từng
    có khái niệm "cùng nút" nên không đoán).
    """
    for w in wps:
        w["type"] = type_of(w)
        if w["type"] in NO_TASK_TYPES:
            w["tasks"] = []
        elif "tasks" not in w or not isinstance(w.get("tasks"), list):
            w["tasks"] = []
    for w in wps:
        n = str(w.get("node", "") or "")
        # E luôn là nút riêng; node trùng giữa các điểm khác là lượt ghé lại (hợp lệ)
        w["node"] = "" if (is_end(w) or not n) else n
    for w in wps:
        if not w["node"]:
            w["node"] = next_node_id(wps)
    return wps


def visits_of(wps: list[dict], node: str) -> list[int]:
    return [i for i, w in enumerate(wps) if w.get("node") == node]


def first_visit(wps: list[dict], node: str) -> int:
    v = visits_of(wps, node)
    return v[0] if v else -1


def node_title_label(wps: list[dict], idx: int) -> str:
    """Nhãn của LƯỢT ĐẦU của nút chứa wps[idx] — dùng cho tên mặc định ("Điểm 1")."""
    f = first_visit(wps, wps[idx].get("node", ""))
    return str(wps[f if f >= 0 else idx].get("label", "?"))


def is_revisit(wps: list[dict], idx: int) -> bool:
    return first_visit(wps, wps[idx].get("node", "")) != idx


def sync_node(wps: list[dict], idx: int, keys=NODE_KEYS) -> None:
    """Sao các thuộc tính của NÚT từ wps[idx] sang mọi lượt ghé cùng node."""
    src = wps[idx]
    for w in wps:
        if w is src or w.get("node") != src.get("node") or is_end(w):
            continue
        for k in keys:
            if k in src:
                w[k] = src[k]
            else:
                w.pop(k, None)
        if w.get("type") in NO_TASK_TYPES:
            w["tasks"] = []


def make_visit(src: dict, label: str) -> dict:
    """Lượt ghé mới tới cùng nút với ``src`` (không có task)."""
    v = {"label": label, "x": src["x"], "y": src["y"], "name": src.get("name", ""),
         "type": type_of(src), "node": src["node"], "tasks": []}
    if src.get("station_id"):
        v["station_id"] = src["station_id"]
    if src.get("station"):                       # 5.5: ghé lại giá hàng thì vẫn vào theo mốc, không để Nav2 lao thẳng tới giá
        v["station"] = copy.deepcopy(src["station"])
    return v


def make_node(wps: list[dict], x: float, y: float, typ: str = DEFAULT_TYPE, label: str = "") -> dict:
    typ = typ if typ in PICKABLE else DEFAULT_TYPE
    return {"label": label, "name": "", "x": float(x), "y": float(y),
            "type": typ, "node": next_node_id(wps), "tasks": []}


def insert_pos(wps: list[dict]) -> int:
    """Vị trí chèn lượt mới: trước điểm kết thúc E (E luôn cuối)."""
    return len(wps) - 1 if wps and is_end(wps[-1]) else len(wps)


def relabel(wps: list[dict]) -> None:
    n = 1
    for w in wps:
        if not is_end(w):
            w["label"] = str(n)
            n += 1
        else:
            w["label"] = "E"


def find_node_near(wps: list[dict], wx: float, wy: float, radius: float) -> int:
    """Chỉ số lượt ghé GẦN NHẤT trong bán kính (bỏ qua điểm E); -1 nếu không có.

    Nhiều lượt cùng nút => trả về lượt đầu tiên của nút đó.
    """
    best, best_d = -1, radius
    for i, w in enumerate(wps):
        if is_end(w):
            continue
        d = math.hypot(w["x"] - wx, w["y"] - wy)
        if d < best_d:
            best, best_d = i, d
    if best < 0:
        return -1
    f = first_visit(wps, wps[best].get("node", ""))
    return f if f >= 0 else best


def append_click(wps: list[dict], wx: float, wy: float, new_type: str, radius: float):
    """Xử lý một cú click ở chế độ "thêm / đi lại".

    Trả về (hành động, chỉ số lượt vừa thêm hoặc lượt đang đứng):
      "new"     — tạo nút mới, đã chèn vào wps
      "revisit" — ghé lại nút có sẵn, đã chèn vào wps
      "same"    — nút này chính là lượt ngay trước vị trí chèn (không thêm)
    """
    pos = insert_pos(wps)
    hit = find_node_near(wps, wx, wy, radius)
    if hit >= 0:
        node = wps[hit]["node"]
        if pos > 0 and wps[pos - 1].get("node") == node:
            return "same", pos - 1
        wps.insert(pos, make_visit(wps[hit], ""))
        relabel(wps)
        return "revisit", pos
    wps.insert(pos, make_node(wps, wx, wy, new_type))
    relabel(wps)
    return "new", pos


def set_node_type(wps: list[dict], idx: int, typ: str) -> int:
    """Đổi loại cho cả nút; trả số task bị xoá (khi chuyển sang junction)."""
    if typ not in PICKABLE or is_end(wps[idx]):
        return 0
    cleared = 0
    node = wps[idx].get("node")
    for w in wps:
        if w.get("node") == node and not is_end(w):
            w["type"] = typ
            if typ in NO_TASK_TYPES:
                cleared += len(w.get("tasks") or [])
                w["tasks"] = []
    return cleared


def tasks_that_would_be_lost(wps: list[dict], idx: int) -> int:
    node = wps[idx].get("node")
    return sum(len(w.get("tasks") or []) for w in wps if w.get("node") == node and not is_end(w))


def route_length(wps: list[dict]) -> float:
    pts = [w for w in wps if not is_end(w)]
    return sum(math.hypot(b["x"] - a["x"], b["y"] - a["y"]) for a, b in zip(pts, pts[1:]))


def summary(wps: list[dict]) -> dict:
    """Thống kê cho nhãn tóm tắt: số lượt ghé, số nút, số nút giao."""
    body = [w for w in wps if not is_end(w)]
    nodes = {w.get("node") for w in body}
    junc = {w.get("node") for w in body if type_of(w) == JUNCTION}
    return {"visits": len(body), "nodes": len(nodes), "junctions": len(junc),
            "revisits": len(body) - len(nodes)}


def clone(wps: list[dict]) -> list[dict]:
    return copy.deepcopy(wps)


def pass_through_params(wp: dict) -> Optional[dict]:
    """params thêm vào step NAVIGATE của nút giao (executive hiện bỏ qua khoá lạ)."""
    if type_of(wp) == JUNCTION:
        return {"pass_through": True, "straight": True}
    return None


MAX_PATH_POINTS = 64


def compact_path(wps: list[dict], limit: int = MAX_PATH_POINTS) -> list[list]:
    """Đường đi gọn để gửi lên Fleet: [[x, y, label, name, type, node], ...] (làm tròn 3 số lẻ, tên ≤ 24 ký tự).

    Quá ``limit`` điểm thì cắt phần đuôi (Fleet chỉ để xem, robot vẫn chạy đủ).
    """
    out: list[list] = []
    for i, w in enumerate(wps or []):
        if i >= limit:
            break
        try:
            out.append([round(float(w.get("x", 0.0)), 3), round(float(w.get("y", 0.0)), 3),
                        str(w.get("label", i + 1))[:6], str(w.get("name", "") or "")[:24],
                        type_of(w), str(w.get("node", "") or "")[:12]])
        except (TypeError, ValueError):
            continue
    return out


# ---------------------------------------------------------------------------------------------------------- 4.23
# HƯỚNG ROBOT TẠI ĐIỂM + ĐIỂM ĐI QUA
# Quy ước (REP-103, giống Nav2/RViz): 0° = đầu robot nhìn sang PHẢI trên bản đồ HMI (trục +X của map),
# 90° = nhìn LÊN trên, góc dương = quay TRÁI (ngược chiều kim đồng hồ), -90° = nhìn XUỐNG.
#   wp["heading"]  None/không có = TỰ ĐỘNG; số (độ) = CỐ ĐỊNH
#   wp["stop"]     None/không có = tự suy ra (xem stops_at); True/False = người dùng chọn
STOP_TYPES = (CHARGE, HOME, ELEVATOR, END)


def heading_deg(wp: dict) -> Optional[float]:
    h = wp.get("heading")
    try:
        return None if h is None or h == "" else float(h)
    except (TypeError, ValueError):
        return None


def lane_settings() -> dict:
    """4.28: đi theo làn (prefs). lane: đường thẳng giữa các điểm (mặc định BẬT); gặp vật cản thì dừng chờ.
    bypass_s: chờ bao lâu thì cho lách (0 = không lách); give_up_s: chờ bao lâu thì báo kẹt (0 = chờ mãi)."""
    try:
        from agv_hmi.core import prefs
        g = prefs.get
        lane_on = g("route_lane")
        return {"lane": True if lane_on is None else bool(lane_on),
                "bypass_s": max(0.0, float(g("route_lane_bypass_s") or 0.0)),
                "give_up_s": max(0.0, float(g("route_lane_giveup_s") or 0.0))}
    except Exception:
        return {"lane": True, "bypass_s": 0.0, "give_up_s": 0.0}


def corner_speed_mps() -> float:
    """4.28.1: tốc độ khi qua giao lộ không dừng (prefs "route_corner_speed", mặc định 0.3 m/s)."""
    try:
        from agv_hmi.core import prefs
        return min(1.0, max(0.1, float(prefs.get("route_corner_speed") or 0.3)))
    except Exception:
        return 0.3


def junction_pass_enabled() -> bool:
    """4.28.1: "qua giao lộ không dừng" CHỈ dùng khi đi theo làn (đường liền bo góc qua sát tâm giao lộ).
    Không đi theo làn -> luôn tới tâm giao lộ rồi quay (kiểu cua sớm tự do 4.27.2 làm xe bỏ qua giao lộ cũ).
    4.27.3: kiểu qua giao lộ. Mặc định False = đi THẲNG tới tâm giao lộ (sai số 8 cm), quay tại chỗ về hướng
    đoạn kế, rồi đi tiếp — đúng làn, dễ đoán cho người và cho điều phối ACS. True = cua sớm, không dừng (4.27.2):
    nhanh hơn nhưng cắt góc 0.3–0.7 m. Lưu ở prefs "route_junction_pass"."""
    try:
        from agv_hmi.core import prefs
        return bool(prefs.get("route_junction_pass") or False) and lane_settings()["lane"]
    except Exception:
        return False


def stops_at(wps: list[dict], i: int) -> bool:
    """Robot DỪNG ở điểm i? Mặc định: dừng nếu có task, là điểm cuối, hoặc loại sạc/home/cửa thang/kết thúc;
    điểm giao và điểm làm việc không có task thì ĐI QUA (không giảm tốc về 0)."""
    wp = wps[i]
    if SM.of(wp):                            # 5.5: điểm nhận hàng luôn dừng ở điểm chờ
        return True
    if wp.get("stop") is not None:
        return bool(wp["stop"])
    if i == len(wps) - 1 or (wp.get("tasks") or []) or type_of(wp) in STOP_TYPES:
        return True
    if heading_deg(wp) is not None:          # 4.28.1: đã đặt hướng cố định -> phải dừng tại tâm để quay đúng hướng
        return True
    return False


def _seg_yaw(a: dict, b: dict) -> Optional[float]:
    dx, dy = float(b["x"]) - float(a["x"]), float(b["y"]) - float(a["y"])
    return math.atan2(dy, dx) if math.hypot(dx, dy) > 1e-3 else None


def auto_yaw(wps: list[dict], i: int) -> float:
    """Hướng tự động (rad): điểm đi qua -> hướng đoạn ĐI TIẾP; điểm dừng -> hướng đoạn ĐI TỚI (khỏi xoay khi tới).
    Điểm đầu tiên / không có đoạn hợp lệ -> hướng đoạn còn lại; không có gì -> 0."""
    prev = _seg_yaw(wps[i - 1], wps[i]) if i > 0 else None
    nxt = _seg_yaw(wps[i], wps[i + 1]) if i + 1 < len(wps) else None
    first, second = (prev, nxt) if stops_at(wps, i) else (nxt, prev)
    for y in (first, second):
        if y is not None:
            return y
    return 0.0


def yaw_of(wps: list[dict], i: int) -> float:
    """Hướng gửi cho robot tại điểm i (rad, map frame)."""
    if SM.of(wps[i]):                        # 5.5
        return SM.stop_on_map(SM.of(wps[i]))[2]
    h = heading_deg(wps[i])
    return math.radians(h) if h is not None else auto_yaw(wps, i)


def nav_pose(wps: list[dict], i: int) -> tuple[float, float, float]:
    """5.5: chỗ Nav2 đưa xe tới. Điểm nhận hàng: điểm chờ của đường vào. Điểm khác: chính điểm đó."""
    st = SM.of(wps[i])
    return SM.wait_on_map(st) if st else (float(wps[i]["x"]), float(wps[i]["y"]), yaw_of(wps, i))


def dock_task(wp: dict) -> Optional[dict]:
    """Task băng tải có bật docking của điểm (task đầu tiên như vậy) hoặc None."""
    for t in wp.get("tasks") or []:
        if isinstance(t, dict) and t.get("type") == "conveyor" and (t.get("dock") or {}).get("enabled"):
            return t
    return None
