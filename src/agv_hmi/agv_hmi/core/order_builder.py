"""Đổi route/waypoint của HMI thành order JSON của agv_executive — thuần Python (không Qt, không ROS).

Ngữ nghĩa giữ đúng bộ chạy cũ trong MainWindow:
  * mỗi waypoint: NAVIGATE (yaw 0 như nav_client.send_goal mặc định)
  * task song song (order=="parallel", không phải confirm/fork_*) chạy cùng lúc  -> một LOCAL_TASK_GROUP
  * task tuần tự theo thứ tự: confirm -> CONFIRM, fork_* -> FORK_*, còn lại -> LOCAL_TASK
  * Manual mode: CONFIRM khi tới điểm (trước task) và CONFIRM trước khi đi tiếp (nếu điểm có task)
Mỗi step mang meta {wp, kind, label, name} để HMI vẽ lại tiến độ từ /agv/mission/state.
"""
from __future__ import annotations

import re
import time
import uuid
from typing import Callable, Optional

from agv_hmi.core import station_model as SM
from agv_hmi.core import waypoint_model as WM      # 4.23: hướng tại điểm, điểm đi qua, docking
from agv_hmi.ui.i18n import T  # 4.26: chuỗi tiếng Việt -> bản dịch theo câu gốc

FORK_TYPES = ("fork_pick", "fork_drop", "fork_lift", "fork_lower", "fork_insert", "fork_retract")
LOCAL_TYPES = ("conveyor", "wait", "buzzer", "io")

# kind của step (meta.kind)
K_MOVE, K_GROUP, K_TASK, K_FORK, K_CONFIRM = "move", "group", "task", "fork", "confirm"
K_MANUAL_ARRIVE, K_MANUAL_LEAVE = "manual_arrive", "manual_leave"
K_DOCK = "dock"                     # 4.23


def _default_prompt(kind: str, label: str) -> str:
    return {
        K_MANUAL_ARRIVE: T("Đã tới điểm {} — xác nhận để thực hiện", label),
        K_MANUAL_LEAVE: T("Xong điểm {} — xác nhận để tiếp tục", label),
        K_CONFIRM: T("Xác nhận tại điểm {} để tiếp tục", label),
    }.get(kind, "")


def make_order_id(prefix: str = "HMI", name: str = "") -> str:
    slug = re.sub(r"[^A-Za-z0-9_-]+", "_", name).strip("_")[:24]
    return f"{prefix}-{slug + '-' if slug else ''}{int(time.time())}-{uuid.uuid4().hex[:4]}"


def _is_parallel(task: dict) -> bool:
    t = str(task.get("type", ""))
    return task.get("order") == "parallel" and t != "confirm" and not t.startswith("fork_")


def route_to_order(waypoints: list[dict], *, order_id: Optional[str] = None, name: str = "",
                   manual: bool = False, order_type: str = "HMI_ROUTE",
                   prompt: Optional[Callable[[str, str], str]] = None, leave: Optional[dict] = None) -> dict:
    """waypoints: [{label, x, y, tasks:[...], name?, station_id?, type?, node?}]  ->  order dict (chưa json.dumps).
    leave (5.5): hồ sơ điểm nhận hàng mà xe đang nằm trong giá -> bước đầu tiên là chạy đường ra."""
    if not waypoints:
        raise ValueError(T("route rỗng"))
    prompt = prompt or _default_prompt
    steps: list[dict] = []

    def add(action: str, wp_idx: int, wp: dict, kind: str, **extra) -> None:
        label = str(wp.get("label", wp_idx + 1))
        step = {
            "step_id": f"W{wp_idx + 1}-{len(steps) + 1}",
            "action": action,
            "station_id": str(wp.get("name") or wp.get("station_id") or label),
            "released": True,
            "meta": {"wp": wp_idx, "kind": kind, "label": label, "name": str(wp.get("name", "") or "")},
        }
        # 4.15: loại điểm + nút (lượt ghé lại cùng một nút có cùng meta.node) — chỉ thêm khi có
        if wp.get("type"):
            step["meta"]["type"] = str(wp["type"])
        if wp.get("node"):
            step["meta"]["node"] = str(wp["node"])
        step.update(extra)
        steps.append(step)

    if leave:
        add("UNDOCK_CONVEYOR", 0, waypoints[0], K_DOCK, params={"profile": {"station": SM.for_robot(leave)}})
    lane = WM.lane_settings()                                   # 4.28: đi theo làn
    for i, wp in enumerate(waypoints):
        label = str(wp.get("label", i + 1))
        nav_extra = {}
        # 4.23: điểm không dừng -> executive gửi luôn goal kế khi tới gần (Nav2 không giảm tốc về 0)
        if not manual and not WM.stops_at(waypoints, i) and WM.junction_pass_enabled():   # 4.28.1: chỉ khi theo làn
            nav_extra["params"] = {"pass_through": True, "corner_speed_mps": WM.corner_speed_mps()}
            if str(wp.get("type", "")) == "junction":
                nav_extra["params"]["straight"] = True
        lp = {"lane": lane["lane"]}
        if lane["lane"]:
            lp.update(lane_bypass_after_s=lane["bypass_s"], lane_give_up_s=lane["give_up_s"])
        nav_extra["params"] = {**nav_extra.get("params", {}), **lp}
        # 4.23: hướng thật tại điểm (trước đây luôn 0 -> robot phải xoay nhìn sang phải ở mọi điểm)
        add("NAVIGATE", i, wp, K_MOVE, pose=dict(zip(("x", "y", "yaw"), (round(v, 4) for v in WM.nav_pose(waypoints, i)))), **nav_extra)
        tasks = [t for t in (wp.get("tasks") or []) if isinstance(t, dict)]
        if manual:
            add("CONFIRM", i, wp, K_MANUAL_ARRIVE, params={"prompt": prompt(K_MANUAL_ARRIVE, label)})
        dock = WM.dock_task(wp)
        dock_prof = {k: v for k, v in (dock or {}).get("dock", {}).items() if k != "enabled" and v is not None}
        st = SM.of(wp)                                             # 5.5: điểm nhận hàng cài trên màn hình riêng thay cho docking trong việc băng tải
        if st:
            dock, dock_prof = True, {"station": SM.for_robot(st)}
        if dock:
            add("DOCK_CONVEYOR", i, wp, K_DOCK, params={"profile": dock_prof})

        parallel = [t for t in tasks if _is_parallel(t) and str(t.get("type")) in LOCAL_TYPES]
        sequential = [t for t in tasks if not _is_parallel(t)]
        if parallel:
            add("LOCAL_TASK_GROUP", i, wp, K_GROUP, params={"tasks": [_clean(t) for t in parallel]})
        for t in sequential:
            typ = str(t.get("type", ""))
            if typ == "confirm":
                add("CONFIRM", i, wp, K_CONFIRM, params={"prompt": prompt(K_CONFIRM, label)})
            elif typ in FORK_TYPES:
                add(typ.upper(), i, wp, K_FORK, params={k: v for k, v in t.items() if k not in ("type", "order")})
            elif typ in LOCAL_TYPES:
                add("LOCAL_TASK", i, wp, K_TASK, params={"task": _clean(t)})
            # loại task lạ: bỏ qua (bộ chạy cũ cũng không làm gì)
        if dock:
            add("UNDOCK_CONVEYOR", i, wp, K_DOCK, params={"profile": dock_prof})
        if manual and tasks:
            add("CONFIRM", i, wp, K_MANUAL_LEAVE, params={"prompt": prompt(K_MANUAL_LEAVE, label)})

    return {"order_id": order_id or make_order_id("HMI", name), "order_type": order_type,
            "route_name": name, "steps": steps}


def _clean(task: dict) -> dict:
    """Task cục bộ gửi cho executive: giữ type + tham số, bỏ khoá 'order' (đã dùng để phân nhóm)."""
    return {k: v for k, v in task.items() if k != "order"}


def count_wp_steps(order: dict, wp_idx: int, from_step: int) -> int:
    """Số step còn lại (từ from_step, liên tiếp) thuộc waypoint wp_idx — dùng cho SKIP_STEP count."""
    n = 0
    for s in order["steps"][from_step:]:
        if (s.get("meta") or {}).get("wp") != wp_idx:
            break
        n += 1
    return max(1, n)


def program_from_route(route: dict, *, repeat: bool = True, speed_pct: float = 60.0, interval_s: float = 5.0,
                       prompt: Optional[Callable[[str, str], str]] = None) -> dict:
    """Chương trình tự chủ từ một route đã lưu. Bỏ CONFIRM (không có người) và task cần xác nhận."""
    wps = []
    for wp in route.get("waypoints", []):
        w = dict(wp)
        w["tasks"] = [t for t in (wp.get("tasks") or []) if str(t.get("type")) != "confirm"]
        wps.append(w)
    order = route_to_order(wps, name=str(route.get("name", "")), manual=False, order_type="STANDALONE", prompt=prompt)
    return {"name": str(route.get("name", "")), "route_id": str(route.get("id", "")), "repeat": bool(repeat),
            "speed_pct": float(speed_pct), "interval_s": float(interval_s), "order": order, "updated_at": int(time.time())}
