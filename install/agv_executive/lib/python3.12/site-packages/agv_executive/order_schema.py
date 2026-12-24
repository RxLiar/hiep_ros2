"""Lược đồ đơn hàng (order) cho agv_executive — thuần Python, không phụ thuộc ROS.

Một order là JSON: {order_id, order_type, steps:[{step_id, action, station_id, pose, released, params, meta}], pallet_id}.
Cùng một lược đồ cho mọi nguồn: ACS (MQTT), HMI cục bộ và chương trình tự chủ (STANDALONE).

Action hỗ trợ:
  Di chuyển      NAVIGATE | MOVE | DOCK            (cần pose.x, pose.y; yaw tuỳ chọn)
  Băng tải OPCUA CONVEYOR_LOAD | CONVEYOR_UNLOAD   (qua service /agv/transfer/command)
  Xe nâng        FORK_PICK | FORK_DROP | FORK_LIFT | FORK_LOWER | FORK_INSERT | FORK_RETRACT
                 (params được chuyển nguyên cho /forklift/command, vd chiều cao, độ sâu)
  Khác           CHARGE_START | WAIT(params.seconds)
  Từ HMI (4.13)  CONFIRM          chờ người vận hành xác nhận (params.prompt)
                 LOCAL_TASK       một task cục bộ: conveyor | wait | buzzer | io  (params.task)
                 LOCAL_TASK_GROUP nhiều task chạy song song, xong khi task dài nhất xong (params.tasks)
"""
from __future__ import annotations

import json
import math
from typing import Any

NAV_ACTIONS = frozenset({"NAVIGATE", "MOVE", "DOCK"})
CONVEYOR_ACTIONS = frozenset({"CONVEYOR_LOAD", "CONVEYOR_UNLOAD"})
FORK_ACTIONS = frozenset({"FORK_PICK", "FORK_DROP", "FORK_LIFT", "FORK_LOWER", "FORK_INSERT", "FORK_RETRACT"})
LOCAL_ACTIONS = frozenset({"CONFIRM", "LOCAL_TASK", "LOCAL_TASK_GROUP"})
OTHER_ACTIONS = frozenset({"CHARGE_START", "WAIT", "SWITCH_MAP", "DOCK_CONVEYOR", "UNDOCK_CONVEYOR"})  # 4.23: docking băng tải   # 4.21: SWITCH_MAP = đổi map trong cabin thang
ACTIONS = NAV_ACTIONS | CONVEYOR_ACTIONS | FORK_ACTIONS | LOCAL_ACTIONS | OTHER_ACTIONS

LOCAL_TASK_TYPES = frozenset({"conveyor", "wait", "buzzer", "io"})
FORK_CMD = {a: a[5:].lower() for a in FORK_ACTIONS}      # FORK_PICK -> "pick"

MAX_STEPS = 500
MAX_ID_LEN = 96


class OrderError(ValueError):
    """Order không hợp lệ (thông điệp ngắn, ghi được vào log)."""


def _finite(v: Any) -> bool:
    try:
        return math.isfinite(float(v))
    except (TypeError, ValueError):
        return False


def _check_local_task(task: Any, where: str) -> None:
    if not isinstance(task, dict):
        raise OrderError(f"{where}: task phải là object")
    if str(task.get("type", "")) not in LOCAL_TASK_TYPES:
        raise OrderError(f"{where}: task.type '{task.get('type')}' không hỗ trợ")
    for key in ("duration", "delay"):
        if key in task and not _finite(task[key]):
            raise OrderError(f"{where}: {key} không phải số")


def parse_order(raw: Any) -> dict:
    """Parse + kiểm tra + chuẩn hoá. Trả về bản sao có step_id/released/action mặc định. Ném OrderError nếu sai."""
    try:
        data = json.loads(raw) if isinstance(raw, (str, bytes, bytearray)) else raw
    except ValueError as exc:
        raise OrderError(f"JSON lỗi: {exc}") from exc
    if not isinstance(data, dict):
        raise OrderError("order phải là object")
    oid = data.get("order_id")
    if not isinstance(oid, str) or not oid.strip() or len(oid) > MAX_ID_LEN:
        raise OrderError("order_id thiếu hoặc không hợp lệ")
    steps = data.get("steps")
    if not isinstance(steps, list) or not steps:
        raise OrderError("steps rỗng")
    if len(steps) > MAX_STEPS:
        raise OrderError(f"quá {MAX_STEPS} bước")

    out_steps = []
    for i, raw_step in enumerate(steps):
        if not isinstance(raw_step, dict):
            raise OrderError(f"step {i}: phải là object")
        step = dict(raw_step)
        action = str(step.get("action", "NAVIGATE")).upper().strip()
        if action not in ACTIONS:
            raise OrderError(f"step {i}: action '{action}' không hỗ trợ")
        step["action"] = action
        step.setdefault("step_id", f"S{i + 1}")
        step["released"] = bool(step.get("released", True))
        params = step.get("params")
        if params is None:
            params = {}
        if not isinstance(params, dict):
            raise OrderError(f"step {i}: params phải là object")
        step["params"] = params

        if action in NAV_ACTIONS:
            pose = step.get("pose") if isinstance(step.get("pose"), dict) else step
            if not (_finite(pose.get("x")) and _finite(pose.get("y"))):
                raise OrderError(f"step {i}: {action} thiếu pose.x/pose.y hợp lệ")
            if "yaw" in pose and not _finite(pose["yaw"]):
                raise OrderError(f"step {i}: yaw không hợp lệ")
        elif action == "LOCAL_TASK":
            _check_local_task(params.get("task"), f"step {i}")
        elif action == "LOCAL_TASK_GROUP":
            tasks = params.get("tasks")
            if not isinstance(tasks, list) or not tasks:
                raise OrderError(f"step {i}: LOCAL_TASK_GROUP cần params.tasks")
            for t in tasks:
                _check_local_task(t, f"step {i}")
        elif action in ("DOCK_CONVEYOR", "UNDOCK_CONVEYOR"):
            prof = params.get("profile", {})
            if not isinstance(prof, dict):
                raise OrderError(f"step {i}: {action} params.profile phải là object")
            if "timeout_s" in params and not (_finite(params["timeout_s"]) and 1 <= float(params["timeout_s"]) <= 600):
                raise OrderError(f"step {i}: {action} timeout_s 1..600")
        elif action == "SWITCH_MAP":
            pose = step.get("pose") if isinstance(step.get("pose"), dict) else {}
            mid = params.get("map_id")
            if not isinstance(mid, str) or not mid.strip() or len(mid) > MAX_ID_LEN or "/" in mid or ".." in mid:
                raise OrderError(f"step {i}: SWITCH_MAP thiếu params.map_id hợp lệ")
            if not (_finite(pose.get("x")) and _finite(pose.get("y")) and _finite(pose.get("yaw", 0.0))):
                raise OrderError(f"step {i}: SWITCH_MAP thiếu pose (vị trí cabin trên map mới)")
        elif action == "WAIT" and "seconds" in params and not _finite(params["seconds"]):
            raise OrderError(f"step {i}: seconds không hợp lệ")
        out_steps.append(step)

    order = dict(data)
    order["order_id"] = oid.strip()
    order["steps"] = out_steps
    return order


def local_task_delay_s(task: dict) -> float:
    """Thời gian (giây) một task cục bộ được coi là xong — khớp bộ chạy cũ của HMI."""
    t = str(task.get("type", ""))
    try:
        if t == "conveyor":
            d = float(task.get("duration", 5.0))
        elif t == "wait":
            d = float(task.get("delay", 3.0))
        elif t == "buzzer":
            d = 0.5
        elif t == "io":
            d = 0.2
        else:
            d = 0.0
    except (TypeError, ValueError):
        d = 0.0
    return max(0.0, min(d, 3600.0))


def conveyor_payloads(task: dict) -> list[dict]:
    """Các lệnh /conveyor_cmd cho một task conveyor (mỗi conveyor_id một lệnh) hoặc buzzer/io."""
    t = str(task.get("type", ""))
    if t == "conveyor":
        ids = task.get("conveyor_ids", [1])
        if not isinstance(ids, list) or not ids:
            ids = [1]
        by_id = task.get("conveyor_mode_by_id") if isinstance(task.get("conveyor_mode_by_id"), dict) else {}
        return [{                        # 4.24.1: chế độ PLC riêng từng băng tải (theo model xe + phía chuyển hàng)
            "conveyor_id": cid, "mode": by_id.get(str(cid), task.get("conveyor_mode", "receive")),
            "speed": task.get("speed", 75), "duration": task.get("duration", 5.0),
        } for cid in ids]
    if t in ("buzzer", "io"):
        return [{"type": t}]
    return []


def fork_command(step: dict, fork_id: str) -> dict:
    """Payload cho /forklift/command: params của step + cmd + id (đúng định dạng HMI vẫn gửi)."""
    cmd = dict(step.get("params") or {})
    cmd["cmd"] = FORK_CMD[step["action"]]
    cmd["id"] = fork_id
    return cmd


def step_wp_index(step: dict) -> int:
    """Chỉ số waypoint (HMI gắn trong step.meta.wp) hoặc -1."""
    meta = step.get("meta")
    if isinstance(meta, dict):
        try:
            return int(meta.get("wp", -1))
        except (TypeError, ValueError):
            return -1
    return -1


def elevator_phase(step: dict) -> str:
    """4.21: pha qua thang của bước (ENTER / RIDE / EXIT) hoặc ''."""
    e = (step.get("params") or {}).get("elevator") if isinstance(step, dict) else None
    return str(e.get("phase", "")).upper() if isinstance(e, dict) else ""
