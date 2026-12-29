"""Tham số node ROS do kỹ sư đặt trong HMI (5.0). Lưu ở ~/.agv_hmi/node_params.yaml đúng dạng file tham số ROS 2:

    agv_executive: {ros__parameters: {acs_lost_after_s: 15.0}}

``robot_edge_bringup.launch.py`` và ``mqtt_bridge.launch.py`` nạp file này sau cùng; HMI cũng gửi ngay cho node đang chạy.
Chỉ những tham số đã đổi mới nằm trong file; chưa đổi thì node dùng giá trị trong yaml gốc.
"""
from __future__ import annotations

import os

import yaml

from agv_hmi.core import nav_params as NV

FILE = os.path.expanduser("~/.agv_hmi/node_params.yaml")
EXEC, MQTT, CTRL = "agv_executive", "agv_comm_mqtt", "controller_server"

# (mặc định = giá trị đang có trong yaml / mã node, nhỏ nhất, lớn nhất) | bool | tuple chuỗi
SPEC = {
    EXEC: {"failover_enabled": (True, None, None), "acs_lost_after_s": (10.0, 2.0, 600.0), "acs_restore_hold_s": (10.0, 0.0, 600.0),
           "handback_mode": ("auto_idle", None, None), "nav_retry_max": (3, 0, 20), "nav_retry_s": (3.0, 0.5, 60.0),
           "lane_follow_default": (True, None, None), "lane_retry_s": (2.0, 0.5, 30.0), "lane_bypass_after_s": (0.0, 0.0, 1800.0),
           "lane_give_up_s": (0.0, 0.0, 7200.0), "lane_corner_speed_mps": (0.3, 0.05, 1.5), "lane_junction_fillet_m": (0.5, 0.0, 2.0),
           "dock_timeout_s": (120.0, 10.0, 600.0)},
    MQTT: {"broker_host": ("192.168.1.20", None, None), "broker_port": (8883, 1, 65535), "use_tls": (True, None, None),
           "ca_cert": ("~/.agv/gateway/certs/ca.crt", None, None), "username": ("", None, None), "password": ("", None, None),
           "acs_heartbeat_timeout_s": (15.0, 3.0, 300.0), "command_consent": ("ask", None, None)},          # 5.5.4
    CTRL: {"FollowPath.lookahead_time": (2.0, 0.5, 5.0), "FollowPath.min_lookahead_dist": (0.8, 0.3, 3.0), "FollowPath.max_lookahead_dist": (2.5, 0.5, 6.0),
           "FollowPath.regulated_linear_scaling_min_radius": (0.9, 0.1, 5.0), "FollowPath.regulated_linear_scaling_min_speed": (0.25, 0.05, 1.0),
           "FollowPath.approach_velocity_scaling_dist": (0.6, 0.1, 3.0), "FollowPath.rotate_to_heading_min_angle": (0.9, 0.2, 1.57),
           "general_goal_checker.xy_goal_tolerance": (0.08, 0.01, 0.5), "general_goal_checker.yaw_goal_tolerance": (0.1, 0.02, 0.5)},
}
SPEC[CTRL].update(NV.CTRL_EXTRA); SPEC.update(NV.SPEC)       # 5.3
RELAUNCH = {"acs_heartbeat_timeout_s"}                 # chỉ có tác dụng sau khi khởi động lại phần mềm xe


def _load() -> dict:
    try:
        with open(FILE, encoding="utf-8") as f:
            d = yaml.safe_load(f)
        return d if isinstance(d, dict) else {}
    except (OSError, yaml.YAMLError):
        return {}


def overrides(node: str) -> dict:
    d = (_load().get(node) or {}).get("ros__parameters") or {}
    return {k: v for k, v in _flat(d).items()}


def _flat(d: dict, pre: str = "") -> dict:
    out = {}
    for k, v in d.items():
        out.update(_flat(v, f"{pre}{k}.") if isinstance(v, dict) else {pre + str(k): v})
    return out


def get(node: str, name: str):
    v = overrides(node).get(name)
    return SPEC[node][name][0] if v is None else v


def clean(node: str, name: str, v):
    """Đưa về đúng kiểu và khoảng của tham số. Sai kiểu -> ValueError."""
    d, lo, hi = SPEC[node][name]
    if isinstance(d, bool):
        return bool(v)
    if isinstance(d, str):
        v = str(v).strip()
        if name == "broker_host" and (not v or any(ch in v for ch in " /\\@")):
            raise ValueError(name)
        if name == "handback_mode" and v not in ("auto_idle", "operator"):
            raise ValueError(name)
        return v
    v = min(hi, max(lo, float(v)))
    return int(round(v)) if isinstance(d, int) else round(v, 4)


def save(node: str, values: dict) -> dict:
    """Lưu; trả giá trị đã làm sạch."""
    ok = {k: clean(node, k, v) for k, v in values.items()}
    d = _load()
    cur = _flat((d.get(node) or {}).get("ros__parameters") or {})
    cur.update(ok)
    d[node] = {"ros__parameters": cur}
    os.makedirs(os.path.dirname(FILE), exist_ok=True)
    tmp = FILE + ".tmp"
    fd = os.open(tmp, os.O_WRONLY | os.O_CREAT | os.O_TRUNC, 0o600)            # có thể chứa mật khẩu MQTT
    with os.fdopen(fd, "w", encoding="utf-8") as f:
        f.write("# HMI -> Cài đặt ghi file này. Sửa tay được; xoá một dòng = về giá trị trong yaml gốc.\n")
        yaml.safe_dump(d, f, allow_unicode=True, sort_keys=True)
    os.replace(tmp, FILE)
    return ok


def reset(node: str, names=None) -> None:
    d = _load()
    cur = _flat((d.get(node) or {}).get("ros__parameters") or {})
    for n in list(cur) if names is None else names:
        cur.pop(n, None)
    if cur:
        d[node] = {"ros__parameters": cur}
    else:
        d.pop(node, None)
    if d:
        with open(FILE, "w", encoding="utf-8") as f:
            yaml.safe_dump(d, f, allow_unicode=True, sort_keys=True)
    elif os.path.exists(FILE):
        os.remove(FILE)
