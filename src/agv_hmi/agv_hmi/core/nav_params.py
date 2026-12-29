"""nav_params.py (5.3) — thông số Nav2 chỉnh trong Cài đặt: giá trị lưu ở node_params.yaml -> node ROS và file tham số lúc mở Nav2.

Nhóm "nav_costmap" không phải node thật: một ô trên HMI áp cho cả local_costmap và global_costmap.
Dài, rộng xe không nằm ở đây: safety_monitor gửi khung xe theo Loại xe cho cả hai costmap mỗi khi Nav2 chạy.
Hai đường áp:
  * Nav2 đang chạy: gọi set_parameters cho những thông số Nav2 cho đổi lúc chạy.
  * Mở Nav2: ghép giá trị đã chỉnh vào bản sao của file tham số gốc (merged_file). File gốc trong mã nguồn không bị sửa.
"""
from __future__ import annotations

import copy
import math
import os

import yaml

COST = "nav_costmap"
COSTMAPS = ("local_costmap/local_costmap", "global_costmap/global_costmap")
LAYER = {"local_costmap/local_costmap": "voxel_layer", "global_costmap/global_costmap": "obstacle_layer"}
OUT = "~/.agv_hmi/nav2_params_hmi.yaml"

# (mặc định = navigation_diff.yaml, nhỏ nhất, lớn nhất)
SPEC = {
    COST: {"footprint_padding": (0.05, 0.0, 0.3),
           "inflation_radius": (0.7, 0.1, 3.0), "cost_scaling_factor": (4.0, 0.5, 20.0), "obstacle_max_range": (15.0, 1.0, 40.0)},
    "planner_server": {"GridBased.cost_travel_multiplier": (2.0, 0.0, 10.0), "GridBased.smoother.w_smooth": (0.3, 0.0, 1.0),
                       "GridBased.smoother.w_data": (0.2, 0.0, 1.0)},
    "collision_monitor": {"FootprintApproach.time_before_collision": (1.2, 0.3, 5.0)},
}
CTRL_EXTRA = {"FollowPath.max_allowed_time_to_collision_up_to_carrot": (1.0, 0.2, 5.0), "FollowPath.max_angular_accel": (1.0, 0.1, 5.0)}
# Nav2 (Jazzy) chỉ đọc các thông số này lúc khởi động
RELAUNCH = {"obstacle_max_range", "GridBased.smoother.w_smooth", "GridBased.smoother.w_data", "FootprintApproach.time_before_collision"}


def ros_node(node: str) -> str:
    """Node để hỏi "đã chạy chưa"."""
    return COSTMAPS[0] if node == COST else node


def targets(node: str, values: dict, relaunch: bool = False) -> list:
    """[(node ROS, [(tên, giá trị)])].
    relaunch=False: bỏ những thông số chỉ đọc lúc khởi động."""
    v = {k: x for k, x in values.items() if relaunch or k not in RELAUNCH}
    if node != COST:
        return [(node, list(v.items()))] if v else []
    out = []
    for cm in COSTMAPS:
        p = []
        if "footprint_padding" in v:
            p.append(("footprint_padding", v["footprint_padding"]))
        p += [("inflation_layer." + k, v[k]) for k in ("inflation_radius", "cost_scaling_factor") if k in v]
        if "obstacle_max_range" in v:
            p.append((LAYER[cm] + ".scan.obstacle_max_range", v["obstacle_max_range"]))
        if p:
            out.append((cm, p))
    return out


def corner_m(rect, padding: float) -> float:
    """Từ tâm quay tới góc xa nhất của khung xe (tính cả lề). rect = (x sau, x trước, y phải, y trái)."""
    x0, x1, y0, y1 = rect
    return math.hypot(max(abs(x0), abs(x1)) + padding, max(abs(y0), abs(y1)) + padding)


def _put(tree: dict, path: list, value) -> None:
    for k in path[:-1]:
        tree = tree.setdefault(k, {})
    tree[path[-1]] = value


def merge(base: dict, plan: list) -> dict:
    """plan = [(node ROS, [(tên, giá trị)])] -> cây tham số mới, không sửa base."""
    t = copy.deepcopy(base)
    for node, params in plan:
        for name, value in params:
            _put(t, node.split("/") + ["ros__parameters"] + name.split("."), value)
    return t


def default_base() -> str:
    try:
        from ament_index_python.packages import get_package_share_directory
        p = os.path.join(get_package_share_directory("mec_mobile_navigation"), "config", "navigation_diff.yaml")
        return p if os.path.isfile(p) else ""
    except Exception:
        return ""


def merged_file(base_path: str = "", out: str = OUT) -> str:
    """File tham số để mở Nav2 = file gốc + giá trị đã chỉnh trong Cài đặt. "" = chưa chỉnh gì hoặc không đọc được file gốc."""
    from agv_hmi.core import node_params as NP
    plan = []
    for node in (NP.CTRL, *SPEC):
        o = NP.overrides(node)
        o = {k: NP.clean(node, k, v) for k, v in o.items() if k in NP.SPEC[node]}
        if o:
            plan += targets(node, o, relaunch=True)
    if not plan:
        return ""
    path = base_path or default_base()
    try:
        with open(path, encoding="utf-8") as f:
            base = yaml.safe_load(f)
        if not isinstance(base, dict) or "controller_server" not in base:
            return ""
        out = os.path.expanduser(out)
        os.makedirs(os.path.dirname(out), exist_ok=True)
        with open(out + ".tmp", "w", encoding="utf-8") as f:
            f.write(f"# HMI tự ghi mỗi lần mở Nav2: {path} + giá trị trong Cài đặt. Đừng sửa file này.\n")
            yaml.safe_dump(merge(base, plan), f, allow_unicode=True, sort_keys=False)
        os.replace(out + ".tmp", out)
        return out
    except (OSError, yaml.YAMLError):
        return ""
