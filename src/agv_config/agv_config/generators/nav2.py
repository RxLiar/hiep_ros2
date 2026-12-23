"""Nav2 parameters: the hand-tuned base file + the values that come from agv_config.

Only keys that EXIST in the base file are changed; the report says what was applied and what was skipped, so a
renamed Nav2 node is noticed instead of silently ignored.
"""
from __future__ import annotations

import copy

import yaml

from agv_config.generators.common import banner, dump_yaml

P = "ros__parameters"


def _fmt_footprint(points: list[list[float]]) -> str:
    def n(x):
        return f"{x:.3f}".rstrip("0").rstrip(".") if abs(x) > 1e-9 else "0.0"
    return "[" + ", ".join(f"[{n(x)}, {n(y)}]" for x, y in points) + "]"


def _set(tree: dict, path: tuple, value, applied: list[str], skipped: list[str]) -> None:
    node = tree
    for key in path[:-1]:
        if not isinstance(node, dict) or key not in node:
            skipped.append("/".join(path))
            return
        node = node[key]
    if not isinstance(node, dict) or path[-1] not in node:
        skipped.append("/".join(path))
        return
    if isinstance(node[path[-1]], str) and isinstance(value, list) and path[-1] == "footprint":
        value = _fmt_footprint(value)                     # the base file stores the footprint as a string
    node[path[-1]] = value
    applied.append("/".join(path))


def build(resolved, base_text: str) -> tuple[str, dict]:
    """Return (yaml text, {"applied": [...], "skipped": [...]})."""
    c, d = resolved.data, resolved.derived
    base = yaml.safe_load(base_text)
    if not isinstance(base, dict):
        raise ValueError("Nav2 base file is not a YAML mapping")
    tree = copy.deepcopy(base)
    m, nav = c["motion"], c["navigation"]
    a, alpha = m["max_acceleration_mps2"], m["max_angular_acceleration_rps2"]
    applied: list[str] = []
    skipped: list[str] = []
    rules = [
        (("bt_navigator", P, "odom_topic"), c["topics"]["odom"]),
        (("controller_server", P, "odom_topic"), c["topics"]["odom"]),
        (("velocity_smoother", P, "odom_topic"), c["topics"]["odom"]),
        (("controller_server", P, "controller_frequency"), nav["controller_frequency_hz"]),
        (("controller_server", P, "general_goal_checker", "xy_goal_tolerance"), nav["xy_goal_tolerance_m"]),
        (("controller_server", P, "general_goal_checker", "yaw_goal_tolerance"), nav["yaw_goal_tolerance_rad"]),
        (("controller_server", P, "FollowPath", "desired_linear_vel"), d["cruise_velocity_mps"]),
        (("controller_server", P, "FollowPath", "max_angular_accel"), alpha),
        (("local_costmap", "local_costmap", P, "footprint"), d["footprint"]),
        (("global_costmap", "global_costmap", P, "footprint"), d["footprint"]),
        (("velocity_smoother", P, "max_velocity"), [m["max_linear_velocity_mps"], 0.0, m["max_angular_velocity_rps"]]),
        (("velocity_smoother", P, "min_velocity"), [-m["max_reverse_velocity_mps"], 0.0, -m["max_angular_velocity_rps"]]),
        (("velocity_smoother", P, "max_accel"), [a, 0.0, alpha]),
        (("velocity_smoother", P, "max_decel"), [-m["max_deceleration_mps2"], 0.0, -alpha]),
        (("behavior_server", P, "max_rotational_vel"), m["max_angular_velocity_rps"]),
        (("behavior_server", P, "rotational_acc_lim"), alpha),
    ]
    if c["control"]["use_cmd_vel_mux"]:                    # Nav2 -> /cmd_vel_auto -> mode_manager -> /cmd_vel
        rules.append((("collision_monitor", P, "cmd_vel_out_topic"), c["topics"]["cmd_vel_nav"]))
    for path, value in rules:
        _set(tree, path, value, applied, skipped)
    return banner(resolved) + dump_yaml(tree), {"applied": applied, "skipped": skipped}
