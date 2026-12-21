"""Safety: the robot profile (size, lidars, zones) read by safety_monitor and the HMI, and the node parameters."""
from __future__ import annotations

import json
import os

import yaml

from agv_config.generators.common import banner, dump_yaml


def build_profile(resolved) -> dict:
    """One profile in the format of ~/.agv_hmi/robot_profile.json (core/robot_profile.py / safety_logic.Profile)."""
    c, d = resolved.data, resolved.derived
    r, s, sen = c["robot"], c["safety"], c["sensors"]
    fl, rl = sen["front_lidar"], sen["rear_lidar"]
    return {
        "name": r["name"], "robot_type": "agv",
        "length_m": r["length_m"], "width_m": r["width_m"], "center_x_m": r["center_x_m"], "center_y_m": 0.0,
        "lidar_x_m": fl["x_m"], "lidar_y_m": fl["y_m"], "lidar_yaw_deg": fl["yaw_deg"],
        "lidar2_x_m": rl["x_m"], "lidar2_y_m": rl["y_m"], "lidar2_yaw_deg": rl["yaw_deg"],
        "lidar_mode": s["lidar_mode"], "lidar1_topic": fl["topic"], "lidar2_topic": rl["topic"],
        "stop": dict(d["zones"]["stop"]), "slow": dict(d["zones"]["slow"]),
        "slow_linear_mps": s["slow_speed_mps"], "slow_angular_rps": s["slow_angular_rps"],
        "safety_enabled": True, "require_scan": s["require_scan"], "min_points": s["min_points"],
        "speed_guard": dict(d["speed_guard"]),                                         # 4.25
    }


def profile_json(resolved) -> str:
    prof = build_profile(resolved)
    doc = {"_generated_by": f"agv_config {resolved.short_hash} (do not edit)", "active": prof["name"],
           "profiles": {prof["name"]: prof}}
    return json.dumps(doc, ensure_ascii=False, indent=2) + "\n"


def build_node_params(resolved, profile_path: str, base_text: str | None) -> str:
    """safety_monitor parameters: the package defaults plus the generated profile and base frame."""
    tree = yaml.safe_load(base_text) if base_text else {}
    node = tree.setdefault("safety_monitor", {}).setdefault("ros__parameters", {})
    node["profile_file"] = profile_path
    node["base_frame"] = resolved.data["robot"]["base_frame"]
    return banner(resolved) + dump_yaml(tree)


def default_profile_path(out_dir: str) -> str:
    return os.path.join(os.path.abspath(out_dir), "robot_profile.json")
