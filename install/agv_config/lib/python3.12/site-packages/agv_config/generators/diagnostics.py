"""Parameters of the agv_diagnostics / agv_control nodes: one file per node + the rule files they read."""
from __future__ import annotations

import os

from agv_config.generators.common import banner, dump_yaml

HEARTBEAT = "agv_interfaces/msg/Heartbeat"


def watchdogs(resolved) -> list[dict]:
    c = resolved.data
    d, sen, t = c["diagnostics"], c["sensors"], c["topics"]
    out = []
    for key, code in (("front_lidar", "E001"), ("rear_lidar", "E002")):
        if sen[key]["enabled"]:
            out.append({
                "name": key, "code": code, "topic": sen[key]["topic"],
                "type": "sensor_msgs/msg/LaserScan",
                "timeout_s": d["lidar_timeout_s"], "grace_s": d["startup_grace_s"],
            })
    if sen["imu"]["enabled"]:
        out.append({
            "name": "imu", "code": "E012", "topic": t["imu"],
            "type": "sensor_msgs/msg/Imu",
            "timeout_s": 1.0, "grace_s": d["startup_grace_s"],
        })
    if c["control"]["use_cmd_vel_mux"]:
        out.append({
            "name": "mode_manager", "code": "E019", "topic": "/agv/heartbeat/mode_manager",
            "type": HEARTBEAT, "timeout_s": 2.0, "grace_s": d["startup_grace_s"],
        })
        out.append({
            "name": "safety_monitor", "code": "E019", "topic": "/safety_state",
            "type": "std_msgs/msg/String", "timeout_s": 1.0, "grace_s": d["startup_grace_s"],
        })
    return out


def comm_rules(resolved) -> dict:
    c = resolved.data
    comm, d = c["comm"], c["diagnostics"]
    rules, expected = [], []

    if comm["mqtt"]["enabled"]:
        rules.append({"link": "mqtt", "code": "E015"})
        expected.append("mqtt")

    if comm["opcua"]["enabled"]:
        rules.append({"link": "opcua:*", "code": "E013"})

    if comm["plc_rs232"]["enabled"]:
        rules.append({"link": "plc_rs232", "code": "E020"})
        expected.append("plc_rs232")

    if comm["bms"]["enabled"] or comm["can"]["enabled"]:
        rules.append({"link": "bms_*", "code": "E007"})
        rules.append({"link": "can:bus*", "code": "E011"})
        expected.append("bms_can0")

    if c["hardware"]["driver"] == "keya":
        rules.append({"link": "keya", "code": "E009"})
        expected.append("keya")

    return {
        "stale_after_s": 3.0,
        "grace_s": d["startup_grace_s"] + 5.0,
        "expected_links": expected,
        "rules": rules,
    }


def build(resolved, out_dir: str) -> dict[str, str]:
    """Return {file name: text}. The *.yaml named after a node are ROS parameter files."""
    c = resolved.data
    d, t, ctl, m, b = c["diagnostics"], c["topics"], c["control"], c["motion"], c["battery"]
    out_dir = os.path.abspath(out_dir)
    head = banner(resolved)
    files = {
        "watchdogs.yaml": head + dump_yaml({"watchdogs": watchdogs(resolved)}),
        "comm_rules.yaml": head + dump_yaml(comm_rules(resolved)),
        "error_manager.yaml": head + dump_yaml({"error_manager": {"ros__parameters": {
            "catalog_file": "",
            "log_path": d["db_path"],
            "watchdogs_file": os.path.join(out_dir, "watchdogs.yaml"),
            "localization_topic": t["amcl_pose"],
            "localization_sigma_max_m": d["localization_sigma_max_m"],
            "wheel_state_topic": t["wheel_state"],
            "overcurrent_a": d["overcurrent_a"],
        }}}),
        "comm_health.yaml": head + dump_yaml({"comm_health": {"ros__parameters": {
            "comm_rules_file": os.path.join(out_dir, "comm_rules.yaml"),
        }}}),
        "battery_monitor.yaml": head + dump_yaml({"battery_monitor": {"ros__parameters": {
            "battery_topic": t["battery"],
            "low_pct": b["low_threshold_pct"],
            "critical_pct": b["critical_threshold_pct"],
            "hysteresis_pct": d["battery_hysteresis_pct"],
            "comm_timeout_s": d["battery_comm_timeout_s"],
            "nominal_voltage_v": b["nominal_voltage_v"],
            "chemistry": b["chemistry"],
            "expect_bms": bool(c["comm"]["bms"]["enabled"] or c["comm"]["can"]["enabled"]),
        }}}),
        "mode_manager.yaml": head + dump_yaml({"mode_manager": {"ros__parameters": {
            "nav_topic": t["cmd_vel_nav"],
            "fork_topic": t["cmd_vel_fork"],
            "teleop_topic": t["cmd_vel_teleop"],
            "out_topic": t["cmd_vel_out"],
            "odom_topic": t["odom"],
            "estop_hw_topic": t["estop_hw"],
            "rate_hz": ctl["rate_hz"],
            "nav_timeout_s": ctl["nav_timeout_s"],
            "fork_timeout_s": 0.4,
            "teleop_timeout_s": ctl["teleop_timeout_s"],
            "max_linear_mps": m["max_linear_velocity_mps"],
            "max_reverse_mps": m["max_reverse_velocity_mps"],
            "max_angular_rps": m["max_angular_velocity_rps"],
            "teleop_heartbeat_required": ctl["teleop_heartbeat_required"],
        }}}),
    }
    return files