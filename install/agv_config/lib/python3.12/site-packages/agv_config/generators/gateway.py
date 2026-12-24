"""Parameters of the agv_gateway node (web / Android tablet APK door, RSA-2048)."""
from __future__ import annotations

from agv_config.generators.common import banner, dump_yaml


def build(resolved) -> dict[str, str]:
    c = resolved.data
    g, m, ctl, t, d = c["gateway"], c["motion"], c["control"], c["topics"], c["diagnostics"]
    origins = [o.strip() for o in g["allow_origins"].split(",") if o.strip()] or [""]   # ROS cannot type an empty list
    params = {
        "host": g["host"], "port": g["port"],
        "tls_cert": g["tls_cert"], "tls_key": g["tls_key"],
        "tls_ca_cert": g["tls_ca_cert"], "tls_require_client_cert": g["tls_require_client_cert"],
        "robot_name": c["robot"]["name"], "users_file": g["users_file"], "secret_file": g["secret_file"],
        "jwt_alg": g["jwt_alg"], "jwt_private_key": g["jwt_private_key"], "jwt_public_key": g["jwt_public_key"],
        "audit_path": g["audit_path"], "token_ttl_s": g["token_ttl_s"], "allow_origins": origins,
        "max_linear_mps": m["max_linear_velocity_mps"], "max_reverse_mps": m["max_reverse_velocity_mps"],
        "max_angular_rps": m["max_angular_velocity_rps"], "teleop_timeout_s": ctl["teleop_timeout_s"],
        "lease_timeout_s": g["lease_timeout_s"], "stream_hz": g["stream_hz"], "db_path": d["db_path"],
        "odom_topic": t["odom"], "teleop_topic": t["cmd_vel_teleop"], "pose_topic": t["amcl_pose"],
        "catalog_file": "",
    }
    return {"gateway.yaml": banner(resolved) + dump_yaml({"agv_gateway": {"ros__parameters": params}})}
