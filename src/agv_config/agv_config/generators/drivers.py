"""Motor-driver parameters (wheel geometry and speed limits) for the driver that is fitted."""
from __future__ import annotations

from agv_config.generators.common import banner, dump_yaml

NODE_OF_DRIVER = {"keya": "keya_driver_bridge"}


def build(resolved) -> str | None:
    c, d = resolved.data, resolved.derived
    node = NODE_OF_DRIVER.get(c["hardware"]["driver"])
    if node is None:                                       # "sim": Gazebo owns the wheels
        return None
    m, r = c["motion"], c["robot"]
    params = {
        "wheel_radius": d["wheel_radius_m"],
        "wheel_separation": r["wheel_separation_m"],
        "max_linear_speed": m["max_linear_velocity_mps"],
        "max_angular_speed": m["max_angular_velocity_rps"],
        "max_wheel_speed": d["max_wheel_speed_mps"],
        # 4.25: lọc nhảy encoder phải cao hơn tốc độ bánh lớn nhất (cũ cố định 2.0 m/s -> loại nhầm odometry ở 2 m/s)
        "encoder_jump_speed_limit": round(max(2.0, 1.5 * d["max_wheel_speed_mps"]), 3),
    }
    return banner(resolved) + dump_yaml({node: {"ros__parameters": params}})