"""nav_runtime.py (4.32) — tham số khởi động Nav2 / SLAM theo nơi đang chạy (Gazebo hay xe thật). Thuần Python.

navigation.launch.py và mapping.launch.py mặc định dùng giờ mô phỏng. HMI trên xe thật gọi không kèm gì thì mọi node chờ
/clock không bao giờ có: Nav2 báo đã chạy mà xe đứng im.
"""
from __future__ import annotations

import glob
import os

MUX_TOPIC = "/cmd_vel_auto"          # đầu vào của mode_manager (agv_control) dành cho Nav2


def time_args(clock_publishers: int) -> list[str]:
    """Có ai phát /clock (Gazebo) -> giờ mô phỏng; không thì giờ thật."""
    return ["use_sim_time:=" + ("true" if clock_publishers > 0 else "false")]


def mux_params_file(mux_listeners: int, root: str = "~/.agv/generated") -> str:
    """mode_manager đang chạy -> Nav2 phải phát vào /cmd_vel_auto: dùng file do agv_config sinh. "" = dùng mặc định."""
    if mux_listeners <= 0:
        return ""
    good = []
    for p in glob.glob(os.path.join(os.path.expanduser(root), "*", "nav2_params.yaml")):
        try:
            with open(p, encoding="utf-8") as f:
                if MUX_TOPIC in f.read():
                    good.append(p)
        except OSError:
            pass
    return max(good, key=os.path.getmtime) if good else ""


def nav_args(clock_publishers: int, mux_listeners: int, root: str = "~/.agv/generated") -> list[str]:
    args = time_args(clock_publishers)
    p = mux_params_file(mux_listeners, root)
    return args + ([f"nav_params_file:={p}"] if p else [])


def same_map(a: list[str], b: list[str]) -> bool:
    pick = lambda x: [v for v in (x or []) if str(v).startswith("map:=")]      # noqa: E731
    return pick(a) == pick(b)
