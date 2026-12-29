"""nav_runtime.py (4.32) — tham số khởi động Nav2 / SLAM theo nơi đang chạy (Gazebo hay xe thật). Thuần Python.

navigation.launch.py và mapping.launch.py mặc định dùng giờ mô phỏng. HMI trên xe thật gọi không kèm gì thì mọi node chờ
/clock không bao giờ có: Nav2 báo đã chạy mà xe đứng im.
"""
from __future__ import annotations

import glob
import os

MUX_TOPIC = "/cmd_vel_auto"          # đầu vào của mode_manager (agv_control) dành cho Nav2


def has_mode_manager(node) -> bool:
    """mode_manager có chạy không: hỏi ai phát /agv/mode. 5.2.1: không đếm người nghe /cmd_vel_teleop như trước, vì behavior_server
    của Nav2 (AssistedTeleop) cũng nghe topic đó, nên lệnh lái mất hút khi xe không có mode_manager."""
    try:
        return int(node.count_publishers("/agv/mode")) > 0
    except Exception:
        return False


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
    from agv_hmi.core import nav_params as NV
    p = NV.merged_file(p) or p                             # 5.3: thông số Nav2 chỉnh trong Cài đặt
    return args + ([f"nav_params_file:={p}"] if p else [])


def safety_args(monitors: int, own: bool) -> list[str]:
    """5.1: launch phần cứng đã chạy safety_monitor thì Nav2 không chạy thêm một bộ nữa.

    Hai bộ cùng phát /cmd_vel_safe: bộ này chặn mà bộ kia cho đi thì motor nhận cả hai lệnh xen kẽ.
    monitors: số bộ đang phát /safety_state. own: một trong số đó do chính Nav2 HMI đang mở (sắp tắt) chạy."""
    return ["safety:=false"] if monitors - (1 if own else 0) > 0 else ["safety:=true"]


def same_map(a: list[str], b: list[str]) -> bool:
    pick = lambda x: [v for v in (x or []) if str(v).startswith("map:=")]      # noqa: E731
    x, y = pick(a), pick(b)
    if x == y:
        return True
    from agv_hmi.core.map_match import same_file                               # 5.5.5: bản gốc và bản trong kho Fleet là một: không khởi động lại Nav2
    return len(x) == len(y) == 1 and same_file(x[0][5:], y[0][5:])
