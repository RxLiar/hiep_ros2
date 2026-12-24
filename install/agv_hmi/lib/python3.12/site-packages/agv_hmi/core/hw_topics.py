"""hw_topics.py (4.28.3) — tên topic phần cứng theo model xe (agv_config), không viết cứng trong HMI.

Trước 4.28.3 HMI nghe /emergency_stop trong khi node cầu PLC phát /agv/estop_hw: nhấn E-stop mà HMI không báo.
"""
from __future__ import annotations

from agv_hmi.core.speed_config import config_robot_id

DEFAULT_ESTOP_TOPIC = "/agv/estop_hw"


def estop_topic(robot_id: str | None = None) -> str:
    """topics.estop_hw của robot; không đọc được cấu hình thì dùng mặc định của hệ thống."""
    rid = robot_id or config_robot_id()
    if rid:
        try:
            from agv_config import loader
            topic = str(loader.resolve(rid).data["topics"]["estop_hw"]).strip()
            if topic.startswith("/"):
                return topic
        except Exception as exc:                       # thiếu agv_config / sai mã robot: HMI vẫn phải chạy
            print(f"[HMI] E-stop: không đọc được topic của {rid} ({exc}); dùng {DEFAULT_ESTOP_TOPIC}")
    return DEFAULT_ESTOP_TOPIC
