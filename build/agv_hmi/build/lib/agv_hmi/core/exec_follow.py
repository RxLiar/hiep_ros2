"""exec_follow.py - khi executive tự đổi order (gác chuyến để đi sạc, chạy tiếp sau khi đầy, ACS giao việc khác) thì HMI phải theo (5.1).

Executive đổi order_id: chuyến gốc "X" -> "AUTOCHG-..." (order_type CHARGE) -> "X-Rabcd" (phần còn lại của X). Trước 5.1 HMI chỉ nhận ra "X",
nên màn hình kẹt ở "Đang tới P2" suốt lúc sạc và cả sau khi xe đã chạy xong. Thuần Python, không Qt / ROS.
"""
from __future__ import annotations

import copy
from typing import Optional

ACTIVE = (1, 2, 3, 4, 8)            # EXECUTING, PAUSED, WAITING_TRANSFER, CHARGING, WAITING_CONFIRM
CANCELLED = 7
OWN, PARK, RESUMED, REPLACED, WAIT = "own", "park", "resumed", "replaced", "wait"


def classify(ms: dict, order: dict, accepted: bool, parked: bool) -> str:
    """ms: /agv/mission/state. order: order HMI đang theo. accepted: executive đã nhận order đó.
    OWN: đúng order này, phản chiếu như cũ. PARK: đã gác để đi sạc. RESUMED: phần còn lại chạy tiếp. REPLACED: lệnh khác thay chỗ. WAIT: bỏ qua."""
    oid, mine, st = str(ms.get("order_id") or ""), str(order.get("order_id") or ""), int(ms.get("state", 0) or 0)
    if oid == mine:
        if st == CANCELLED and str(ms.get("detail") or "").startswith("battery_low"):
            return PARK
        return WAIT if parked else OWN
    if mine and oid.startswith(mine[:40] + "-R"):
        return RESUMED
    if not accepted:
        return WAIT                                     # vừa gửi, executive còn báo order trước đó
    if str(ms.get("order_type") or "") == "CHARGE":
        return PARK if st in ACTIVE or parked else WAIT
    return REPLACED if st in ACTIVE else WAIT


def resumed_order(order: dict, ms: dict) -> Optional[dict]:
    """Phần còn lại của order: executive cắt bỏ các bước đầu nên số bước còn lại cho biết cắt ở đâu. meta.wp giữ nguyên số điểm gốc."""
    n, total = len(order.get("steps") or []), int(ms.get("total", 0) or 0)
    if not 0 < total <= n:
        return None
    o = copy.deepcopy(order); o["steps"] = o["steps"][n - total:]; o["order_id"] = str(ms["order_id"])
    return o
