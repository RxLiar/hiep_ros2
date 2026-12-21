"""route_checks.py (4.25) — kiểm tra route có làm được với MODEL XE đang áp dụng không (trước khi chạy).
Không phụ thuộc Qt."""
from __future__ import annotations

from agv_hmi.core import robot_model as RM
from agv_hmi.ui.i18n import T  # 4.26: chuỗi tiếng Việt -> bản dịch theo câu gốc


def transfer_issues(waypoints: list, profile: dict | None) -> list[str]:
    """Danh sách lỗi (rỗng = ổn): băng tải không có trên model, phía chuyển hàng model không làm được,
    docking khác phía với task."""
    devs = {d["id"]: d for d in RM.devices(profile)}
    out = []
    for i, wp in enumerate(waypoints or []):
        label = wp.get("label") or f"#{i + 1}"
        for t in wp.get("tasks", []) or []:
            if t.get("type") != "conveyor":
                continue
            ids = [int(x) for x in t.get("conveyor_ids", [1])]
            missing = [x for x in ids if x not in devs]
            if missing:
                out.append(T("điểm {}: băng tải {} không có trên model '{}'", label, missing, (profile or {}).get('name', '?')))
                continue
            side = t.get("side")
            if side:
                bad = [devs[x]["name"] for x in ids if side not in devs[x]["sides"]]
                if bad:
                    out.append(T("điểm {}: {} không chuyển hàng được phía {}", label, ', '.join(bad), RM.SIDE_VI.get(side, side)))
            dk = t.get("dock") or {}
            if dk.get("enabled") and side and dk.get("side") and dk["side"] != side:
                out.append(T("điểm {}: docking phía {} khác phía chuyển hàng {}", label, dk['side'], side))
    return out
