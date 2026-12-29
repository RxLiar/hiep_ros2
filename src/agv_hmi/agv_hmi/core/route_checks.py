"""route_checks.py (4.25) — kiểm tra route có làm được với MODEL XE đang áp dụng không (trước khi chạy).
Không phụ thuộc Qt."""
from __future__ import annotations

from agv_hmi.core import robot_model as RM
from agv_hmi.core import station_model as SM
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
            st = SM.of(wp)                                       # 5.5
            if st and side and side != st["side"]:
                out.append(T("điểm {}: cài đặt nhận hàng đặt giá ở phía {}, băng tải chuyển phía {}", label, RM.SIDE_VI.get(st["side"], st["side"]), RM.SIDE_VI.get(side, side)))
        st = SM.of(wp)
        if st and profile and SM.errors(st, profile):
            out.append(T("điểm {}: cài đặt nhận hàng còn lỗi, mở lại để sửa", label))
    return out


# ---------------------------------------------------------------- 4.28: làn cắt qua vật cản cố định trên map
def lane_obstacle_issues(wps: list, grid, clearance_m: float = 0.3, occ_thresh: int = 65) -> list[str]:
    """Đoạn làn (điểm i -> i+1) đi qua ô bị chiếm trên map (tường, kệ...) trong bán kính clearance_m.
    grid: nav_msgs/OccupancyGrid hoặc vật có .info(width, height, resolution, origin.position.x/y) và .data.
    Trả danh sách cảnh báo; rỗng nếu không có map."""
    try:
        info = grid.info
        W, H, res = int(info.width), int(info.height), float(info.resolution)
        ox, oy = float(info.origin.position.x), float(info.origin.position.y)
        data = grid.data
    except (AttributeError, TypeError, ValueError):
        return []
    if W <= 0 or H <= 0 or res <= 0 or len(data) < W * H:
        return []
    import math
    r = max(0, int(math.ceil(clearance_m / res)))

    def blocked(x: float, y: float) -> bool:
        cx, cy = int((x - ox) / res), int((y - oy) / res)
        for j in range(cy - r, cy + r + 1):
            if not 0 <= j < H:
                continue
            row = j * W
            for i in range(cx - r, cx + r + 1):
                if 0 <= i < W and (i - cx) ** 2 + (j - cy) ** 2 <= r * r and data[row + i] >= occ_thresh:
                    return True
        return False

    out = []
    for k in range(len(wps) - 1):
        a, b = wps[k], wps[k + 1]
        try:
            (ax, ay), (bx, by) = SM.travel_points([a])[0][1], SM.travel_points([b])[0][0]      # 5.5: điểm nhận hàng: rời ở cuối đường ra, tới ở điểm chờ
        except (KeyError, TypeError, ValueError):
            continue
        L = math.hypot(bx - ax, by - ay)
        n = max(1, int(L / res))
        # bỏ 2 đầu (điểm làm việc sát băng tải / kệ là bình thường)
        skip = int(min(L / 2, clearance_m + 0.2) / max(L / n, 1e-6))
        if any(blocked(ax + (bx - ax) * i / n, ay + (by - ay) * i / n) for i in range(skip, n - skip + 1)):
            out.append(T("làn {} → {} cắt qua vật cản / tường trên map",
                         a.get("label", k + 1), b.get("label", k + 2)))
    return out
