"""lane_core.py (4.28.0) — đi theo làn: đường THẲNG giữa hai điểm liên tiếp của lộ trình / đồ thị ACS.

Executive gửi đường này cho bộ điều khiển Nav2 (action ``follow_path`` của controller_server) thay vì
``navigate_to_pose`` (planner tự tìm đường, có thể đi chéo, cắt góc, và cây hành vi có thể tự xoay / lùi để gỡ kẹt).

  * Làn của bước NAVIGATE i = đoạn từ điểm NAVIGATE trước đó (cùng map) tới điểm i.
  * Xe phải đang ở trên làn (lệch ngang ≤ join_tol): đường bắt đầu từ hình chiếu của xe lên làn.
    Không có điểm trước (bước đầu) hoặc xe lệch xa làn -> "vào làn" bằng navigate_to_pose như cũ.
  * Hướng: các điểm của đường hướng dọc làn; điểm cuối mang hướng của điểm đích (để RPP quay tại chỗ ở cuối).
  * Gặp vật cản: RPP (use_collision_detection) / progress checker làm follow_path thất bại -> executive DỪNG CHỜ,
    thử lại mỗi retry_s. Tuỳ chọn: sau bypass_after_s giây cho phép lách (navigate_to_pose, planner vòng qua);
    sau give_up_s giây báo kẹt (FAILED E043). 0 = không bao giờ.
"""
from __future__ import annotations

import math
from dataclasses import dataclass

BREAK_ACTIONS = frozenset({"SWITCH_MAP"})   # sau đổi map: không còn làn nối tiếp


def lane_start(steps: list, idx: int, nav_actions) -> tuple[float, float] | None:
    """Điểm đầu làn của bước idx = pose của bước điều hướng gần nhất phía trước (cùng map). None nếu không có."""
    for j in range(idx - 1, -1, -1):
        s = steps[j]
        act = str(s.get("action", "NAVIGATE")).upper()
        if act in BREAK_ACTIONS:
            return None
        if act == "UNDOCK_CONVEYOR" and ((s.get("params") or {}).get("profile") or {}).get("station"):
            return None                           # 5.5.1: xe vừa tự chạy qua giá, ra ở chỗ khác điểm chờ: không vẽ làn từ điểm chờ xuyên qua giá
        if act in nav_actions:
            if (s.get("params") or {}).get("reverse"):
                return None                       # vừa lùi ra khỏi cabin thang: vào làn lại bằng planner
            p = s.get("pose") if isinstance(s.get("pose"), dict) else s
            try:
                return float(p["x"]), float(p["y"])
            except (KeyError, TypeError, ValueError):
                return None
    return None


def project(robot: tuple[float, float], a: tuple[float, float], b: tuple[float, float]) -> tuple[float, float, float]:
    """(t, lệch ngang, độ dài làn): t = quãng dọc làn từ a (m, có thể âm / vượt), lệch ngang ≥ 0."""
    dx, dy = b[0] - a[0], b[1] - a[1]
    L = math.hypot(dx, dy)
    if L < 1e-6:
        return 0.0, math.hypot(robot[0] - a[0], robot[1] - a[1]), 0.0
    ux, uy = dx / L, dy / L
    rx, ry = robot[0] - a[0], robot[1] - a[1]
    t = rx * ux + ry * uy
    lat = abs(-rx * uy + ry * ux)
    return t, lat, L


def join_point(robot, a, b, join_tol: float = 0.5) -> tuple[float, float] | None:
    """Điểm bắt đầu đường trên làn (hình chiếu của xe). None nếu xe lệch làn > join_tol hoặc ở ngoài đoạn
    (lùi trước điểm đầu hơn join_tol / đã vượt quá điểm cuối hơn join_tol)."""
    t, lat, L = project(robot, a, b)
    if lat > join_tol or t < -join_tol or t > L + join_tol:
        return None
    t = max(0.0, min(L, t))
    if L < 1e-6:
        return a
    return a[0] + (b[0] - a[0]) * t / L, a[1] + (b[1] - a[1]) * t / L


def straight_path(p0, p1, end_yaw: float, step: float = 0.05) -> list[tuple[float, float, float]]:
    """Các điểm (x, y, yaw) cách nhau ``step`` m trên đoạn p0 -> p1. Điểm cuối mang ``end_yaw``."""
    dx, dy = p1[0] - p0[0], p1[1] - p0[1]
    L = math.hypot(dx, dy)
    if L < step:                                   # đã ở đích: chỉ còn quay về hướng đích
        return [(p1[0], p1[1], end_yaw), (p1[0], p1[1], end_yaw)]
    yaw = math.atan2(dy, dx)
    n = max(1, int(math.ceil(L / step)))
    pts = [(p0[0] + dx * i / n, p0[1] + dy * i / n, yaw) for i in range(n)]
    pts.append((p1[0], p1[1], end_yaw))
    return pts


@dataclass
class BlockWait:
    """Đếm thời gian xe đứng chờ vật cản trên làn của BƯỚC hiện tại."""
    retry_s: float = 2.0
    bypass_after_s: float = 0.0      # 0 = không bao giờ lách
    give_up_s: float = 0.0           # 0 = chờ mãi
    since: float | None = None
    last_try: float = 0.0
    tries: int = 0

    def reset(self) -> None:
        self.since, self.last_try, self.tries = None, 0.0, 0

    def on_fail(self, now: float) -> None:
        if self.since is None:
            self.since = now
        self.last_try = now

    def waited(self, now: float) -> float:
        return 0.0 if self.since is None else now - self.since

    def decide(self, now: float) -> str:
        """'give_up' | 'bypass' | 'retry' | 'wait'."""
        w = self.waited(now)
        if self.give_up_s > 0 and w >= self.give_up_s:
            return "give_up"
        if self.bypass_after_s > 0 and w >= self.bypass_after_s:
            return "bypass"
        if now - self.last_try >= self.retry_s:
            return "retry"
        return "wait"


# --------------------------------------------------------------------------- 4.28.1: qua giao lộ không dừng
# Một chuỗi bước NAVIGATE liên tiếp có pass_through -> MỘT đường liền: làn thẳng, ở mỗi giao lộ bo cung bán kính
# ``fillet_r`` (tiếp tuyến với hai làn). Xe đi vào giao lộ theo làn, cua qua sát tâm (cách tâm r·(1/cos(θ/2) − 1)
# theo hình học; thực tế RPP còn cắt thêm theo tầm nhìn trước ~0.5 m ở tốc độ thấp), rồi đi tiếp theo làn mới.
STRAIGHT_COS = math.cos(math.radians(10.0))   # rẽ dưới 10° coi như đi thẳng: không giảm tốc
MAX_PASS_TURN_DEG = 150.0      # rẽ gắt hơn (quay đầu) -> không bo được -> dừng tại tâm và quay tại chỗ


def unit(a, b):
    dx, dy = b[0] - a[0], b[1] - a[1]
    L = math.hypot(dx, dy)
    return (dx / L, dy / L, L) if L > 1e-6 else (0.0, 0.0, 0.0)


def turn_deg(a, c, b) -> float:
    """Góc rẽ tại c (0 = đi thẳng, 180 = quay đầu)."""
    ux, uy, l1 = unit(a, c)
    vx, vy, l2 = unit(c, b)
    if l1 == 0 or l2 == 0:
        return 0.0
    return math.degrees(math.acos(max(-1.0, min(1.0, ux * vx + uy * vy))))


def corner_info(a, c, b) -> tuple[tuple[float, float], tuple[float, float], tuple[float, float]]:
    """(tâm giao lộ, hướng vào, hướng ra) để nhận biết xe đã qua góc."""
    ux, uy, _ = unit(a, c)
    vx, vy, _ = unit(c, b)
    return (c[0], c[1]), (ux, uy), (vx, vy)


def passed_corner(robot, corner, u_in, u_out, max_dist: float = 3.0) -> bool:
    """Xe đã qua giao lộ: ở phía "ra" của đường phân giác góc và còn gần giao lộ."""
    rx, ry = robot[0] - corner[0], robot[1] - corner[1]
    if math.hypot(rx, ry) > max_dist:
        return False
    bx, by = u_in[0] + u_out[0], u_in[1] + u_out[1]
    if math.hypot(bx, by) < 1e-6:                 # quay đầu: không dùng (chuỗi không chứa góc này)
        return False
    return rx * bx + ry * by >= 0.0


def polyline_path(points: list, end_yaw: float, fillet_r: float = 0.5,
                  step: float = 0.05) -> list[tuple[float, float, float]]:
    """Đường liền qua các điểm; bo cung tại mỗi điểm giữa. Điểm cuối mang ``end_yaw``."""
    pts = [tuple(map(float, p[:2])) for p in points]
    dedup = [pts[0]]
    for p in pts[1:]:
        if math.hypot(p[0] - dedup[-1][0], p[1] - dedup[-1][1]) > 1e-3:
            dedup.append(p)
    pts = dedup
    if len(pts) < 2:
        return [(pts[0][0], pts[0][1], end_yaw), (pts[0][0], pts[0][1], end_yaw)]
    # điểm tiếp tuyến vào / ra cho từng góc giữa
    seg_start = [pts[0]]
    arcs = []
    for i in range(1, len(pts) - 1):
        a, c, b = pts[i - 1], pts[i], pts[i + 1]
        ux, uy, l1 = unit(a, c)
        vx, vy, l2 = unit(c, b)
        th = math.radians(turn_deg(a, c, b))
        if th < math.radians(3.0) or fillet_r <= 0:
            arcs.append(None)
            seg_start.append(c)
            continue
        d = fillet_r * math.tan(th / 2.0)
        d = min(d, 0.45 * l1, 0.45 * l2)
        r = d / math.tan(th / 2.0)
        p0 = (c[0] - ux * d, c[1] - uy * d)
        p1 = (c[0] + vx * d, c[1] + vy * d)
        s = 1.0 if ux * vy - uy * vx > 0 else -1.0            # rẽ trái +1, rẽ phải -1
        ctr = (p0[0] - s * uy * r, p0[1] + s * ux * r)
        arcs.append((p0, p1, ctr, r, s))
        seg_start.append(p1)
    out: list[tuple[float, float, float]] = []

    def line(p, q):
        dx, dy = q[0] - p[0], q[1] - p[1]
        L = math.hypot(dx, dy)
        if L < 1e-6:
            return
        yaw = math.atan2(dy, dx)
        n = max(1, int(math.ceil(L / step)))
        out.extend((p[0] + dx * k / n, p[1] + dy * k / n, yaw) for k in range(n))

    cur = pts[0]
    for i in range(1, len(pts) - 1):
        arc = arcs[i - 1]
        if arc is None:
            line(cur, pts[i])
            cur = pts[i]
            continue
        p0, p1, ctr, r, s = arc
        line(cur, p0)
        a0 = math.atan2(p0[1] - ctr[1], p0[0] - ctr[0])
        a1 = math.atan2(p1[1] - ctr[1], p1[0] - ctr[0])
        da = (a1 - a0 + math.pi) % (2 * math.pi) - math.pi
        m = max(2, int(math.ceil(abs(da) * r / step)))
        for k in range(m):
            ang = a0 + da * k / m
            out.append((ctr[0] + r * math.cos(ang), ctr[1] + r * math.sin(ang), ang + s * math.pi / 2))
        cur = p1
    line(cur, pts[-1])
    out.append((pts[-1][0], pts[-1][1], end_yaw))
    return out


def corner_speed(dist_to_corner: float, v_corner: float, decel: float, margin: float = 0.3) -> float:
    """Tốc độ cho phép khi còn cách giao lộ ``dist`` m: giảm đều về ``v_corner`` (giảm tốc ``decel``)."""
    return math.sqrt(v_corner * v_corner + 2.0 * max(0.05, decel) * max(0.0, dist_to_corner - margin))
