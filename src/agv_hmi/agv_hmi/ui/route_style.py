"""route_style.py — MỘT cách vẽ lộ trình dùng chung cho Navigation, Routes và Fleet (4.16).

Ký hiệu theo LOẠI điểm (đơn giản, khác hình + khác màu, không dùng cờ/nhà):

    work     ● tròn      xanh dương
    home     ■ vuông     xanh lá
    junction ▲ tam giác  tím
    charge   ⚡ tia sét   vàng cam
    end      ● tròn      đỏ, chữ "E"

Điểm cũ chưa có loại: tròn; điểm đầu xanh lá, còn lại xanh dương, E đỏ (như trước 4.15).

Mọi kích thước tính theo "đơn vị màn hình × k". MapWidget đang scale painter theo zoom nên truyền k = 1/zoom;
widget không scale (Fleet) truyền k = 1.
"""
from __future__ import annotations

import math
from typing import Callable, Iterable, Optional

from PyQt6.QtCore import QPointF, QRectF, Qt
from PyQt6.QtGui import (
    QBrush, QColor, QFont, QIcon, QPainter, QPen, QPixmap, QPolygonF,
)

# ── Bảng ký hiệu (một nơi duy nhất) ──────────────────────────────────
WORK, HOME, JUNCTION, CHARGE, END = "work", "home", "junction", "charge", "end"
ELEVATOR = "elevator"                  # 4.19: cửa thang máy — ô vuông xanh ngọc có mũi tên lên/xuống
TYPE_COLOR = {
    ELEVATOR: QColor(20, 184, 166),    # xanh ngọc
    WORK: QColor(59, 130, 246),        # xanh dương
    HOME: QColor(34, 197, 94),         # xanh lá
    JUNCTION: QColor(168, 85, 247),    # tím
    CHARGE: QColor(250, 176, 5),       # vàng cam
    END: QColor(239, 68, 68),          # đỏ
}
TYPE_SHAPE = {WORK: "circle", HOME: "square", JUNCTION: "triangle", CHARGE: "bolt", END: "circle",
              ELEVATOR: "lift"}
STATUS_RING = {                        # vòng ngoài thể hiện tiến độ chạy
    "moving": QColor(56, 189, 248),
    "task": QColor(251, 146, 60),
    "stuck": QColor(239, 68, 68),
}
LINE_COLOR = QColor(88, 166, 255)
_BOLT = [(0.18, -1.0), (-0.62, 0.12), (-0.06, 0.12), (-0.22, 1.0), (0.62, -0.18), (0.06, -0.18)]


# ── Chuẩn hoá đầu vào ────────────────────────────────────────────────
def to_items(wps: Iterable) -> list[dict]:
    """Nhận dict waypoint HOẶC tuple (x, y, label[, name[, type[, node]]]) -> list dict thống nhất."""
    out: list[dict] = []
    for w in wps or []:
        if isinstance(w, dict):
            out.append({"x": float(w.get("x", 0.0)), "y": float(w.get("y", 0.0)),
                        "label": str(w.get("label", "")), "name": str(w.get("name", "") or ""),
                        "type": str(w.get("type", "") or ""), "node": str(w.get("node", "") or "")})
        else:
            t = tuple(w)
            out.append({"x": float(t[0]), "y": float(t[1]), "label": str(t[2]),
                        "name": str(t[3]) if len(t) > 3 and t[3] else "",
                        "type": str(t[4]) if len(t) > 4 and t[4] else "",
                        "node": str(t[5]) if len(t) > 5 and t[5] else ""})
    return out


def kind_of(it: dict, idx: int) -> str:
    t = it.get("type", "")
    if t in TYPE_COLOR:
        return t
    if it.get("label") == "E":
        return END
    return WORK


def color_of(it: dict, idx: int) -> QColor:
    t = it.get("type", "")
    if t in TYPE_COLOR:
        return TYPE_COLOR[t]
    if it.get("label") == "E":
        return TYPE_COLOR[END]
    return TYPE_COLOR[HOME] if idx == 0 else TYPE_COLOR[WORK]   # điểm cũ: đầu xanh lá, còn lại xanh dương


# ── Ký hiệu ──────────────────────────────────────────────────────────
def _shape_path(p: QPainter, shape: str, cx: float, cy: float, r: float) -> None:
    if shape == "square":
        p.drawRoundedRect(QRectF(cx - r * 0.9, cy - r * 0.9, r * 1.8, r * 1.8), r * 0.25, r * 0.25)
    elif shape == "triangle":
        p.drawPolygon(QPolygonF([QPointF(cx, cy - r * 1.2), QPointF(cx + r * 1.1, cy + r * 0.85),
                                 QPointF(cx - r * 1.1, cy + r * 0.85)]))
    elif shape == "bolt":
        p.drawPolygon(QPolygonF([QPointF(cx + x * r * 1.05, cy + y * r * 1.05) for x, y in _BOLT]))
    else:
        p.drawEllipse(QPointF(cx, cy), r, r)


def draw_symbol(p: QPainter, cx: float, cy: float, kind: str, r: float, color: QColor, *,
                label: str = "", k: float = 1.0, dim: bool = False, outline: bool = True) -> None:
    """Vẽ một ký hiệu điểm. Nhãn nằm trong hình (riêng tia sét: huy hiệu nhỏ góc dưới phải)."""
    shape = TYPE_SHAPE.get(kind, "circle")
    p.save()
    if dim:
        p.setOpacity(0.6)
    p.setBrush(QBrush(color))
    p.setPen(QPen(QColor(255, 255, 255, 230) if outline else Qt.PenStyle.NoPen, max(1.0, 1.6 * k)))
    if shape == "bolt":
        # tia sét: nền tối tròn để dễ thấy trên map sáng, sét vàng nổi lên
        p.setBrush(QBrush(QColor(31, 41, 55, 235)))
        p.drawEllipse(QPointF(cx, cy), r * 1.05, r * 1.05)
        p.setBrush(QBrush(color))
        p.setPen(QPen(QColor(255, 255, 255, 235), max(0.8, 1.0 * k)))
        _shape_path(p, "bolt", cx, cy, r * 0.82)
        if label:
            bf = QFont(); bf.setPixelSize(max(7, int(8 * k))); bf.setWeight(QFont.Weight.Bold); p.setFont(bf)
            br = r * 0.62
            bx, by = cx + r * 0.95, cy + r * 0.95
            p.setBrush(QBrush(QColor(255, 255, 255))); p.setPen(QPen(QColor(31, 41, 55), max(0.8, 1.0 * k)))
            p.drawEllipse(QPointF(bx, by), br, br)
            p.setPen(QPen(QColor(20, 30, 45)))
            p.drawText(QRectF(bx - br, by - br, br * 2, br * 2), Qt.AlignmentFlag.AlignCenter, label)
        p.restore()
        return
    if shape == "lift":
        p.drawRoundedRect(QRectF(cx - r, cy - r, r * 2, r * 2), r * 0.2, r * 0.2)
        p.setBrush(QBrush(QColor(255, 255, 255)))
        p.setPen(Qt.PenStyle.NoPen)
        a = r * 0.42
        p.drawPolygon(QPolygonF([QPointF(cx - a, cy - r * 0.15), QPointF(cx, cy - r * 0.7), QPointF(cx + a, cy - r * 0.15)]))
        p.drawPolygon(QPolygonF([QPointF(cx - a, cy + r * 0.15), QPointF(cx, cy + r * 0.7), QPointF(cx + a, cy + r * 0.15)]))
        p.restore()
        return
    _shape_path(p, shape, cx, cy, r)
    if label:
        f = QFont(); f.setPixelSize(max(7, int(9 * k))); f.setWeight(QFont.Weight.Bold); p.setFont(f)
        p.setPen(QPen(QColor(255, 255, 255)))
        dy = r * 0.22 if shape == "triangle" else 0.0
        p.drawText(QRectF(cx - r, cy - r + dy, r * 2, r * 2), Qt.AlignmentFlag.AlignCenter, label)
    p.restore()


def type_icon(kind: str, size: int = 18) -> QIcon:
    """Icon đúng ký hiệu trên map cho combo / danh sách (không dùng emoji)."""
    scale = 2
    pm = QPixmap(size * scale, size * scale)
    pm.fill(Qt.GlobalColor.transparent)
    p = QPainter(pm)
    p.setRenderHint(QPainter.RenderHint.Antialiasing)
    r = size * scale * 0.36
    col = TYPE_COLOR.get(kind, TYPE_COLOR[WORK])
    draw_symbol(p, size * scale / 2, size * scale / 2, kind, r, col, k=scale * 0.6)
    p.end()
    pm.setDevicePixelRatio(scale)
    return QIcon(pm)


# ── Đường đi + điểm ──────────────────────────────────────────────────
def _arrow(p: QPainter, mx: float, my: float, ang: float, a: float, color: QColor) -> None:
    tip = QPointF(mx + math.cos(ang) * a, my + math.sin(ang) * a)
    l = QPointF(mx - math.cos(ang) * a + math.sin(ang) * a * 0.7, my - math.sin(ang) * a - math.cos(ang) * a * 0.7)
    r = QPointF(mx - math.cos(ang) * a - math.sin(ang) * a * 0.7, my - math.sin(ang) * a + math.cos(ang) * a * 0.7)
    p.setPen(Qt.PenStyle.NoPen)
    p.setBrush(QBrush(color))
    p.drawPolygon(QPolygonF([tip, l, r]))


def draw_segments(p: QPainter, items: list[dict], to_px: Callable, k: float, *,
                  color: QColor = LINE_COLOR, status: Optional[dict] = None,
                  show_dist: bool = True, width: float = 2.5, alpha: int = 210) -> None:
    """Đường nối thẳng theo thứ tự lượt ghé, mũi tên hướng, (khoảng cách). Bỏ qua điểm E.

    Đi A→B rồi B→A: hai chiều lệch song song để thấy cả hai. Đoạn đã xong (status=="done") mờ đi.
    """
    status = status or {}
    seq = [(i, it) for i, it in enumerate(items) if it.get("label") != "E" and it.get("type") != END]
    if len(seq) < 2:
        return

    def key(it):
        return (round(it["x"], 3), round(it["y"], 3))

    pairs = {(key(a), key(b)) for (_, a), (_, b) in zip(seq, seq[1:])}
    p.save()
    fnt = QFont(); fnt.setPixelSize(max(7, int(10 * k)))
    for (i0, a), (i1, b) in zip(seq, seq[1:]):
        p0, p1 = to_px(a["x"], a["y"]), to_px(b["x"], b["y"])
        p0 = (p0.x(), p0.y()) if hasattr(p0, "x") else tuple(p0)
        p1 = (p1.x(), p1.y()) if hasattr(p1, "x") else tuple(p1)
        dx, dy = p1[0] - p0[0], p1[1] - p0[1]
        dl = math.hypot(dx, dy)
        if dl < 1e-6:
            continue
        if (key(b), key(a)) in pairs:
            off = max(3.0, 5.0 * k)
            ox, oy = -dy / dl * off, dx / dl * off
            p0, p1 = (p0[0] + ox, p0[1] + oy), (p1[0] + ox, p1[1] + oy)
        done = status.get(i1) == "done"
        c = QColor(color); c.setAlpha(90 if done else alpha)
        pen = QPen(c, max(1.5 * k, width * k))
        pen.setStyle(Qt.PenStyle.SolidLine if done else Qt.PenStyle.DashLine)
        pen.setCapStyle(Qt.PenCapStyle.RoundCap)
        p.setPen(pen); p.setBrush(Qt.BrushStyle.NoBrush)
        p.drawLine(QPointF(*p0), QPointF(*p1))
        ang = math.atan2(p1[1] - p0[1], p1[0] - p0[0])
        mx, my = (p0[0] + p1[0]) / 2.0, (p0[1] + p1[1]) / 2.0
        a_sz = max(6.0, 9.0 * k)
        ac = QColor(color); ac.setAlpha(110 if done else 235)
        _arrow(p, mx, my, ang, a_sz, ac)
        if show_dist:
            d = math.hypot(b["x"] - a["x"], b["y"] - a["y"])
            p.setFont(fnt)
            fm = p.fontMetrics()
            txt = f"{d:.1f} m"
            off = a_sz * 1.9
            cx, cy = mx - math.sin(ang) * off, my + math.cos(ang) * off
            tw, th = fm.horizontalAdvance(txt), fm.height()
            pad = max(2.0, 3.0 * k)
            pill = QRectF(cx - tw / 2.0 - pad, cy - th / 2.0 - pad / 2.0, tw + 2 * pad, th + pad)
            p.setPen(Qt.PenStyle.NoPen); p.setBrush(QBrush(QColor(255, 255, 255, 225)))
            p.drawRoundedRect(pill, 4, 4)
            p.setPen(QPen(QColor(20, 40, 70)))
            p.drawText(pill, Qt.AlignmentFlag.AlignCenter, txt)
    p.restore()


def draw_points(p: QPainter, items: list[dict], to_px: Callable, k: float, *,
                selected: int = -1, status: Optional[dict] = None, show_names: bool = True,
                scale: float = 1.0, dim: bool = False) -> None:
    """Vẽ ký hiệu điểm. Nút ghé nhiều lần: lượt đầu vẽ ký hiệu, các lượt sau là huy hiệu số nhỏ cạnh nút."""
    status = status or {}
    seen: dict = {}
    base_r = max(7.0, 10.0 * k) * scale
    for idx, it in enumerate(items):
        pt = to_px(it["x"], it["y"])
        px, py = (pt.x(), pt.y()) if hasattr(pt, "x") else pt
        kind = kind_of(it, idx)
        node = it.get("node", "")
        nth = seen.get(node, 0) if node else 0
        if node:
            seen[node] = nth + 1
        st = status.get(idx, "")
        ring = STATUS_RING.get(st)
        r = base_r * (0.85 if kind == JUNCTION else 1.0)

        if nth > 0:                                     # lượt ghé lại: huy hiệu
            ang = math.radians(-40 - 80 * (nth - 1))
            rb = max(6.0, 8.0 * k) * scale
            bx = px + (base_r + rb * 1.1) * math.cos(ang)
            by = py + (base_r + rb * 1.1) * math.sin(ang)
            if idx == selected:
                _selection_ring(p, bx, by, rb + max(2.0, 3.0 * k), k)
            elif ring:
                _ring(p, bx, by, rb + max(2.0, 3.0 * k), ring, k)
            p.save()
            if st == "done" or dim:
                p.setOpacity(0.5)
            p.setBrush(QBrush(QColor(255, 255, 255)))
            p.setPen(QPen(color_of(it, idx), max(1.5, 2.0 * k)))
            p.drawEllipse(QPointF(bx, by), rb, rb)
            bf = QFont(); bf.setPixelSize(max(7, int(8 * k))); bf.setWeight(QFont.Weight.Bold); p.setFont(bf)
            p.setPen(QPen(QColor(20, 40, 70)))
            p.drawText(QRectF(bx - rb, by - rb, rb * 2, rb * 2), Qt.AlignmentFlag.AlignCenter, it.get("label", ""))
            p.restore()
            continue

        if idx == selected:
            _selection_ring(p, px, py, r * 1.35 + max(3.0, 4.0 * k), k)
        elif ring:
            _ring(p, px, py, r * 1.35 + max(2.0, 3.0 * k), ring, k)
        draw_symbol(p, px, py, kind, r, color_of(it, idx), label=it.get("label", ""), k=k,
                    dim=(st == "done") or dim)
        if st == "done":                                # dấu ✓ nhỏ
            cr = max(4.5, 6.0 * k) * scale
            cx, cy = px + r * 0.9, py - r * 0.9
            p.save()
            p.setBrush(QBrush(QColor(34, 197, 94))); p.setPen(QPen(QColor(255, 255, 255), max(1.0, 1.2 * k)))
            p.drawEllipse(QPointF(cx, cy), cr, cr)
            p.setPen(QPen(QColor(255, 255, 255), max(1.2, 1.6 * k), Qt.PenStyle.SolidLine, Qt.PenCapStyle.RoundCap))
            p.drawPolyline(QPolygonF([QPointF(cx - cr * 0.5, cy), QPointF(cx - cr * 0.1, cy + cr * 0.4),
                                      QPointF(cx + cr * 0.5, cy - cr * 0.4)]))
            p.restore()

        name = it.get("name", "")
        if show_names and name:                         # thẻ tên bên phải
            p.save()
            tf = QFont(); tf.setPixelSize(max(8, int(11 * k))); tf.setWeight(QFont.Weight.DemiBold)
            p.setFont(tf)
            fm = p.fontMetrics()
            tw, th = fm.horizontalAdvance(name), fm.height()
            pad = max(2.0, 4.0 * k)
            rect = QRectF(px + r * 1.3 + pad, py - th / 2.0 - pad / 2.0, tw + pad * 2, th + pad)
            p.setPen(Qt.PenStyle.NoPen); p.setBrush(QBrush(QColor(13, 17, 23, 215)))
            p.drawRoundedRect(rect, 4, 4)
            p.setPen(QPen(QColor(255, 255, 255)))
            p.drawText(rect, Qt.AlignmentFlag.AlignCenter, name)
            p.restore()


def _selection_ring(p: QPainter, cx: float, cy: float, r: float, k: float) -> None:
    """Vòng chọn: trắng viền tối (thấy rõ trên cả nền sáng lẫn tối)."""
    p.save()
    p.setBrush(Qt.BrushStyle.NoBrush)
    p.setPen(QPen(QColor(15, 23, 42, 230), max(3.0, 5.0 * k)))
    p.drawEllipse(QPointF(cx, cy), r, r)
    p.setPen(QPen(QColor(255, 255, 255), max(1.5, 2.5 * k)))
    p.drawEllipse(QPointF(cx, cy), r, r)
    p.restore()


def _ring(p: QPainter, cx: float, cy: float, r: float, color: QColor, k: float) -> None:
    p.save()
    p.setBrush(Qt.BrushStyle.NoBrush)
    p.setPen(QPen(color, max(2.0, 3.0 * k)))
    p.drawEllipse(QPointF(cx, cy), r, r)
    p.restore()


def draw_route(p: QPainter, items: list[dict], to_px: Callable, k: float, *,
               overlay: bool = True, selected: int = -1, status: Optional[dict] = None,
               color: QColor = LINE_COLOR, show_names: bool = True, show_dist: bool = True,
               width: float = 2.5, scale: float = 1.0, dim: bool = False) -> None:
    """Một lệnh vẽ trọn lộ trình: đường nối (nếu overlay) rồi các điểm."""
    if overlay:
        draw_segments(p, items, to_px, k, color=color, status=status, show_dist=show_dist, width=width)
    draw_points(p, items, to_px, k, selected=selected, status=status, show_names=show_names,
                scale=scale, dim=dim)


def legend_items() -> list[tuple[str, str]]:
    """(kind, khoá i18n) theo thứ tự hiển thị chú giải."""
    return [(WORK, "navp_type_work"), (HOME, "navp_type_home"), (JUNCTION, "navp_type_junction"),
            (CHARGE, "navp_type_charge"), (ELEVATOR, "navp_type_elevator"), (END, "navp_type_end")]


def make_legend(tr, parent=None, columns: int = 3):
    """Widget chú giải ký hiệu (icon + tên loại), dùng ở Navigation và Routes."""
    from PyQt6.QtWidgets import QGridLayout, QLabel, QWidget
    w = QWidget(parent)
    g = QGridLayout(w)
    g.setContentsMargins(0, 0, 0, 0)
    g.setHorizontalSpacing(10)
    g.setVerticalSpacing(2)
    labels = []
    for n, (kind, key) in enumerate(legend_items()):
        cell = QWidget()
        from PyQt6.QtWidgets import QHBoxLayout
        hl = QHBoxLayout(cell)
        hl.setContentsMargins(0, 0, 0, 0)
        hl.setSpacing(4)
        ic = QLabel()
        ic.setPixmap(type_icon(kind, 16).pixmap(16, 16))
        tx = QLabel(tr(key))
        tx.setObjectName("StatusLabel")
        hl.addWidget(ic)
        hl.addWidget(tx)
        hl.addStretch()
        g.addWidget(cell, n // columns, n % columns)
        labels.append((tx, key))
    w._legend_labels = labels

    def retranslate():
        for tx, key in labels:
            tx.setText(tr(key))
    w.retranslate = retranslate
    return w
