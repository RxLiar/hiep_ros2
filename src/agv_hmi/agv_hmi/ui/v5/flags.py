"""Cờ các nước cho chỗ chọn ngôn ngữ (5.1.1). Vẽ bằng mã: không cần tệp ảnh, không phụ thuộc phông emoji của máy."""
from __future__ import annotations

import math
from functools import lru_cache

from PyQt6.QtCore import QPointF, QRectF, Qt
from PyQt6.QtGui import QColor, QIcon, QPainter, QPainterPath, QPen, QPixmap, QPolygonF

W, H = 60.0, 40.0                                                 # mọi cờ vẽ trên khung 3:2 này rồi thu về cỡ cần


def _star(p, cx, cy, r, col, rot=-90.0):
    pts = [QPointF(cx + (r if i % 2 == 0 else r * .382) * math.cos(math.radians(rot + 36 * i)),
                   cy + (r if i % 2 == 0 else r * .382) * math.sin(math.radians(rot + 36 * i))) for i in range(10)]
    p.setBrush(QColor(col)); p.drawPolygon(QPolygonF(pts))


def _vi(p):
    p.fillRect(QRectF(0, 0, W, H), QColor("#DA251D")); _star(p, 30, 20.6, 12, "#FFFF00")


def _zh(p):
    p.fillRect(QRectF(0, 0, W, H), QColor("#EE1C25")); _star(p, 10, 10, 6, "#FFFF00")
    for x, y in ((20, 4), (24, 8), (24, 14), (20, 18)):
        _star(p, x, y, 2.2, "#FFFF00", math.degrees(math.atan2(10 - y, 10 - x)))


def _ja(p):
    p.fillRect(QRectF(0, 0, W, H), QColor("#FFFFFF")); p.setBrush(QColor("#BC002D")); p.drawEllipse(QPointF(30, 20), 12, 12)


def _en(p):
    p.fillRect(QRectF(0, 0, W, H), QColor("#012169")); c = QPointF(30, 20)
    flat = Qt.PenCapStyle.FlatCap; corners = [QPointF(0, 0), QPointF(W, 0), QPointF(W, H), QPointF(0, H)]
    p.setPen(QPen(QColor("#FFFFFF"), 8, Qt.PenStyle.SolidLine, flat)); p.drawLine(corners[0], corners[2]); p.drawLine(corners[1], corners[3])
    mids = [QPointF(30, 0), QPointF(W, 20), QPointF(30, H), QPointF(0, 20)]
    for i, k in enumerate(corners):                               # chéo đỏ lệch về một bên theo chiều chong chóng
        clip = QPainterPath(); clip.addPolygon(QPolygonF([c, k, (mids[3], mids[0], mids[1], mids[2])[i]])); clip.closeSubpath()
        p.save(); p.setClipPath(clip, Qt.ClipOperation.IntersectClip); p.setPen(QPen(QColor("#C8102E"), 5.4, Qt.PenStyle.SolidLine, flat)); p.drawLine(c, k); p.restore()
    for col, w in (("#FFFFFF", 13.3), ("#C8102E", 8.0)):
        p.setPen(QPen(QColor(col), w, Qt.PenStyle.SolidLine, flat)); p.drawLine(QPointF(30, 0), QPointF(30, H)); p.drawLine(QPointF(0, 20), QPointF(W, 20))


def _ko(p):
    p.fillRect(QRectF(0, 0, W, H), QColor("#FFFFFF")); a = math.degrees(math.atan2(2, 3)); red, blue = QColor("#CD2E3A"), QColor("#0047A0")
    p.save(); p.translate(30, 20); p.rotate(a); r = 10.0; box = QRectF(-r, -r, 2 * r, 2 * r)
    p.setBrush(red); p.drawPie(box, 0, 180 * 16); p.setBrush(blue); p.drawPie(box, 180 * 16, 180 * 16)
    p.setBrush(red); p.drawEllipse(QPointF(-r / 2, 0), r / 2, r / 2); p.setBrush(blue); p.drawEllipse(QPointF(r / 2, 0), r / 2, r / 2); p.restore()
    p.setBrush(QColor("#000000"))
    for ang, bars in ((180 + a, "111"), (-a, "010"), (180 - a, "101"), (a, "000")):      # trên trái, trên phải, dưới trái, dưới phải (từ trong ra)
        p.save(); p.translate(30, 20); p.rotate(ang)
        for i, b in enumerate(bars):
            x = 15 + i * 2.5
            for y, h in (((-5, 10),) if b == "1" else ((-5, 4.6), (.4, 4.6))):
                p.drawRect(QRectF(x, y, 1.7, h))
        p.restore()


_DRAW = {"vi": _vi, "en": _en, "ko": _ko, "ja": _ja, "zh": _zh}


def paint_flag(p: QPainter, code: str, x: float, y: float, h: float) -> None:
    """Vẽ cờ cao h, rộng 1,5 h, bo góc nhẹ, có viền mảnh để cờ nền trắng không lẫn vào nền."""
    r = QRectF(x, y, h * 1.5, h); clip = QPainterPath(); clip.addRoundedRect(r, h * .14, h * .14)
    p.save(); p.setRenderHint(QPainter.RenderHint.Antialiasing); p.setClipPath(clip); p.translate(x, y); p.scale(h / H, h / H)
    p.setPen(Qt.PenStyle.NoPen); _DRAW.get(code, _en)(p); p.restore()
    p.save(); p.setRenderHint(QPainter.RenderHint.Antialiasing); p.setPen(QPen(QColor(12, 44, 77, 70), 1)); p.setBrush(Qt.BrushStyle.NoBrush); p.drawPath(clip); p.restore()


@lru_cache(maxsize=32)
def flag_pixmap(code: str, h: int = 20, dpr: float = 3.0) -> QPixmap:
    pm = QPixmap(int((h * 1.5 + 2) * dpr), int((h + 2) * dpr)); pm.setDevicePixelRatio(dpr); pm.fill(Qt.GlobalColor.transparent)
    p = QPainter(pm); paint_flag(p, code, 1, 1, h); p.end(); return pm


def flag_icon(code: str, h: int = 20) -> QIcon:
    return QIcon(flag_pixmap(code, h))
