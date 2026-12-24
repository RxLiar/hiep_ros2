"""Vẽ biểu tượng Lucide bằng QPainter (nét, theo màu và cỡ bất kỳ, không cần QtSvg)."""
from __future__ import annotations

import re
from functools import lru_cache

from PyQt6.QtCore import QSize, Qt
from PyQt6.QtGui import QColor, QIcon, QPainter, QPainterPath, QPen, QPixmap
from PyQt6.QtWidgets import QWidget

from agv_hmi.ui.v5.icons_data import ICONS

_TOK = re.compile(r"([MLCZ])([^MLCZ ]*)")


@lru_cache(maxsize=512)
def icon_path(name: str) -> QPainterPath:
    p = QPainterPath()
    for op, a in _TOK.findall(ICONS.get(name, "")):
        v = [float(x) for x in a.split(",")] if a else []
        if op == "M":
            p.moveTo(*v)
        elif op == "L":
            p.lineTo(*v)
        elif op == "C":
            p.cubicTo(*v)
        else:
            p.closeSubpath()
    return p


def paint_icon(p: QPainter, name: str, x: float, y: float, size: float, color: QColor, width: float = 1.9) -> None:
    if name.startswith("flag:"):                                    # 5.1.1: cờ nước ở chỗ chọn ngôn ngữ
        from agv_hmi.ui.v5.flags import paint_flag
        h = size * .82; paint_flag(p, name[5:], x + (size - h * 1.5) / 2, y + (size - h) / 2, h); return
    p.save()
    p.setRenderHint(QPainter.RenderHint.Antialiasing)
    p.translate(x, y); p.scale(size / 24.0, size / 24.0)
    pen = QPen(QColor(color), width); pen.setCapStyle(Qt.PenCapStyle.RoundCap); pen.setJoinStyle(Qt.PenJoinStyle.RoundJoin)
    p.setPen(pen); p.setBrush(Qt.BrushStyle.NoBrush)
    p.drawPath(icon_path(name))
    p.restore()


@lru_cache(maxsize=512)
def _pm(name: str, size: int, color: str, width: float) -> QPixmap:
    pm = QPixmap(size * 2, size * 2); pm.fill(Qt.GlobalColor.transparent)
    p = QPainter(pm); paint_icon(p, name, 0, 0, size * 2, QColor(color), width); p.end()
    pm.setDevicePixelRatio(2.0)
    return pm


def pixmap(name: str, size: int, color, width: float = 1.9) -> QPixmap:
    return _pm(name, int(size), QColor(color).name(QColor.NameFormat.HexArgb), width)


def qicon(name: str, size: int, color, disabled=None, pad: int = 0) -> QIcon:
    """pad: khoảng trống bên phải để biểu tượng không dính vào chữ của QPushButton."""
    def pm(col):
        a = pixmap(name, size, col)
        if not pad:
            return a
        b = QPixmap((size + pad) * 2, size * 2); b.setDevicePixelRatio(2.0); b.fill(Qt.GlobalColor.transparent)
        p = QPainter(b); p.drawPixmap(0, 0, a); p.end()
        return b
    i = QIcon(pm(color))
    if disabled is not None:
        i.addPixmap(pm(disabled), QIcon.Mode.Disabled)
    return i


class Icon(QWidget):
    """Biểu tượng đứng yên, màu theo tên trong bộ màu (tự đổi khi đổi giao diện)."""

    def __init__(self, name: str, size: int = 24, token: str = "mut", parent=None):
        super().__init__(parent)
        self._n, self._s, self._t = name, size, token
        self.setProperty("v5paint", True)
        self.setFixedSize(QSize(size, size))
        self.setAttribute(Qt.WidgetAttribute.WA_TransparentForMouseEvents)

    def set(self, name: str | None = None, token: str | None = None) -> None:
        if (name or self._n, token or self._t) != (self._n, self._t):
            self._n, self._t = name or self._n, token or self._t
            self.update()

    def paintEvent(self, _e):
        from agv_hmi.ui.v5 import theme as TH
        p = QPainter(self)
        paint_icon(p, self._n, 0, 0, self._s, QColor(self._t) if self._t.startswith("#") else TH.c(self._t))
        p.end()
