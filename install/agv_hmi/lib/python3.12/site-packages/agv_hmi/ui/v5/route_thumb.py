"""Ảnh nhỏ của lộ trình trên thẻ ở trang Lộ trình (5.1): vẽ thẳng từ tệp bản đồ và các điểm, nên lộ trình cũ cũng có ảnh và sửa xong là ảnh đổi.

Mọi lộ trình trên cùng bản đồ dùng cùng khung nhìn (phần đã quét của bản đồ), đặt cạnh nhau là so sánh được."""
from __future__ import annotations

import os
from functools import lru_cache

import numpy as np
import yaml
from PyQt6.QtCore import QPointF, QRectF, Qt, pyqtSignal
from PyQt6.QtGui import QColor, QImage, QPainter, QPainterPath, QPen, QPixmap
from PyQt6.QtWidgets import QAbstractButton, QSizePolicy

from agv_hmi.ui.i18n import T
from agv_hmi.ui.v5 import theme as TH
from agv_hmi.ui.v5.icons import paint_icon
from agv_hmi.ui.v5.widgets import font

SIDE = 900                                                        # thu ảnh bản đồ về cỡ này trước khi giữ trong bộ nhớ


@lru_cache(maxsize=12)
def _load(path: str, _mtime: float):
    """-> (mảng xám đã thu nhỏ, mét mỗi ô, x gốc, y gốc, khung đã quét (x0, y0, x1, y1) theo mét) hoặc None."""
    try:
        with open(path, encoding="utf-8") as f:
            m = yaml.safe_load(f) or {}
        img = str(m.get("image", "")); img = img if os.path.isabs(img) else os.path.join(os.path.dirname(path), img)
        q = QImage(img).convertToFormat(QImage.Format.Format_Grayscale8)
        if q.isNull():
            return None
        res = float(m.get("resolution", 0.05)); org = m.get("origin") or [0.0, 0.0, 0.0]
        k = max(1, -(-max(q.width(), q.height()) // SIDE))
        b = q.constBits(); b.setsize(q.sizeInBytes())
        a = np.frombuffer(b, np.uint8).reshape(q.height(), q.bytesPerLine())[:, :q.width()]
        if int(m.get("negate", 0) or 0):
            a = 255 - a
        h, w = (a.shape[0] // k) * k, (a.shape[1] // k) * k
        a = a[:h, :w].reshape(h // k, k, w // k, k); wall = (a < 90).any(axis=(1, 3)); free = (a > 230).mean(axis=(1, 3)) > 0.4
        g = np.zeros(wall.shape, np.uint8); g[free] = 1; g[wall] = 2
        ys, xs = np.nonzero(g)
        if not len(xs):
            return None
        s = res * k; top = float(org[1]) + q.height() * res       # y của mép trên ảnh
        box = (float(org[0]) + xs.min() * s, top - (ys.max() + 1) * s, float(org[0]) + (xs.max() + 1) * s, top - ys.min() * s)
        return g, s, float(org[0]), top, box
    except (OSError, ValueError, TypeError, yaml.YAMLError):
        return None


def load(path: str):
    p = os.path.expanduser(str(path or ""))
    try:
        return _load(p, os.path.getmtime(p)) if p else None
    except OSError:
        return None


def points(route: dict) -> list[tuple[float, float, bool]]:
    out = []
    for w in route.get("waypoints") or []:
        try:
            out.append((float(w["x"]), float(w["y"]), not w.get("pass_through") and str(w.get("type", "")) != "junction"))
        except (KeyError, TypeError, ValueError):
            continue
    return out


def frame(box, pts, w: float, h: float, pad: float = 9.0):
    """Khung nhìn chung của bản đồ, nới ra nếu có điểm nằm ngoài. -> hàm (x, y) mét -> điểm ảnh, và số điểm ảnh mỗi mét."""
    xs, ys = [p[0] for p in pts], [p[1] for p in pts]
    if box:
        xs, ys = xs + [box[0], box[2]], ys + [box[1], box[3]]
    x0, x1, y0, y1 = min(xs), max(xs), min(ys), max(ys)
    k = min((w - 2 * pad) / max(x1 - x0, 1.0), (h - 2 * pad) / max(y1 - y0, 1.0))
    ox, oy = (w - (x1 - x0) * k) / 2, (h - (y1 - y0) * k) / 2
    return (lambda x, y: QPointF(ox + (x - x0) * k, h - oy - (y - y0) * k)), k


def render(route: dict, w: int, h: int, dpr: float = 2.0) -> QPixmap | None:
    pts = points(route)
    if not pts:
        return None
    m = load(route.get("map_path", "")); pm = QPixmap(int(w * dpr), int(h * dpr)); pm.setDevicePixelRatio(dpr); pm.fill(TH.c("bg"))
    p = QPainter(pm); p.setRenderHint(QPainter.RenderHint.Antialiasing); p.setRenderHint(QPainter.RenderHint.SmoothPixmapTransform)
    to, k = frame(m[4] if m else None, pts, w, h)
    if m:
        g, s, x0, top, _ = m; c = [TH.c("bg"), TH.c("card"), TH.c("mut")]
        lut = np.array([[q.blue(), q.green(), q.red(), 255] for q in c], np.uint8); rgb = lut[g]
        img = QImage(rgb.tobytes(), g.shape[1], g.shape[0], g.shape[1] * 4, QImage.Format.Format_RGB32)
        a, b = to(x0, top), to(x0 + g.shape[1] * s, top - g.shape[0] * s)
        p.drawImage(QRectF(a, b), img)
    path = QPainterPath(to(pts[0][0], pts[0][1]))
    for x, y, _ in pts[1:]:
        path.lineTo(to(x, y))
    for col, wd in ((TH.c("card"), 6.0), (TH.c("blue"), 3.0)):
        p.setPen(QPen(col, wd, Qt.PenStyle.SolidLine, Qt.PenCapStyle.RoundCap, Qt.PenJoinStyle.RoundJoin)); p.setBrush(Qt.BrushStyle.NoBrush); p.drawPath(path)
    stops = [i for i, q in enumerate(pts) if q[2] or i in (0, len(pts) - 1)]
    for i in stops[1:-1] + ([stops[-1]] if len(stops) > 1 else []) + stops[:1]:      # điểm đầu vẽ sau cùng để không bị che
        r = 5.5 if i in (0, len(pts) - 1) else 3.8
        p.setPen(QPen(TH.c("card"), 1.8)); p.setBrush(TH.c("ok" if i == 0 else "stop" if i == len(pts) - 1 else "blue")); p.drawEllipse(to(pts[i][0], pts[i][1]), r, r)
    p.end()
    return pm


class RouteThumb(QAbstractButton):
    """Ảnh lộ trình; chạm vào là chọn lộ trình đó."""
    def __init__(self, route: dict, h: int = 112, parent=None):
        super().__init__(parent)
        self._r, self._pm, self._key = route, None, None
        self.setFixedHeight(h); self.setSizePolicy(QSizePolicy.Policy.Ignored, QSizePolicy.Policy.Fixed); self.setCursor(Qt.CursorShape.PointingHandCursor)
        self.setToolTip(T("Xanh lá: điểm đầu. Đỏ: điểm cuối")); self.setProperty("v5paint", True)

    def paintEvent(self, _e):
        key = (self.width(), self.height(), TH.css("bg"))
        if key != self._key:
            self._key = key; self._pm = render(self._r, self.width(), self.height(), max(1.0, self.devicePixelRatioF()))
        p = QPainter(self); p.setRenderHint(QPainter.RenderHint.Antialiasing)
        clip = QPainterPath(); clip.addRoundedRect(QRectF(self.rect()).adjusted(.5, .5, -.5, -.5), 8, 8)
        p.save(); p.setClipPath(clip)
        if self._pm is not None:
            p.drawPixmap(0, 0, self._pm)
        else:
            p.fillRect(self.rect(), TH.c("bg")); paint_icon(p, "map", self.width() / 2 - 14, self.height() / 2 - 24, 28, TH.c("mut"))
            p.setPen(TH.c("mut")); p.setFont(font(13)); p.drawText(QRectF(0, self.height() / 2 + 6, self.width(), 24), Qt.AlignmentFlag.AlignHCenter, T("Chưa có điểm"))
        p.restore(); p.setPen(QPen(TH.c("line"), 1)); p.setBrush(Qt.BrushStyle.NoBrush); p.drawPath(clip); p.end()
