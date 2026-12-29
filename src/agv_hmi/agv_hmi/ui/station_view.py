"""station_view.py (5.5.0) — hình xe so với giá hàng và mốc, đúng tỉ lệ. Khung nhìn = khung trạm F: giá ở trên, xe ở dưới.

Kéo xe trên hình để đổi chỗ dừng (chỉ khi đang ở mục Vị trí dừng). Xe thật vẽ viền xanh lá khi lidar đo được mốc.
"""
from __future__ import annotations

import math

import numpy as np
from PyQt6.QtCore import QPointF, QRectF, Qt, pyqtSignal
from PyQt6.QtGui import QColor, QFontMetrics, QImage, QPainter, QPainterPath, QPen, QPolygonF
from PyQt6.QtWidgets import QSizePolicy, QWidget

from agv_hmi.core import robot_model as RM
from agv_hmi.core import station_geom as G
from agv_hmi.core import station_model as SM
from agv_hmi.ui.i18n import T
from agv_hmi.ui.v5 import theme as TH
from agv_hmi.ui.v5.route_thumb import load as load_map
from agv_hmi.ui.v5.vehicle import belt_rects
from agv_hmi.ui.v5.widgets import font

SHELF, MIRROR, MIRROR_E = QColor("#33475F"), QColor("#FFB020"), QColor("#7A4B00")
SNAP = 0.005


class StationView(QWidget):
    dragged = pyqtSignal(float, float)            # chỗ dừng mới: x_m, dist_m
    drag_done = pyqtSignal()
    mirror_picked = pyqtSignal(int)

    def __init__(self, parent=None):
        super().__init__(parent)
        self.st: dict | None = None
        self.profile: dict = {}
        self.section = "stop"
        self.sel_seg = self.sel_mirror = -1
        self.live: dict = {}
        self.map_path, self.show_map = "", True
        self._grab = None
        self.setProperty("v5paint", True)
        self.setMinimumSize(260, 240)
        self.setSizePolicy(QSizePolicy.Policy.Expanding, QSizePolicy.Policy.Expanding)
        self.setMouseTracking(True)

    # dữ liệu ----------------------------------------------------------------
    def set_station(self, st, profile): self.st, self.profile = st, profile or {}; self.update()

    def set_section(self, key: str):
        self.section, self.sel_seg, self.sel_mirror = key, -1, -1; self.update()

    def set_live(self, d: dict): self.live = d or {}; self.update()

    # khung nhìn ---------------------------------------------------------------
    def paths_shown(self) -> bool:
        return self.section in ("path", "entry", "exit", "trial", "point")

    def _bounds(self):
        st = self.st
        hw = max([float(st["landmark"].get("half_width_m") or 1.0)] + [abs(float(m["x"])) + .1 for m in st["landmark"]["points"]])
        hl, w = SM.body_of(self.profile)
        P = [(-hw - .15, .75), (hw + .15, .75)]
        poses = [G.stop_pose(st)]
        if self.paths_shown():
            for segs, p in ((st["entry"], G.entry_start(st)), (st["exit"], G.stop_pose(st))):
                poses.append(p)
                for s in segs:
                    p = G.advance(p, s); poses.append(p)
        for p in poses:
            P += G.corners(p, hl + .1, w + .1)
        lo = min(q[1] for q in P) - (.45 if self.section == "stop" else .25)
        return min(q[0] for q in P), max(q[0] for q in P), lo, max(q[1] for q in P)

    def _view(self):
        x0, x1, y0, y1 = self._bounds()
        k = min((self.width() - 24) / (x1 - x0), (self.height() - 24) / (y1 - y0))
        k = min(k, 420.0)
        cx, cy = (x0 + x1) / 2, (y0 + y1) / 2
        return k, self.width() / 2 - cx * k, self.height() / 2 + cy * k

    def to_px(self, x, y):
        k, ox, oy = self._view()
        return QPointF(ox + x * k, oy - y * k)

    def to_m(self, q):
        k, ox, oy = self._view()
        return (q.x() - ox) / k, (oy - q.y()) / k

    # chuột ---------------------------------------------------------------------
    def _over_robot(self, q) -> bool:
        x, y = self.to_m(q); r = G.compose(G.inverse(G.stop_pose(self.st)), (x, y, 0.0)); hl, hw = SM.body_of(self.profile)
        return abs(r[0]) <= hl and abs(r[1]) <= hw

    def _mirror_at(self, q) -> int:
        for i, m in enumerate(self.st["landmark"]["points"]):
            a = self.to_px(m["x"], m["y"])
            if abs(a.x() - q.x()) < 22 and abs(a.y() - q.y()) < 26:
                return i
        return -1

    def mousePressEvent(self, e):
        if self.st is None or e.button() != Qt.MouseButton.LeftButton:
            return
        i = self._mirror_at(e.position())
        if i >= 0 and self.section in ("landmark", "mirrors"):
            self.sel_mirror = i; self.mirror_picked.emit(i); self.update()
        elif self.section == "stop" and self._over_robot(e.position()):
            s, m = self.st["stop"], self.to_m(e.position())
            self._grab = (m[0] - float(s["x_m"]), m[1] + float(s["dist_m"]), self._view())

    def mouseMoveEvent(self, e):
        if self.st is None:
            return
        if self._grab is None:
            self.setCursor(Qt.CursorShape.OpenHandCursor if self.section == "stop" and self._over_robot(e.position()) else Qt.CursorShape.ArrowCursor)
            return
        k, ox, oy = self._grab[2]                                    # khung nhìn lúc bắt đầu kéo: hình không chạy theo tay
        x, y = (e.position().x() - ox) / k - self._grab[0], (oy - e.position().y()) / k - self._grab[1]
        self.dragged.emit(round(max(-3.0, min(3.0, x)) / SNAP) * SNAP, round(max(.1, min(3.0, -y)) / SNAP) * SNAP)

    def mouseReleaseEvent(self, _e):
        if self._grab is not None:
            self._grab = None; self.drag_done.emit(); self.update()

    # vẽ --------------------------------------------------------------------------
    def paintEvent(self, _e):
        p = QPainter(self); p.setRenderHint(QPainter.RenderHint.Antialiasing); p.setRenderHint(QPainter.RenderHint.SmoothPixmapTransform)
        r = QRectF(self.rect()).adjusted(.5, .5, -.5, -.5)
        clip = QPainterPath(); clip.addRoundedRect(r, 14, 14)
        p.setPen(QPen(TH.c("line"), 1)); p.setBrush(TH.c("floor")); p.drawPath(clip); p.setClipPath(clip)
        if self.st is None:
            return
        view = self._view() if self._grab is None else self._grab[2]
        k, ox, oy = view
        at = lambda x, y: QPointF(ox + x * k, oy - y * k)  # noqa: E731
        self._grid(p, k, ox, oy)
        if self.show_map:
            self._map(p, k, ox, oy)
        self._shelf(p, at, k)
        if self.section in ("landmark", "mirrors"):
            self._rays(p, at)
        self._robot(p, at, k, G.stop_pose(self.st))
        if self.paths_shown():
            self._path(p, at, self.st["exit"], G.stop_pose(self.st), "exit")
            self._path(p, at, self.st["entry"], G.entry_start(self.st), "entry")
        if self.live.get("measured") and self.live.get("pose"):
            self._real(p, at, self.live["pose"])
        if self.section == "stop":
            self._dims(p, at)
        self._scale(p, k)
        p.end()

    def _grid(self, p, k, ox, oy):
        p.setPen(QPen(TH.c("line", .7), 1)); s = k * .5
        x, y = ox % s, oy % s
        while x < self.width():
            p.drawLine(QPointF(x, 0), QPointF(x, self.height())); x += s
        while y < self.height():
            p.drawLine(QPointF(0, y), QPointF(self.width(), y)); y += s

    def _map(self, p, k, ox, oy):
        m = load_map(self.map_path)
        if m is None or not SM.has_map(self.st):
            return
        g, s, x0, top, _ = m
        dark = TH.is_dark()
        lut = np.zeros((3, 4), np.uint8); lut[2] = (200, 170, 140, 150) if dark else (96, 72, 48, 105)
        if getattr(self, "_mk", None) != (self.map_path, dark):
            a = lut[g].copy(); self._mk = (self.map_path, dark)
            self._img = QImage(a.tobytes(), g.shape[1], g.shape[0], g.shape[1] * 4, QImage.Format.Format_ARGB32).copy()
        fx, fy, fa = (float(v) for v in self.st["map"])
        p.save(); p.translate(ox, oy); p.scale(k, -k)                 # mét, y lên trên, khung F
        p.rotate(-math.degrees(fa)); p.translate(-fx, -fy)            # mét, khung bản đồ
        p.translate(x0, top); p.scale(s, -s)                          # ô ảnh, y xuống
        p.setRenderHint(QPainter.RenderHint.SmoothPixmapTransform, False)
        p.drawImage(QPointF(0, 0), self._img); p.restore()

    def _shelf(self, p, at, k):
        L = self.st["landmark"]; hw = max([float(L.get("half_width_m") or 1.0)] + [abs(float(m["x"])) + .06 for m in L["points"]] if L["type"] == "reflectors" else [float(L.get("half_width_m") or 1.0)])
        a, b = at(-hw, .55), at(hw, 0.0)
        p.setPen(Qt.PenStyle.NoPen); p.setBrush(SHELF); p.drawRoundedRect(QRectF(a, b), 4, 4)
        big = .55 * k > 70                                            # hình nhỏ thì chữ chồng lên nhau: bỏ bớt
        if big:
            p.setPen(QColor("#FFFFFF")); p.setFont(font(16, True)); p.drawText(QRectF(a, QPointF(b.x(), at(0, .22).y())), Qt.AlignmentFlag.AlignCenter, T("Giá hàng"))
        if L["type"] == "surface":
            p.setPen(QPen(MIRROR, 5)); p.drawLine(at(-hw, 0), at(hw, 0)); return
        if L["type"] == "qr":
            c = at(0, 0); p.setPen(QPen(MIRROR_E, 1.5)); p.setBrush(QColor("#FFFFFF")); p.drawRect(QRectF(c.x() - 14, c.y() - 24, 28, 28))
            p.setPen(Qt.PenStyle.NoPen); p.setBrush(SHELF)
            for dx, dy in ((-10, -20), (3, -20), (-10, -7)):
                p.drawRect(QRectF(c.x() + dx, c.y() + dy, 7, 7))
            return
        seen = set(self.live.get("seen") or [])
        last = -99.0
        for i, m in sorted(enumerate(L["points"]), key=lambda q: float(q[1]["x"])):
            c = at(float(m["x"]), float(m["y"])); w = max(14.0, float(L.get("width_m") or .08) * k); on = i == self.sel_mirror
            p.setPen(QPen(TH.c("blue") if on else MIRROR_E, 3 if on else 1.5)); p.setBrush(MIRROR); p.drawRoundedRect(QRectF(c.x() - w / 2, c.y() - 7, w, 12), 2, 2)
            p.setPen(QColor("#FFFFFF") if m["id"] in seen else QColor("#FFD27A")); p.setFont(font(14, True))
            if c.x() - last >= 26 or on:
                p.drawText(QRectF(c.x() - 30, c.y() - 30, 60, 20), Qt.AlignmentFlag.AlignCenter, m["id"]); last = c.x()
            if m["id"] in seen:                                       # đang thấy trên lidar thật
                p.setPen(Qt.PenStyle.NoPen); p.setBrush(TH.c("ok")); p.drawEllipse(QPointF(c.x(), c.y() + 13), 4.5, 4.5)

    def _rays(self, p, at):
        st = self.st; pose = G.stop_pose(st); lid = SM.lidars_of(self.profile)
        ok = {k for k, a in G.mirror_view(st, pose, lid).items() if a <= 60.0}
        for m in st["landmark"]["points"]:
            best = None
            for l in lid:
                q = G.compose(pose, l); d = math.hypot(m["x"] - q[0], m["y"] - q[1])
                a = math.degrees(math.atan2(abs(m["x"] - q[0]), max(1e-6, m["y"] - q[1])))
                if abs(G.wrap(math.atan2(m["y"] - q[1], m["x"] - q[0]) - q[2])) <= math.radians(135) and (best is None or a < best[0]):
                    best = (a, d, q)
            if best:
                col = TH.c("ok" if m["id"] in ok else "stop"); pen = QPen(col, 1.8, Qt.PenStyle.DashLine if m["id"] in ok else Qt.PenStyle.DotLine)
                p.setPen(pen); p.drawLine(at(best[2][0], best[2][1]), at(m["x"], m["y"]))

    def _robot(self, p, at, k, pose, ghost=False):
        hl, hw = SM.body_of(self.profile)
        p.save(); c = at(pose[0], pose[1]); p.translate(c); p.rotate(-math.degrees(pose[2])); p.scale(k, k)
        lw = 1.0 / k
        p.setPen(QPen(TH.c("bluehi"), 2.6 * lw)); p.setBrush(TH.c("blue", .26)); p.drawRoundedRect(QRectF(-hl, -hw, 2 * hl, 2 * hw), .06, .06)
        t = RM.transfer_of(self.profile) if self.profile else {"devices": [], "layout": "line"}
        if self.profile.get("robot_type", "agv") != "forklift":
            for b in belt_rects(max(1, len(t["devices"])), t.get("layout", "line"), 2 * hl, 2 * hw):
                p.setPen(QPen(TH.c("bluehi"), 1.2 * lw)); p.setBrush(TH.c("card", .8)); p.drawRoundedRect(b, .03, .03)
        p.setPen(Qt.PenStyle.NoPen); p.setBrush(TH.c("bluehi"))
        p.drawPolygon(QPolygonF([QPointF(hl - .17, -.09), QPointF(hl - .05, 0), QPointF(hl - .17, .09)]))
        p.setBrush(TH.c("stop"))
        for x, y, _a in SM.lidars_of(self.profile):
            p.drawEllipse(QPointF(max(-hl, min(hl, x)), -max(-hw, min(hw, y))), .035, .035)
        p.restore()

    def _real(self, p, at, pose):
        hl, hw = SM.body_of(self.profile); q = [at(*c) for c in G.corners(pose, hl, hw)]
        p.setPen(QPen(TH.c("ok"), 2.6, Qt.PenStyle.DashLine)); p.setBrush(Qt.BrushStyle.NoBrush); p.drawPolygon(QPolygonF(q))
        a, b = at(*G.compose(pose, (hl, 0, 0))[:2]), at(*G.compose(pose, (hl - .25, 0, 0))[:2]); p.drawLine(a, b)
        low = max(q, key=lambda v: (round(v.y()), -v.x())); self._tag(p, low + QPointF(34, 17), T("Xe thật"), TH.c("ok"))

    def _path(self, p, at, segs, start, key):
        q, on = start, self.section in (key, "path", "trial", "point")
        for i, s in enumerate(segs):
            pts = G.sample(s, q, .05); end = G.advance(q, s)
            col = TH.c("ok" if s["kind"] == "track" else "blue" if key == "entry" else "violet"); col.setAlphaF(1.0 if on else .35)
            pick = self.section == key and i == self.sel_seg
            pen = QPen(col, 8 if pick else 5, Qt.PenStyle.SolidLine, Qt.PenCapStyle.RoundCap)
            if s.get("reverse"):
                pen.setStyle(Qt.PenStyle.DotLine)
            if s["kind"] in G.MOVES and len(pts) > 1:
                pp = QPainterPath(at(pts[0][0], pts[0][1]))
                for a in pts[1:]:
                    pp.lineTo(at(a[0], a[1]))
                p.setPen(pen); p.setBrush(Qt.BrushStyle.NoBrush); p.drawPath(pp)
            if self.section == key:
                m = pts[len(pts) // 2] if s["kind"] in G.MOVES else end
                up = {"rotate": 34, "wait": 34}.get(s["kind"], 0)
                self._tag(p, at(m[0], m[1]) + QPointF(0, up), str(i + 1), col, solid=True)
            q = end
        if key == "entry":
            c = at(start[0], start[1]); p.setPen(QPen(TH.c("blue"), 4)); p.setBrush(TH.c("card")); p.drawEllipse(c, 10, 10)
            h = G.compose(start, (.28, 0, 0)); p.drawLine(c, at(h[0], h[1])); self._tag(p, c + QPointF(0, 28), T("Điểm chờ"), TH.c("ink"))
        else:
            c = at(q[0], q[1]); p.setPen(QPen(TH.c("violet"), 4)); p.setBrush(TH.c("card")); p.drawEllipse(c, 7, 7)
            self._tag(p, c + QPointF(0, 28), T("Ra xong"), TH.c("ink"))

    def _dims(self, p, at):
        s = self.st["stop"]; x, d = float(s["x_m"]), float(s["dist_m"]); hl, hw = SM.body_of(self.profile)
        o, c = at(0, 0), at(x, -d)
        low = min(a[1] for a in G.corners(G.stop_pose(self.st), hl, hw)); right = max(a[0] for a in G.corners(G.stop_pose(self.st), hl, hw))
        yy, xx = at(0, low).y() + 26, min(self.width() - 40.0, max(at(right, 0).x() + 24, at(float(self.st["landmark"].get("half_width_m") or 1), 0).x() + 6))
        p.setPen(QPen(TH.c("mut"), 1.4, Qt.PenStyle.DashLine))
        p.drawLine(o, QPointF(o.x(), yy)); p.drawLine(c, QPointF(c.x(), yy)); p.drawLine(c, QPointF(xx, c.y())); p.drawLine(o, QPointF(xx, o.y()))
        p.setPen(QPen(TH.c("ink"), 2)); p.setBrush(TH.c("ink"))
        self._arrow(p, QPointF(xx, o.y()), QPointF(xx, c.y()))
        if abs(c.x() - o.x()) > 6:
            self._arrow(p, QPointF(o.x(), yy), QPointF(c.x(), yy))
        p.setPen(Qt.PenStyle.NoPen); p.setBrush(TH.c("stop")); p.drawEllipse(o, 6, 6)
        self._tag(p, QPointF(xx - 4, (o.y() + c.y()) / 2), f"Y {d * 1000:.0f}", TH.c("ink"), box=True)
        self._tag(p, QPointF((o.x() + c.x()) / 2, yy + 20), f"X {x * 1000:+.0f}", TH.c("ink"), box=True)

    @staticmethod
    def _arrow(p, a, b):
        p.drawLine(a, b); t = math.atan2(b.y() - a.y(), b.x() - a.x())
        p.drawPolygon(QPolygonF([b, QPointF(b.x() - 10 * math.cos(t - .4), b.y() - 10 * math.sin(t - .4)), QPointF(b.x() - 10 * math.cos(t + .4), b.y() - 10 * math.sin(t + .4))]))

    def _tag(self, p, c, text, col, solid=False, box=False):
        f = font(14, True); w = QFontMetrics(f).horizontalAdvance(text) + 16; h = TH.px(14) + 11
        x = max(4.0, min(self.width() - w - 4.0, c.x() - w / 2)); y = max(4.0, min(self.height() - h - 4.0, c.y() - h / 2))
        r = QRectF(x, y, w, h); bg = QColor(col) if solid else TH.c("card", .9)
        p.setPen(QPen(TH.c("shade"), 1) if box else Qt.PenStyle.NoPen); p.setBrush(bg); p.drawRoundedRect(r, 7, 7)
        p.setPen(QColor("#FFFFFF") if solid else col); p.setFont(f); p.drawText(r, Qt.AlignmentFlag.AlignCenter, text)

    def _scale(self, p, k):
        y = self.height() - 16.0; p.setPen(QPen(TH.c("ink"), 3)); p.drawLine(QPointF(16, y), QPointF(16 + k * .5, y))
        p.setFont(font(13)); p.drawText(QPointF(24 + k * .5, y + 5), "0.5 m")
