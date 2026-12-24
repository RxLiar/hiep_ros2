"""Hình xe nhìn từ trên (đầu xe bên phải), vẽ theo cấu hình: số băng tải, hướng dọc / ngang, số cảm biến mỗi băng, hoặc càng nâng."""
from __future__ import annotations

import math

from PyQt6.QtCore import QPointF, QRectF, Qt, QTimer
from PyQt6.QtGui import QColor, QPainter, QPen
from PyQt6.QtWidgets import QSizePolicy, QWidget

from agv_hmi.ui.v5 import theme as TH
from agv_hmi.ui.v5.icons import paint_icon

NAVY, ROLL, BED = QColor("#0C2C4D"), QColor("#A9C1D6"), QColor("#26496B")
TRAY, TRAY_E, SENS_ON, SENS_OFF = QColor("#F5B942"), QColor("#C98A16"), QColor("#35C46F"), QColor("#7E97AE")


def config_lidars() -> list[tuple[float, float]]:
    """Vị trí hai lidar trong agv_config (khi dữ liệu đã gộp thành một topic, hồ sơ HMI không ghi từng lidar)."""
    try:
        from agv_config import loader
        from agv_hmi.core.speed_config import config_robot_id
        s = loader.resolve(config_robot_id()).data["sensors"]
        return [(float(s[k]["x_m"]), float(s[k]["y_m"])) for k in ("front_lidar", "rear_lidar") if s[k].get("enabled")]
    except Exception:
        return []


def belt_rects(n: int, layout: str, length: float, width: float) -> list[QRectF]:
    """Khung từng băng tải trong thân xe (gốc ở tâm xe, x về đầu xe). layout: 'line' = nối tiếp dọc thân, 'side' = xếp cạnh nhau.
    Băng số 1 ở phía đầu xe (hoặc bên trái)."""
    n = max(1, min(4, int(n)))
    L, W = length * 0.86, width * 0.62
    x0, gap = -length * 0.45, length * 0.02
    if layout == "side":
        h = (W - gap * (n - 1)) / n
        return [QRectF(x0, -W / 2 + width * 0.05 + i * (h + gap), L, h) for i in range(n)]
    w = (L - gap * (n - 1)) / n
    return [QRectF(x0 + (n - 1 - i) * (w + gap), -W / 2 + width * 0.05, w, W) for i in range(n)]


def sensor_points(r: QRectF, flow: str, n: int) -> list[QPointF]:
    """Vị trí cảm biến dọc theo hướng lăn, sát mép băng. flow: 'x' lăn dọc xe, 'y' lăn ngang xe."""
    n = max(1, min(6, int(n)))
    ts = [0.5] if n == 1 else [0.10 + 0.80 * i / (n - 1) for i in range(n)]
    if flow == "y":
        return [QPointF(r.left() + r.width() * 0.07, r.top() + r.height() * t) for t in ts]
    return [QPointF(r.right() - r.width() * t, r.top() - 0.0) for t in ts]


class VehicleView(QWidget):
    """set_model() khi đổi cấu hình; set_load / set_sensors / set_zone / set_moving khi có dữ liệu mới."""

    def __init__(self, parent=None, show_zone: bool = True, dims: bool = False, plain: bool = False):
        super().__init__(parent)
        self.L, self.W = 1.8, 0.7
        self.kind = "agv"
        self.layout_ = "line"
        self.belts = [{"id": 1, "flow": "y", "sensors": 3, "name": "BT1"}, {"id": 2, "flow": "y", "sensors": 3, "name": "BT2"}]
        self.lidars = [(0.9, 0.35), (-0.9, -0.35)]
        self.load: dict[int, bool] = {}
        self.sens: dict[tuple, bool] = {}
        self.zone, self.moving, self.obs, self.bumper = "off", 0, False, {"left": False, "right": False}
        self.fork_h = None
        self.margin = {"front": .25, "rear": .25, "left": .1, "right": .1}
        self._show_zone, self._dims, self._plain = show_zone, dims, plain
        self._phase = 0
        self.setProperty("v5paint", True)
        self.setSizePolicy(QSizePolicy.Policy.Expanding, QSizePolicy.Policy.Expanding)
        self.setMinimumSize(180, 100)
        self._t = QTimer(self); self._t.setInterval(260); self._t.timeout.connect(self._tick)

    # dữ liệu ----------------------------------------------------------------
    def set_model(self, profile: dict):
        from agv_hmi.core import robot_model as RM
        self.L, self.W = float(profile.get("length_m", 1.8)), float(profile.get("width_m", 0.7))
        self.kind = profile.get("robot_type", "agv")
        t = RM.transfer_of(profile)
        self.layout_ = t.get("layout", "line")
        self.belts = [{"id": d["id"], "flow": d.get("flow", "y"), "sensors": d.get("sensors", 3), "name": d["name"]} for d in t["devices"]]
        if profile.get("lidar_mode") == "dual":
            self.lidars = [(profile.get("lidar_x_m", .9), profile.get("lidar_y_m", 0)), (profile.get("lidar2_x_m", -.9), profile.get("lidar2_y_m", 0))]
        else:
            self.lidars = config_lidars() or [(profile.get("lidar_x_m", .9), profile.get("lidar_y_m", 0))]
        self.margin = dict(profile.get("stop") or self.margin)
        self.update()

    def _set(self, k, v):
        if getattr(self, k) != v:
            setattr(self, k, v); self.update()

    def set_load(self, belt: int, on: bool):
        if self.load.get(belt) != bool(on):
            self.load[belt] = bool(on); self.update()

    def set_sensor(self, belt: int, i: int, on: bool):
        if self.sens.get((belt, i)) != bool(on):
            self.sens[(belt, i)] = bool(on); self.update()

    def set_zone(self, z: str): self._set("zone", z)
    def set_obstacle(self, on: bool): self._set("obs", bool(on))

    def set_bumper(self, side: str, on: bool):
        if self.bumper.get(side) != bool(on):
            self.bumper[side] = bool(on); self.update()

    def set_moving(self, d: int):
        self._set("moving", d)
        from agv_hmi.ui import anim
        run = bool(d) and anim.enabled()
        if run != self._t.isActive():
            self._t.start() if run else self._t.stop()

    def _tick(self):
        if self.isVisible():
            self._phase = (self._phase + 1) % 3; self.update()

    # vẽ -----------------------------------------------------------------------
    def paintEvent(self, _e):
        p = QPainter(self); p.setRenderHint(QPainter.RenderHint.Antialiasing)
        fork = 0.62 if self.kind == "forklift" else 0.0
        mx, my = (0.40, 0.32) if self._show_zone else (0.08, 0.10)
        if self._dims:
            mx, my = 0.42, 0.34
        wx, wy = self.L + fork + 2 * mx, self.W + 2 * my
        s = min(self.width() / wx, self.height() / wy)
        p.translate(self.width() / 2 - fork / 2 * s, self.height() / 2); p.scale(s, s)
        lw = lambda v: v / s  # noqa: E731  (nét theo px màn hình)
        L, W = self.L, self.W
        if self._show_zone and self.zone != "off":
            tok = {"ok": "ok", "slow": "warn", "stop": "stop"}.get(self.zone, "shade")
            z = QRectF(-L / 2 - 0.30, -W / 2 - 0.24, L + fork + 0.60, W + 0.48)
            col = TH.c(tok); f = QColor(col); f.setAlphaF(0.11)
            pen = QPen(col, lw(2.4), Qt.PenStyle.CustomDashLine, Qt.PenCapStyle.RoundCap); pen.setDashPattern([1, 3.6])
            p.setPen(pen); p.setBrush(f); p.drawRoundedRect(z, .17, .17)
            if self.obs:
                q = QColor(TH.c("stop")); q.setAlphaF(.28); p.setPen(Qt.PenStyle.NoPen); p.setBrush(q)
                p.drawPolygon(*[QPointF(a, b) for a, b in ((L / 2 + .03, -W * .30), (L / 2 + .29, -W * .62), (L / 2 + .29, W * .62), (L / 2 + .03, W * .30))])
        p.setPen(Qt.PenStyle.NoPen); p.setBrush(QColor("#0B1626"))
        for y in (-W / 2 - .045, W / 2 - .015):
            p.drawRoundedRect(QRectF(-.105, y, .21, .06), .02, .02)
        if fork:
            p.setBrush(QColor("#5B7086"))
            for y in (-W * .30, W * .30 - .12):
                p.drawRoundedRect(QRectF(L / 2 - .02, y, fork, .12), .03, .03)
        p.setPen(QPen(NAVY, .017)); p.setBrush(QColor("#FFFFFF")); p.drawRoundedRect(QRectF(-L / 2, -W / 2, L, W), .08, .08)
        p.setPen(QPen(QColor("#E24B3B"), .028, Qt.PenStyle.SolidLine, Qt.PenCapStyle.RoundCap)); p.drawLine(QPointF(L / 2 - .065, -W * .37), QPointF(L / 2 - .065, W * .37))
        if self.kind == "forklift":
            self._mast(p, L, W)
        else:
            for b, r in zip(self.belts, belt_rects(len(self.belts), self.layout_, L, W)):
                self._belt(p, b, r, s)
        for x, y in self.lidars:
            p.setPen(QPen(QColor("#FFFFFF"), .012)); p.setBrush(NAVY)
            p.drawEllipse(QPointF(max(-L / 2, min(L / 2, x)), -max(-W / 2, min(W / 2, y))), .056, .056)
        for side, y in (("left", -W / 2), ("right", W / 2)):
            if self.bumper.get(side):
                p.setPen(QPen(TH.c("stop"), .05, Qt.PenStyle.SolidLine, Qt.PenCapStyle.RoundCap)); p.drawLine(QPointF(-L * .42, y), QPointF(L * .42, y))
        if self.moving and self._show_zone:
            d = 1 if self.moving > 0 else -1
            for i in range(2):
                q = QColor(TH.c("ok")); q.setAlphaF(1.0 if (self._phase % 2) == i or not self._t.isActive() else .45)
                pen = QPen(q, .032, Qt.PenStyle.SolidLine, Qt.PenCapStyle.RoundCap, Qt.PenJoinStyle.RoundJoin); p.setPen(pen); p.setBrush(Qt.BrushStyle.NoBrush)
                x = d * ((L / 2 + fork + .06) + i * .09)
                p.drawPolyline(QPointF(x, -.11), QPointF(x + d * .10, 0), QPointF(x, .11))
        if self.obs:
            p.setPen(Qt.PenStyle.NoPen); p.setBrush(QColor("#8A5A2B")); r = QRectF(L / 2 + .13, -.10, .16, .20); p.drawRoundedRect(r, .02, .02)
            p.setPen(QPen(QColor("#5F3C1A"), .014)); p.drawLine(QPointF(r.center().x(), r.top()), QPointF(r.center().x(), r.bottom())); p.drawLine(QPointF(r.left(), 0), QPointF(r.right(), 0))
        if self._dims:
            self._draw_dims(p, s, L, W)
        p.end()

    def _mast(self, p, L, W):
        p.setPen(Qt.PenStyle.NoPen); p.setBrush(BED); p.drawRoundedRect(QRectF(L / 2 - .24, -W * .40, .12, W * .80), .02, .02)
        p.setBrush(ROLL); p.drawRoundedRect(QRectF(-L * .40, -W * .32, L * .55, W * .64), .05, .05)

    def _belt(self, p, b, r: QRectF, s: float):
        p.setPen(Qt.PenStyle.NoPen); p.setBrush(BED); p.drawRoundedRect(r, .022, .022)
        p.setBrush(ROLL); m = .018; pitch = .062
        if b["flow"] == "y":                                        # lăn sang hông xe: con lăn nằm dọc thân
            n = max(3, int((r.height() - m) / pitch)); h = (r.height() - m * 2) / n
            for i in range(n):
                p.drawRoundedRect(QRectF(r.left() + m, r.top() + m + i * h + h * .18, r.width() - 2 * m, h * .64), h * .3, h * .3)
        else:                                                       # lăn dọc xe: con lăn nằm ngang thân
            n = max(4, int((r.width() - m) / pitch)); w = (r.width() - m * 2) / n
            for i in range(n):
                p.drawRoundedRect(QRectF(r.left() + m + i * w + w * .18, r.top() + m, w * .64, r.height() - 2 * m), w * .3, w * .3)
        on = self.load.get(b["id"], False)
        if on:
            w, h = min(r.width() * .72, r.height() * 1.5), r.height() * .74
            t = QRectF(r.center().x() - w / 2, r.center().y() - h / 2, w, h)
            p.setPen(QPen(TRAY_E, .013)); p.setBrush(TRAY); p.drawRoundedRect(t, .03, .03)
            p.setBrush(Qt.BrushStyle.NoBrush); p.drawRoundedRect(t.adjusted(w * .16, h * .22, -w * .16, -h * .22), .015, .015)
        for i, q in enumerate(sensor_points(r, b["flow"], b["sensors"])):
            lit = self.sens.get((b["id"], i + 1))
            if lit is None:
                lit = on if not self._plain else False
            if b["flow"] == "x":
                q = QPointF(q.x(), r.top() - .035)
            p.setPen(QPen(QColor("#FFFFFF"), .007)); p.setBrush(SENS_ON if lit else SENS_OFF); p.drawEllipse(q, .023, .023)

    def _draw_dims(self, p, s, L, W):
        p.save(); p.resetTransform()
        cx, cy = self.width() / 2, self.height() / 2
        x0, x1, y0, y1 = cx - L / 2 * s, cx + L / 2 * s, cy - W / 2 * s, cy + W / 2 * s
        from agv_hmi.ui.v5.widgets import font
        col = TH.c("blue"); p.setPen(QPen(col, 2)); p.setFont(font(16, True))
        y, x = y0 - 26, x1 + 26
        p.drawLine(QPointF(x0, y), QPointF(x1, y)); p.drawLine(QPointF(x, y0), QPointF(x, y1))
        for a in (x0, x1):
            p.drawLine(QPointF(a, y - 7), QPointF(a, y + 7))
        for a in (y0, y1):
            p.drawLine(QPointF(x - 7, a), QPointF(x + 7, a))
        p.drawText(QRectF(x0, y - 30, x1 - x0, 24), Qt.AlignmentFlag.AlignCenter, f"{L:.2f} m")
        p.drawText(QRectF(x + 12, cy - 14, 120, 28), Qt.AlignmentFlag.AlignVCenter | Qt.AlignmentFlag.AlignLeft, f"{W:.2f} m")
        p.restore()


_ = (math, paint_icon)
