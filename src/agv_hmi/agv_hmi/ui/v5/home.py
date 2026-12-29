"""Trang chủ 5.0: hình xe ở giữa, bên phải là việc cần làm ngay lúc này (chọn việc / đang chạy / xử lý sự cố)."""
from __future__ import annotations

import json
import math
import time

from PyQt6.QtCore import QRectF, Qt, QTimer, pyqtSignal
from PyQt6.QtGui import QPainter, QPen
from PyQt6.QtWidgets import QDialog, QFrame, QGridLayout, QHBoxLayout, QScrollArea, QSizePolicy, QVBoxLayout, QWidget

from agv_hmi.core import operator_view as OV
from agv_hmi.core import robot_model as RM
from agv_hmi.core import stations as ST
from agv_hmi.ui import mission_logger as ML
from agv_hmi.ui.collapsible import CollapsiblePanel, PanelFit
from agv_hmi.ui import route_manager as RTM
from agv_hmi.ui.i18n import T, tr
from agv_hmi.ui.v5 import theme as TH
from agv_hmi.ui.v5.icons import Icon, paint_icon
from agv_hmi.ui.v5.vehicle import VehicleView
from agv_hmi.ui.v5.widgets import Btn, Label, font

CONN_ONLINE = "online"


# ------------------------------------------------------------------ dữ liệu thuần
def route_label(r: dict) -> tuple[str, str]:
    """(tên, các điểm dừng) của lộ trình. Chỉ kể điểm có tên hoặc có việc, tối đa 4."""
    wps = r.get("waypoints") or []
    names = [str(w.get("name") or "").strip() for w in wps if str(w.get("name") or "").strip() and not w.get("pass_through")]
    out: list[str] = []
    for n in names:
        if not out or out[-1] != n:
            out.append(n)
    if len(out) > 4:
        out = out[:2] + ["…"] + out[-1:]
    return str(r.get("name") or "?"), " → ".join(out) if len(out) > 1 else T("{} điểm", len(wps))


def usual_seconds(route_id: str, records: list[dict]) -> float | None:
    """Thời gian thường mất: trung vị của 5 chuyến thành công gần nhất. Chưa có chuyến nào thì None (không đoán)."""
    ds = [float(x.get("duration_sec") or 0) for x in records if x.get("route_id") == route_id and x.get("status") == "success"]
    ds = sorted(d for d in ds[-5:] if d > 0)
    return ds[len(ds) // 2] if ds else None


def minutes(sec: float) -> str:
    m = max(1, round(sec / 60))
    return T("Khoảng {} phút", m)


def near_station(x: float, y: float, items: list[dict], limit: float = 3.0) -> str:
    best = min(((math.hypot(s["x"] - x, s["y"] - y), s.get("name", "?")) for s in items), default=None)
    return T("Gần {}", best[1]) if best and best[0] <= limit else f"x {x:.1f}  y {y:.1f}"


# ------------------------------------------------------------------ khối nhỏ
class _Pick(QFrame):
    clicked = pyqtSignal()

    def __init__(self, title: str, sub: str):
        super().__init__()
        self.setProperty("v5paint", True); self.setCursor(Qt.CursorShape.PointingHandCursor); self.setMinimumHeight(70)
        self._on = False
        lay = QHBoxLayout(self); lay.setContentsMargins(16, 9, 14, 9); lay.setSpacing(13)
        lay.addWidget(Icon("package", 30, "blue"))
        col = QVBoxLayout(); col.setSpacing(0); self.a, self.b = Label(title, 17, bold=True), Label(sub, 14, "mut")
        for w in (self.a, self.b):
            w.setSizePolicy(QSizePolicy.Policy.Ignored, QSizePolicy.Policy.Preferred); col.addWidget(w)
        lay.addLayout(col, 1); self.ok = Icon("circle-check", 24, "blue"); lay.addWidget(self.ok); self.ok.hide()

    def set_on(self, on):
        if on != self._on:
            self._on = on; self.ok.setVisible(on); self.update()

    def mouseReleaseEvent(self, e):
        if self.rect().contains(e.position().toPoint()):
            self.clicked.emit()

    def paintEvent(self, _e):
        p = QPainter(self); p.setRenderHint(QPainter.RenderHint.Antialiasing)
        p.setPen(QPen(TH.c("blue" if self._on else "shade"), 2.5 if self._on else 1.5)); p.setBrush(TH.c("soft" if self._on else "card"))
        p.drawRoundedRect(QRectF(self.rect()).adjusted(1.5, 1.5, -1.5, -1.5), 13, 13); p.end()


class Timeline(QWidget):
    """Các điểm dừng của chuyến đang chạy."""

    def __init__(self):
        super().__init__()
        self._it: list[tuple[str, str, str]] = []
        self.setProperty("v5paint", True); self.setSizePolicy(QSizePolicy.Policy.Expanding, QSizePolicy.Policy.Fixed)

    def set_items(self, it):
        if it != self._it:
            self._it = it; self.setFixedHeight(max(0, len(it) * 58)); self.update()

    def paintEvent(self, _e):
        p = QPainter(self); p.setRenderHint(QPainter.RenderHint.Antialiasing)
        n = len(self._it)
        for i, (state, name, sub) in enumerate(self._it):
            y = i * 58 + 20
            if i < n - 1:
                p.setPen(QPen(TH.c("ok" if state == "done" else "shade"), 4)); p.drawLine(16, y, 16, y + 58)
        for i, (state, name, sub) in enumerate(self._it):
            y = i * 58 + 20; ok, sh, card = TH.c("ok"), TH.c("shade"), TH.c("card")
            if state == "now":
                q = TH.c("ok", .22); p.setPen(Qt.PenStyle.NoPen); p.setBrush(q); p.drawEllipse(QRectF(0, y - 16, 32, 32))
            p.setPen(QPen(ok if state != "next" else sh, 4)); p.setBrush(ok if state == "done" else card); p.drawEllipse(QRectF(6, y - 10, 20, 20))
            p.setPen(TH.c("ink" if state != "next" else "mut")); p.setFont(font(18, True)); fm = p.fontMetrics()
            p.drawText(QRectF(46, y - 17, self.width() - 48, 26), Qt.AlignmentFlag.AlignVCenter, fm.elidedText(name, Qt.TextElideMode.ElideRight, self.width() - 52))
            if sub:
                p.setPen(TH.c("mut")); p.setFont(font(14)); p.drawText(QRectF(46, y + 8, self.width() - 48, 20), Qt.AlignmentFlag.AlignVCenter, p.fontMetrics().elidedText(sub, Qt.TextElideMode.ElideRight, self.width() - 52))
        p.end()


class HoldBtn(Btn):
    """Giữ 1 giây mới tính (bật motor)."""
    held = pyqtSignal()

    def __init__(self, *a, ms: int = 1000, **k):
        super().__init__(*a, **k)
        self._ms, self._t0, self._done = ms, 0.0, False
        self._tm = QTimer(self); self._tm.setInterval(30); self._tm.timeout.connect(self._tick)

    def mousePressEvent(self, e):
        if self.isEnabled() and e.button() == Qt.MouseButton.LeftButton:
            self._t0, self._done = time.monotonic(), False; self._tm.start()
        super().mousePressEvent(e)

    def mouseReleaseEvent(self, e):
        self._stop(); super().mouseReleaseEvent(e)

    def leaveEvent(self, e):
        self._stop(); super().leaveEvent(e)

    def _stop(self):
        self._tm.stop(); self._t0 = 0.0; self.update()

    def _tick(self):
        if time.monotonic() - self._t0 >= self._ms / 1000 and not self._done:
            self._done = True; self._stop(); self.held.emit()
        self.update()

    def paintEvent(self, e):
        super().paintEvent(e)
        if self._t0:
            f = min(1.0, (time.monotonic() - self._t0) / (self._ms / 1000))
            p = QPainter(self); p.setPen(Qt.PenStyle.NoPen); p.setBrush(TH.c("card", .35)); p.drawRoundedRect(QRectF(1, 1, (self.width() - 2) * f, self.height() - 2), 12, 12); p.end()


class CallDialog(QDialog):
    """Gọi kỹ thuật: chọn lý do bằng ô lớn, bấm là gửi."""
    ICON = {"cargo_jam": "package-x", "wrong_station": "map-pin-off", "blocked": "construction", "robot_fault": "wrench", "safety": "shield-alert", "other": "circle-help"}

    def __init__(self, parent=None):
        super().__init__(parent)
        self.setWindowTitle(T("Gọi kỹ thuật")); self._r = None
        v = QVBoxLayout(self); v.setContentsMargins(26, 22, 26, 22); v.setSpacing(16)
        v.addWidget(Label(T("Xe đang gặp chuyện gì?"), 24, bold=True))
        g = QGridLayout(); g.setSpacing(12)
        for i, k in enumerate(OV.REPORT_REASONS):
            b = Btn(tr("op_reason_" + k), self.ICON.get(k, "circle-help"), h=78, px=17); b.setMinimumWidth(270)
            b.clicked.connect(lambda _=False, r=k: self._go(r)); g.addWidget(b, i // 2, i % 2)
        v.addLayout(g)
        c = Btn(T("Quay lại"), "", "flat", 48); c.clicked.connect(self.reject); v.addWidget(c, 0, Qt.AlignmentFlag.AlignRight)

    def _go(self, r):
        self._r = r; self.accept()

    def payload(self) -> dict:
        return {"reason": self._r or "other", "note": "HMI"}


class _Fact(QWidget):
    clicked = pyqtSignal()

    def __init__(self, first=False, click=False):
        super().__init__()
        self._first, self._click = first, click
        self.setProperty("v5paint", True)
        if click:
            self.setCursor(Qt.CursorShape.PointingHandCursor)
        v = QVBoxLayout(self); v.setContentsMargins(0 if first else 18, 14, 4, 0); v.setSpacing(0)
        self.k, self.v = Label("", 15, "mut"), Label("", 21, "ink", True)
        for w in (self.k, self.v):
            w.setSizePolicy(QSizePolicy.Policy.Ignored, QSizePolicy.Policy.Preferred); v.addWidget(w)

    def set(self, k, v, tok="ink"):
        self.k.setText(k); self.v.setText(v); self.v.set_token(tok)

    def mouseReleaseEvent(self, _e):
        if self._click:
            self.clicked.emit()

    def paintEvent(self, _e):
        p = QPainter(self); p.setPen(QPen(TH.c("shade"), 1)); p.drawLine(0, 0, self.width(), 0)
        if not self._first:
            p.drawLine(0, 12, 0, self.height())
        p.end()


# ------------------------------------------------------------------ cột phải
class OperatorSide(QWidget):
    """Thay bảng người vận hành của 4.26, giữ tín hiệu và hàm nhận dữ liệu."""
    action_requested = pyqtSignal(str); set_pose_requested = pyqtSignal(); incident_requested = pyqtSignal(str)
    run_route = pyqtSignal(dict); all_routes = pyqtSignal(); cancel_mission = pyqtSignal(); stuck_action = pyqtSignal(str)
    motor_on = pyqtSignal(); go_charge = pyqtSignal(); call_stop = pyqtSignal(); handle_mode = pyqtSignal(str)

    def __init__(self, dialog_factory=None):
        super().__init__()
        self.setObjectName("V5Side"); self.setAttribute(Qt.WidgetAttribute.WA_StyledBackground, True)
        self._dlg = dialog_factory or (lambda: CallDialog(self.window()))
        self._ms, self._loc, self._link = None, None, None
        self._view: dict = {"key": "off", "text": "", "todo": "", "hint": ""}
        self._mission: dict = {}
        self._picks: list[tuple[_Pick, dict]] = []
        self._sel: str | None = None
        self._sig = None
        self.calling = False
        v = QVBoxLayout(self); v.setContentsMargins(24, 22, 24, 22); v.setSpacing(12)
        self._h = Label("", 21, bold=True, wrap=True); v.addWidget(self._h)
        self._p = Label("", 16, "mut", wrap=True); v.addWidget(self._p)
        self._time = Label("", 16, "mut", True); v.addWidget(self._time)
        self._list = QWidget(); self._lv = QVBoxLayout(self._list); self._lv.setContentsMargins(0, 0, 0, 0); self._lv.setSpacing(9); v.addWidget(self._list)
        self._all = Btn("", "list", "flat", 44, 16); self._all.clicked.connect(self.all_routes); v.addWidget(self._all, 0, Qt.AlignmentFlag.AlignLeft)
        self._chg = Btn("", "battery-charging", "flat", 44, 16); self._chg.clicked.connect(self.go_charge); v.addWidget(self._chg, 0, Qt.AlignmentFlag.AlignLeft); self.has_charger = False
        self._tl = Timeline()
        sc = QScrollArea(); sc.setWidgetResizable(True); sc.setHorizontalScrollBarPolicy(Qt.ScrollBarPolicy.ScrollBarAlwaysOff); w = QWidget(); wl = QVBoxLayout(w); wl.setContentsMargins(0, 0, 0, 0); wl.addWidget(self._tl); wl.addStretch(); sc.setWidget(w)
        self._tls = sc; v.addWidget(sc, 1)
        self._gap = QWidget(); self._gap.setSizePolicy(QSizePolicy.Policy.Preferred, QSizePolicy.Policy.Expanding); v.addWidget(self._gap, 1)
        self.b = {}
        def add(key, icon, kind, h, px, slot, cls=Btn):
            b = cls("", icon, kind, h, px); self.b[key] = b
            (b.held if cls is HoldBtn else b.clicked).connect(slot); v.addWidget(b); return b
        add("start", "play", "ok", 84, 26, self._start)
        add("motor", "power", "primary", 84, 22, self.motor_on, HoldBtn)
        add("confirm", "check", "ok", 84, 26, lambda: self.action_requested.emit("CONFIRM"))
        add("resume", "play", "ok", 84, 24, lambda: self.action_requested.emit("RESUME"))
        add("retry", "rotate-ccw", "ok", 76, 22, lambda: self.stuck_action.emit("retry"))
        add("skip", "corner-up-right", "plain", 54, 17, lambda: self.stuck_action.emit("skip"))
        add("pause", "pause", "plain", 76, 24, lambda: self.action_requested.emit("PAUSE"))
        add("bypass", "corner-up-right", "plain", 60, 18, lambda: self.stuck_action.emit("bypass"))
        add("pose", "map-pin", "primary", 76, 20, self.set_pose_requested)
        add("cancel", "", "danger", 48, 16, self.cancel_mission)
        add("call", "phone-call", "plain", 48, 16, self._call)
        self.retranslate()

    # dữ liệu --------------------------------------------------------------------
    def set_mission(self, ms: dict): self._ms = ms
    def set_loc_state(self, st): self._loc = st
    def set_link(self, ok): self._link = ok

    def set_routes(self, routes: list[dict], records: list[dict]):
        """3 lộ trình chạy gần đây nhất đứng trước, rồi tới các lộ trình khác."""
        last: dict[str, str] = {}
        for r in records:
            last[r.get("route_id")] = max(last.get(r.get("route_id"), ""), str(r.get("started_at") or ""))
        rs = sorted([r for r in routes if r.get("waypoints")], key=lambda r: (last.get(r.get("id"), ""), str(r.get("updated_at") or "")), reverse=True)
        n = 4
        sig = [(r.get("id"), r.get("name"), len(r["waypoints"]), last.get(r.get("id"))) for r in rs[:n]]
        if sig == self._sig:
            return
        self._sig = sig
        for w, _ in self._picks:
            w.setParent(None); w.deleteLater()
        self._picks = []
        for r in rs[:n]:
            t = usual_seconds(r.get("id"), records); name, stops = route_label(r)
            w = _Pick(name, f"{minutes(t)}, {stops}" if t else stops); w.clicked.connect(lambda i=r.get("id"): self._pick(i))
            self._lv.addWidget(w); self._picks.append((w, r))
        if self._sel not in [r.get("id") for _, r in self._picks]:
            self._sel = self._picks[0][1].get("id") if self._picks else None
        self._pick(self._sel); self.apply(self._view, self._mission); self._fit()

    def _fit(self):
        """5.1: cửa sổ thấp thì bớt thẻ việc thay vì để các thẻ chồng lên nhau."""
        n = 2 if self.height() < 600 else 3 if self.height() < 680 else 4
        for i, (w, _) in enumerate(self._picks):
            w.setVisible(i < n)
        if self._picks and self._sel not in [r.get("id") for _, r in self._picks[:n]]:
            self._pick(self._picks[0][1].get("id"))

    def resizeEvent(self, e):
        super().resizeEvent(e); self._fit()

    def _pick(self, rid):
        self._sel = rid
        for w, r in self._picks:
            w.set_on(r.get("id") == rid)

    def _start(self):
        r = next((r for _, r in self._picks if r.get("id") == self._sel), None)
        if r:
            self.run_route.emit(r)
        else:
            self.all_routes.emit()

    def _call(self):
        if self.calling:
            self.call_stop.emit(); return
        d = self._dlg()
        if d.exec():
            self.incident_requested.emit(json.dumps(d.payload(), ensure_ascii=False))

    def set_calling(self, on: bool):
        self.calling = bool(on); self.b["call"].setText(T("Tắt còi gọi") if on else T("Gọi kỹ thuật")); self.b["call"].set_kind("danger" if on else "plain")

    # hiện --------------------------------------------------------------------------
    def apply(self, view: dict, m: dict):
        """view: kết quả status_line.view; m: {"items","eta_s","can_pause","can_resume","resume_note","can_bypass","can_cancel"}"""
        self._view, self._mission = view, m
        k = view["key"]
        idle = k == "ready"; run = k in ("run", "transfer")
        self._list.setVisible(idle and bool(self._picks)); self._all.setVisible(idle and bool(self._picks))
        self._chg.setVisible(idle and self.has_charger)
        eta = m.get("eta_s")
        if idle:
            self._h.setText(T("Chọn việc") if self._picks else T("Chưa có lộ trình")); self._p.setText("" if self._picks else T("Nhờ kỹ sư tạo lộ trình trước."))
        elif run:
            self._h.setText(T("Khoảng {} phút nữa xong", max(1, round(eta / 60))) if eta is not None and eta > 0 else view["text"]); self._p.setText(m.get("name") or "")
        else:
            self._h.setText(view.get("todo") or view["text"]); self._p.setText(view.get("hint") or "")
        self._p.setVisible(bool(self._p.text())); self._time.hide()
        items = m.get("items") or []
        show_tl = bool(items) and k in ("run", "transfer", "confirm", "paused")
        self._tl.set_items(items if show_tl else []); self._tls.setVisible(show_tl); self._gap.setVisible(not show_tl)
        on = {"start": idle and bool(self._picks), "motor": k in ("motor", "soft"), "confirm": k == "confirm", "resume": k == "paused" and m.get("can_resume", True), "retry": k == "stuck", "skip": k == "stuck",
              "pause": run and m.get("can_pause", True), "bypass": k == "block" and m.get("can_bypass", False), "pose": k == "loc",
              "cancel": bool(m.get("can_cancel")) and k not in ("ready",), "call": True}
        if k == "paused" and not m.get("can_resume", True):
            self._p.setText(tr("op_resume_acs")); self._p.setVisible(True)
        for n, b in self.b.items():
            b.setVisible(bool(on.get(n)))

    def retranslate(self):
        for k, t in (("start", T("Chạy")), ("motor", T("Giữ để bật motor")), ("confirm", T("Xác nhận")), ("resume", T("Chạy tiếp")), ("retry", T("Thử lại")), ("skip", T("Bỏ qua điểm này")),
                     ("pause", T("Tạm dừng")), ("bypass", T("Cho xe đi vòng")), ("pose", T("Đặt lại vị trí")), ("cancel", T("Huỷ chuyến"))):
            self.b[k].setText(t)
        self._chg.setText(T("Về trạm sạc")); self._all.setText(T("Tất cả lộ trình")); self.set_calling(self.calling)
        self._sig = None; self.apply(self._view, self._mission)


# ------------------------------------------------------------------ trang
class HomePage(QWidget):
    connection_toggle = pyqtSignal(); switch_user_requested = pyqtSignal(); motor_enable_requested = pyqtSignal(bool); conveyor_clicked = pyqtSignal()

    def __init__(self):
        super().__init__()
        lay = QHBoxLayout(self); lay.setContentsMargins(0, 0, 0, 0); lay.setSpacing(0)
        st = QWidget(); sv = QVBoxLayout(st); sv.setContentsMargins(28, 20, 28, 20); sv.setSpacing(12)
        self.view = VehicleView(); sv.addWidget(self.view, 1)
        self._facts = QHBoxLayout(); self._facts.setSpacing(0); sv.addLayout(self._facts); lay.addWidget(st, 1)
        self.side = OperatorSide(); self._side_panel = CollapsiblePanel(self.side, 400, "right", "home.side", foldable=False)      # 5.4.2: kéo được
        self._side_panel.DRAG_MIN = 320; self._panel_fit = PanelFit(self, self._side_panel, middle=380, right_min=320); lay.addWidget(self._side_panel)
        self._belts: list[dict] = []; self._cargo: dict[int, bool] = {}
        self._speed, self._pose, self._near = 0.0, None, ""
        self._motor_armed, self._driver_t, self.driver_seen = False, 0.0, False
        self._moving, self._stations, self._st_t = False, [], 0.0
        self.apply_model()

    # cấu hình -----------------------------------------------------------------------
    def apply_model(self, _devices=None):
        from agv_hmi.core import robot_profile as RP
        try:
            p = RP.active_profile(RP.load_store())
        except Exception:
            p = RP.normalize(None)
        self.view.set_model(p)
        self._belts = RM.devices(p) if p.get("robot_type") != "forklift" else []
        while self._facts.count():
            w = self._facts.takeAt(0).widget()
            if w:
                w.setParent(None); w.deleteLater()
        self._f_main = _Fact(first=True); self._facts.addWidget(self._f_main, 3)
        self._f_belt = {}
        for d in self._belts:
            f = _Fact(click=True); f.clicked.connect(self.conveyor_clicked); self._facts.addWidget(f, 2); self._f_belt[d["id"]] = f
        self._refresh()

    # dữ liệu --------------------------------------------------------------------------
    def update_connection(self, _state): pass
    def update_plc_connection(self, _state): pass
    def update_estop(self, _a): pass

    def update_agv_status(self, moving: bool):
        self._moving = moving

    def update_conveyor_cargo(self, belt0: int, has: bool):
        self._cargo[belt0 + 1] = bool(has); self.view.set_load(belt0 + 1, has); self._refresh()

    def feed_plc(self, x_mask: int):
        for d in self._belts:
            for i, on in enumerate(RM.sensors_from_mask(d, x_mask)):
                self.view.set_sensor(d["id"], i + 1, bool(on))

    def set_speed(self, v: float, w: float = 0.0):
        self._speed = v; self.view.set_moving(0 if abs(v) < 0.03 and abs(w) < 0.05 else (-1 if v < -0.03 else 1)); self._refresh()

    def set_pose(self, x: float, y: float):
        now = time.monotonic()
        if now - self._st_t > 5.0:
            self._stations, self._st_t = ST.load(), now
        self._pose = (x, y); self._near = near_station(x, y, self._stations)

    def update_driver_status(self, payload: str):
        try:
            d = json.loads(payload or "{}")
        except ValueError:
            return
        if isinstance(d, dict):
            self._driver_t = time.monotonic(); self.driver_seen = True
            self._motor_armed = bool(d.get("armed")) and bool(d.get("online"))

    def motor_state(self) -> bool | None:
        """True bật / False tắt / None không biết (chưa có hoặc mất dữ liệu driver)."""
        return self._motor_armed if self.driver_seen and time.monotonic() - self._driver_t < 3.0 else None

    def motor_request_done(self): pass

    def _refresh(self):
        if abs(self._speed) >= 0.03:
            self._f_main.set(T("Tốc độ"), f"{abs(self._speed):.1f} m/s")
        else:
            self._f_main.set(T("Vị trí"), self._near or "—")
        for d in self._belts:
            has = self._cargo.get(d["id"], False)
            self._f_belt[d["id"]].set(T("Băng tải {}", d["id"]), T("Có khay") if has else T("Trống"), "ink")

    def resizeEvent(self, e):
        w = max(320, min(460, int(self.width() * 0.335))); self._side_panel._default_w = w
        if self._side_panel.user_width() is None:
            self._side_panel.set_expanded_width(w)
        super().resizeEvent(e)

    def add_dashboard(self, _w): pass
    def insert_operator_panel(self, _w): pass

    def retranslate(self):
        self.side.retranslate(); self._refresh()


_ = paint_icon
