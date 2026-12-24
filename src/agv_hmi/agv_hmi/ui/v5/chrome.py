"""Khung cửa sổ 5.0: thanh trạng thái đổi màu ở trên, thanh menu 6 mục bên trái, dải mục con."""
from __future__ import annotations

from PyQt6.QtCore import QPoint, QPointF, QRectF, QSize, Qt, pyqtSignal
from PyQt6.QtGui import QAction, QColor, QFontMetrics, QPainter, QPen, QPixmap
from PyQt6.QtWidgets import QAbstractButton, QHBoxLayout, QLabel, QMenu, QSizePolicy, QVBoxLayout, QWidget, QWidgetAction

from agv_hmi.core import nav_groups as NG
from agv_hmi.core.brand import logo_pixmap
from agv_hmi.ui import anim
from agv_hmi.ui.i18n import LANGUAGES, T, get_lang, set_lang, tr
from agv_hmi.ui.v5 import theme as TH
from agv_hmi.ui.v5.flags import flag_icon
from agv_hmi.ui.v5.icons import paint_icon, qicon
from agv_hmi.ui.v5.widgets import Label, Seg, font

TONES = {"ready": "#1475BC", "run": "#17814B", "warn": "#F2A516", "halt": "#B92C1E", "off": "#0F5A94"}
HEAD_H, RAIL_W = 72, 96
SHORT = {"vi": "VI", "en": "EN", "ko": "KO", "ja": "JA", "zh": "ZH"}


def language_menu(parent, on_pick) -> QMenu:
    m = QMenu(parent); m.setObjectName("V5Lang")
    for it in LANGUAGES:
        cur = it["code"] == get_lang()
        a = QAction(it["label"] + ("\t✓" if cur else ""), m); a.setData(it["code"]); a.setIcon(flag_icon(it["code"], 22)); a.setIconVisibleInMenu(True)
        a.triggered.connect(lambda _=False, c=it["code"]: on_pick(c))
        m.addAction(a)
    m.setMinimumWidth(240)
    return m


class _Chip(QAbstractButton):
    """Ô nhỏ trên thanh trạng thái, nền trong suốt theo màu thanh."""

    def __init__(self, icon: str, text: str = "", parent=None):
        super().__init__(parent)
        self._icon, self._fg, self._dot = icon, QColor("#FFFFFF"), None
        self.setText(text); self.setCursor(Qt.CursorShape.PointingHandCursor)
        self.setSizePolicy(QSizePolicy.Policy.Fixed, QSizePolicy.Policy.Fixed)
        self._hov = False

    def set(self, icon=None, text=None, dot="keep"):
        if icon is not None and icon != self._icon:
            self._icon = icon; self.update()
        if dot != "keep" and dot != self._dot:
            self._dot = dot; self.update()
        if text is not None and text != self.text():
            self.setText(text); self.updateGeometry(); self.update()

    def set_fg(self, c: QColor):
        if c != self._fg:
            self._fg = c; self.update()

    def sizeHint(self):
        w = QFontMetrics(font(15, True)).horizontalAdvance(self.text()) + 8 if self.text() else 0
        return QSize(22 + 26 + w, 46)

    def enterEvent(self, e): self._hov = True; self.update(); super().enterEvent(e)
    def leaveEvent(self, e): self._hov = False; self.update(); super().leaveEvent(e)

    def paintEvent(self, _e):
        p = QPainter(self); p.setRenderHint(QPainter.RenderHint.Antialiasing)
        bg = QColor(self._fg); bg.setAlphaF(0.27 if self._hov or self.isDown() else 0.16)
        p.setPen(Qt.PenStyle.NoPen); p.setBrush(bg); p.drawRoundedRect(QRectF(self.rect()), 10, 10)
        paint_icon(p, self._icon, 12, (self.height() - 22) / 2, 22, self._fg, 2.0)
        if self.text():
            p.setPen(self._fg); p.setFont(font(15, True)); p.drawText(QRectF(42, 0, self.width(), self.height()), Qt.AlignmentFlag.AlignVCenter, self.text())
        if self._dot:
            p.setPen(QPen(QColor("#FFFFFF"), 2)); p.setBrush(QColor(self._dot)); p.drawEllipse(QRectF(27, 9, 12, 12))
        p.end()


class _StopButton(QAbstractButton):
    def __init__(self, parent=None):
        super().__init__(parent)
        self.setCursor(Qt.CursorShape.PointingHandCursor); self.setFixedHeight(54)
        self.setSizePolicy(QSizePolicy.Policy.Fixed, QSizePolicy.Policy.Fixed)

    def sizeHint(self):
        return QSize(QFontMetrics(font(20, True)).horizontalAdvance(self.text()) + 86, 54)

    def paintEvent(self, _e):
        p = QPainter(self); p.setRenderHint(QPainter.RenderHint.Antialiasing)
        p.setPen(QPen(QColor("#FFFFFF"), 3)); p.setBrush(QColor("#A32315" if self.isDown() else "#D23A2A"))
        p.drawRoundedRect(QRectF(self.rect()).adjusted(1.5, 1.5, -1.5, -1.5), 12, 12)
        f = font(20, True); w = QFontMetrics(f).horizontalAdvance(self.text()) + 36; x = (self.width() - w) / 2
        paint_icon(p, "octagon-x", x, (self.height() - 27) / 2, 27, QColor("#FFFFFF"), 2.1)
        p.setPen(QColor("#FFFFFF")); p.setFont(f); p.drawText(QRectF(x + 36, 0, w, self.height()), Qt.AlignmentFlag.AlignVCenter, self.text())
        p.end()


class _WinBtn(QAbstractButton):
    """Nút cửa sổ ở góc trên phải: ẩn xuống, phóng to / thu lại, đóng."""

    def __init__(self, kind: str, parent=None):
        super().__init__(parent)
        self._k, self._fg, self._hov, self._max = kind, QColor("#FFFFFF"), False, False
        self.setFixedSize(42, 42); self.setCursor(Qt.CursorShape.PointingHandCursor)

    def set_fg(self, c: QColor):
        if c != self._fg:
            self._fg = c; self.update()

    def set_max(self, on: bool): self._max = bool(on); self.update()
    def enterEvent(self, e): self._hov = True; self.update(); super().enterEvent(e)
    def leaveEvent(self, e): self._hov = False; self.update(); super().leaveEvent(e)

    def paintEvent(self, _e):
        p = QPainter(self); p.setRenderHint(QPainter.RenderHint.Antialiasing); fg = self._fg
        if self._hov or self.isDown():
            bg = QColor(self._fg); bg.setAlphaF(0.34 if self.isDown() else 0.22)
            if self._k == "close":
                bg, fg = QColor("#A32315" if self.isDown() else "#D23A2A"), QColor("#FFFFFF")
            p.setPen(Qt.PenStyle.NoPen); p.setBrush(bg); p.drawRoundedRect(QRectF(self.rect()), 9, 9)
        pen = QPen(fg, 2.0); pen.setCapStyle(Qt.PenCapStyle.RoundCap); pen.setJoinStyle(Qt.PenJoinStyle.RoundJoin)
        p.setPen(pen); p.setBrush(Qt.BrushStyle.NoBrush); c = self.width() / 2; r = 7.0
        if self._k == "min":
            p.drawLine(QPointF(c - r, c), QPointF(c + r, c))
        elif self._k == "close":
            p.drawLine(QPointF(c - r, c - r), QPointF(c + r, c + r)); p.drawLine(QPointF(c + r, c - r), QPointF(c - r, c + r))
        elif not self._max:
            p.drawRoundedRect(QRectF(c - r, c - r, 2 * r, 2 * r), 2, 2)
        else:                                                    # đang phóng to: hai ô lồng nhau = thu lại
            p.drawRoundedRect(QRectF(c - r, c - r + 3.5, 10.5, 10.5), 2, 2)
            p.drawPolyline([QPointF(c - r + 4, c - r), QPointF(c + r, c - r), QPointF(c + r, c + r - 4)])
        p.end()


class _Say(QWidget):
    """Biểu tượng + một câu trạng thái, tự thu chữ khi hẹp."""

    def __init__(self, parent=None):
        super().__init__(parent)
        self._i, self._t, self._fg = "circle-check", "", QColor("#FFFFFF")
        self.setSizePolicy(QSizePolicy.Policy.Expanding, QSizePolicy.Policy.Expanding); self.setMinimumWidth(120)

    def set(self, icon, text, fg):
        if (icon, text, fg) != (self._i, self._t, self._fg):
            self._i, self._t, self._fg = icon, text, fg; self.setToolTip(text); self.update()

    def paintEvent(self, _e):
        p = QPainter(self); y = self.height() / 2
        paint_icon(p, self._i, 2, y - 15, 30, self._fg, 2.1)
        w = self.width() - 48; px = 23
        while px > 16 and QFontMetrics(font(px, True)).horizontalAdvance(self._t) > w:
            px -= 1
        f = font(px, True); p.setFont(f); p.setPen(self._fg)
        p.drawText(QRectF(44, 0, w, self.height()), Qt.AlignmentFlag.AlignVCenter, QFontMetrics(f).elidedText(self._t, Qt.TextElideMode.ElideRight, int(w)))
        p.end()


class TitleBar(QWidget):
    """Thanh trạng thái. Giữ nguyên tín hiệu và hàm set_* của bản 4.x để phần còn lại của app không đổi."""
    minimize_clicked = pyqtSignal(); maximize_clicked = pyqtSignal(); close_clicked = pyqtSignal()
    language_changed = pyqtSignal(str); estop_clicked = pyqtSignal(); alarms_clicked = pyqtSignal()
    menu_clicked = pyqtSignal(); focus_clicked = pyqtSignal(); safety_chip_clicked = pyqtSignal(); nav_chip_clicked = pyqtSignal()
    mission_chip_clicked = pyqtSignal(); fleet_chip_clicked = pyqtSignal(); battery_clicked = pyqtSignal(); plc_chip_clicked = pyqtSignal()
    fullscreen_clicked = pyqtSignal(); switch_user_clicked = pyqtSignal(); motor_clicked = pyqtSignal()

    def __init__(self, parent=None, level: str = "operator"):
        super().__init__(parent)
        self._win, self._level = parent, level
        self.setFixedHeight(HEAD_H); self.setProperty("v5paint", True)
        self._tone, self._view = "off", {"icon": "wifi-off", "text": ""}
        self._conn, self._acs, self._alarm_n, self._alarm_lv = "offline", None, 0, "info"
        self._states = {k: ("off", "") for k in ("ros", "acs", "nav", "plc", "safety", "fleet")}
        self._plc_level = None
        self._press: QPoint | None = None
        lay = QHBoxLayout(self); lay.setContentsMargins(0, 0, 10, 0); lay.setSpacing(10)
        self._mark = QLabel(); self._mark.setFixedSize(RAIL_W, HEAD_H); self._mark.setAlignment(Qt.AlignmentFlag.AlignCenter)
        TH.raw_css(self._mark, "background:#FFFFFF;")
        pm = logo_pixmap()
        if not pm.isNull():
            pm = pm.scaled(148, 116, Qt.AspectRatioMode.KeepAspectRatio, Qt.TransformationMode.SmoothTransformation); pm.setDevicePixelRatio(2.0)
            self._mark.setPixmap(pm)
        lay.addWidget(self._mark); lay.addSpacing(6)
        self._say = _Say(); lay.addWidget(self._say, 1)
        self._bell = _Chip("bell"); self._bell.hide()
        self._pad = _Chip("gamepad-2"); self._pad.hide(); self._pad.clicked.connect(self._open_pad); self._pad_lost = False      # 5.2
        self._bat = _Chip("battery-medium", "—%"); self._net = _Chip("wifi", "ACS")
        self._lang = _Chip("flag:" + get_lang(), SHORT[get_lang()]); self._user = _Chip("user" if level == "operator" else "wrench")
        for w in (self._bell, self._pad, self._bat, self._net, self._lang, self._user):
            lay.addWidget(w)
        self._stop = _StopButton(); lay.addWidget(self._stop)
        # 5.1: góc trên phải: ẩn xuống, phóng to / thu lại, đóng. Cách nút DỪNG một khoảng để không bấm nhầm
        win = QHBoxLayout(); win.setSpacing(2); win.setContentsMargins(8, 0, 0, 0)
        self._w_min, self._w_max, self._w_close = _WinBtn("min"), _WinBtn("max"), _WinBtn("close")
        for b, sig in ((self._w_min, self.minimize_clicked), (self._w_max, self.maximize_clicked), (self._w_close, self.close_clicked)):
            b.clicked.connect(sig); win.addWidget(b)
        lay.addLayout(win)
        self._bell.clicked.connect(self.alarms_clicked); self._bat.clicked.connect(self.battery_clicked)
        self._net.clicked.connect(self._open_states); self._lang.clicked.connect(self._open_lang)
        self._user.clicked.connect(self._open_user); self._stop.clicked.connect(self.estop_clicked)
        self.retranslate(); self._paint_tone()

    # trạng thái --------------------------------------------------------------
    def set_status(self, v: dict):
        self._view = v
        if v["tone"] != self._tone:
            self._tone = v["tone"]; self._paint_tone()
        self._say.set(v["icon"], v["text"], self._fg())

    def _fg(self) -> QColor:
        return QColor("#0C2C4D") if self._tone == "warn" else QColor("#FFFFFF")

    def _paint_tone(self):
        for w in (self._bell, self._pad, self._bat, self._net, self._lang, self._user, self._w_min, self._w_max, self._w_close):
            w.set_fg(self._fg())
        self._say.set(self._view["icon"], self._view["text"], self._fg()); self.update()

    def paintEvent(self, _e):
        p = QPainter(self); p.fillRect(self.rect(), QColor(TONES[self._tone])); p.end()

    def set_page_title(self, _t: str): pass

    def set_connection(self, state: str):
        self._conn = state
        self._states["ros"] = ({"online": "ok", "idle": "warn"}.get(state, "bad"), tr(f"status_{state}")); self._sync_net()

    def set_acs(self, state):
        self._acs = state
        self._states["acs"] = ({"online": "ok", "lost": "bad"}.get(state, "off"),
                               {"online": T("Đã kết nối"), "lost": T("Mất kết nối")}.get(state, T("Chưa bật"))); self._sync_net()

    def _sync_net(self):
        worst = [s for s, _ in self._states.values()]
        dot = "#D23A2A" if "bad" in worst else "#F2A516" if "warn" in worst else None
        self._net.set("wifi" if self._acs == "online" else "wifi-off", "ACS", dot)

    def set_battery(self, pct: int, charging: bool = False):
        ic = "battery-charging" if charging else "battery-warning" if pct < 0 else "battery-low" if pct < 20 else "battery-medium" if pct < 60 else "battery-full"
        self._bat.set(ic, "—%" if pct < 0 else f"{int(pct)}%", "#D23A2A" if 0 <= pct < 15 and not charging else None)

    def set_gamepad(self, on: bool, pct, lost: bool):
        self._pad_lost = lost; self._pad.setVisible(on); self._pad.setToolTip(T("Tay cầm"))
        self._pad.set(text=f"{pct}%" if pct is not None else "", dot="#D23A2A" if lost or (pct is not None and pct < 15) else None)

    def _open_pad(self):
        m = QMenu(self); m.setMinimumWidth(330)
        rows = [(T("Giữ L1"), T("Lái, tốc độ thường")), (T("Giữ L1 và R1"), T("Chạy nhanh")), ("R2", T("Phanh")), (T("Cần trái, cần phải"), T("Tiến lùi, quay"))]
        for n, t in rows:
            a = QWidgetAction(m); a.setDefaultWidget(_StateRow(n, t, "bad" if self._pad_lost else "ok")); m.addAction(a)
        self._drop(m, self._pad)

    def set_safety_chip(self, state):
        lv = {None: "off", "ok": "ok", "slow": "warn", "override": "warn"}.get(state, "bad")
        self._states["safety"] = (lv, tr(f"sf_state_{state}") if state else T("Chưa có dữ liệu")); self._sync_net()

    def set_nav_chip(self, ready):
        self._states["nav"] = ("off", T("Đang tắt")) if ready is None else ("ok", T("Sẵn sàng")) if ready else ("off", T("Đang tắt")); self._sync_net()

    def set_mission_chip(self, _kind, _text): pass

    def set_fleet_chip(self, level: str, text: str):
        self._states["fleet"] = (level if level in ("ok", "warn", "bad") else "off", text); self._sync_net()

    def set_plc_chip(self, level: str):
        self._plc_level = level
        self._states["plc"] = (level, {"ok": T("Đang kết nối"), "warn": T("Có cảnh báo"), "bad": T("Mất kết nối")}.get(level, T("Chưa có dữ liệu"))); self._sync_net()

    def set_alarm_badge(self, n: int, level: str | None = None):
        self._alarm_n = int(n); self._bell.setVisible(n > 0)
        self._bell.set(text=str(n), dot="#D23A2A" if level in ("error", "critical") else None)

    def set_focus_mode(self, _on): pass
    def set_maximized(self, on):
        self._w_max.set_max(bool(on)); self._w_max.setToolTip(T("Thu lại cửa sổ") if on else T("Phóng to"))

    # menu ----------------------------------------------------------------------
    def _drop(self, m: QMenu, w: QWidget):
        m.exec(w.mapToGlobal(QPoint(min(0, w.width() - m.sizeHint().width()), w.height() + 6)))

    def _open_lang(self):
        self._drop(language_menu(self, self._pick_lang), self._lang)

    def _pick_lang(self, code: str):
        if code != get_lang() and set_lang(code):
            self.language_changed.emit(code)

    def _open_states(self):
        m = QMenu(self); m.setMinimumWidth(330)
        rows = (("ros", T("Xe (ROS)"), None), ("acs", "ACS", self.fleet_chip_clicked), ("nav", T("Điều hướng"), self.nav_chip_clicked),
                ("plc", "PLC", self.plc_chip_clicked), ("safety", T("Lớp an toàn"), self.safety_chip_clicked), ("fleet", "Fleet", self.fleet_chip_clicked))
        for k, name, sig in rows:
            lv, txt = self._states[k]
            a = QWidgetAction(m); w = _StateRow(name, txt, lv); a.setDefaultWidget(w)
            w.clicked.connect(m.close)
            if sig is not None:
                w.clicked.connect(sig)
            m.addAction(a)
        self._drop(m, self._net)

    def _open_user(self):
        m = QMenu(self); m.setMinimumWidth(270)
        head = QWidgetAction(m)
        head.setDefaultWidget(_Pad(Label({"operator": T("Vận hành"), "engineer": T("Kỹ sư"), "expert": T("Nâng cao")}[self._level], 17, bold=True)))
        m.addAction(head); m.addSeparator()
        full = self._win is not None and self._win.isFullScreen()
        for ic, text, sig in (("power", T("Bật / tắt motor"), self.motor_clicked), ("log-out", T("Đổi người dùng"), self.switch_user_clicked),
                              ("fullscreen" if not full else "minimize-2", T("Thoát toàn màn hình") if full else T("Toàn màn hình"), self.fullscreen_clicked)):
            m.addAction(qicon(ic, 22, TH.c("mut")), text, sig.emit)
        self._drop(m, self._user)

    def retranslate(self):
        self._stop.setText(T("DỪNG")); self._stop.updateGeometry(); self._stop.update()
        self._stop.setToolTip(T("Dừng xe bằng phần mềm. Nút đỏ trên thân xe mới là dừng khẩn cấp."))
        self._w_min.setToolTip(T("Ẩn xuống")); self._w_close.setToolTip(T("Đóng ứng dụng")); self.set_maximized(self._w_max._max)
        self._lang.set(icon="flag:" + get_lang(), text=SHORT[get_lang()]); self._lang.setToolTip(T("Ngôn ngữ"))
        self.set_acs(self._acs); self.set_connection(self._conn)

    # kéo cửa sổ -------------------------------------------------------------------
    def mousePressEvent(self, e):
        if e.button() == Qt.MouseButton.LeftButton:
            self._press = e.globalPosition().toPoint()

    def mouseMoveEvent(self, e):
        if self._press is not None and (e.globalPosition().toPoint() - self._press).manhattanLength() > 6 and self._win is not None and not self._win.isFullScreen():
            self._press = None
            h = self._win.windowHandle()
            if h is not None:
                h.startSystemMove()

    def mouseReleaseEvent(self, _e): self._press = None

    def mouseDoubleClickEvent(self, _e): self.maximize_clicked.emit()


class _Pad(QWidget):
    def __init__(self, w):
        super().__init__(); lay = QHBoxLayout(self); lay.setContentsMargins(16, 10, 16, 8); lay.addWidget(w)


class _StateRow(QAbstractButton):
    def __init__(self, name, text, level):
        super().__init__()
        self._d = (name, text, level); self._hov = False
        self.setFixedHeight(52); self.setMinimumWidth(330); self.setCursor(Qt.CursorShape.PointingHandCursor)

    def enterEvent(self, _e): self._hov = True; self.update()
    def leaveEvent(self, _e): self._hov = False; self.update()

    def paintEvent(self, _e):
        p = QPainter(self); p.setRenderHint(QPainter.RenderHint.Antialiasing)
        n, t, lv = self._d
        if self._hov:
            p.setPen(Qt.PenStyle.NoPen); p.setBrush(TH.c("hover")); p.drawRoundedRect(QRectF(self.rect()).adjusted(2, 1, -2, -1), 8, 8)
        p.setPen(Qt.PenStyle.NoPen); p.setBrush(TH.c({"ok": "ok", "warn": "warn", "bad": "stop"}.get(lv, "shade"))); p.drawEllipse(QRectF(16, 20, 12, 12))
        p.setPen(TH.c("ink")); p.setFont(font(16, True)); p.drawText(QRectF(42, 0, 150, 52), Qt.AlignmentFlag.AlignVCenter, n)
        f = font(14); p.setFont(f); p.setPen(TH.c("mut")); r = QRectF(170, 0, self.width() - 186, 52)
        p.drawText(r, Qt.AlignmentFlag.AlignVCenter | Qt.AlignmentFlag.AlignRight, QFontMetrics(f).elidedText(t, Qt.TextElideMode.ElideRight, int(r.width())))
        p.end()


class RailButton(QAbstractButton):
    def __init__(self, icon, text, parent=None):
        super().__init__(parent)
        self._icon, self._on, self._hov, self._badge = icon, False, False, 0
        self.setText(text); self.setCursor(Qt.CursorShape.PointingHandCursor)
        self.setSizePolicy(QSizePolicy.Policy.Expanding, QSizePolicy.Policy.Preferred)
        self.setMinimumHeight(54); self.setMaximumHeight(80); self.setProperty("v5paint", True)

    def sizeHint(self): return QSize(RAIL_W - 16, 78)
    def set_active(self, on):
        if on != self._on:
            self._on = on; self.update()

    def is_active(self): return self._on

    def set_badge(self, n):
        if n != self._badge:
            self._badge = n; self.update()

    def enterEvent(self, e): self._hov = True; self.update()
    def leaveEvent(self, e): self._hov = False; self.update()

    def paintEvent(self, _e):
        p = QPainter(self); p.setRenderHint(QPainter.RenderHint.Antialiasing)
        r = QRectF(self.rect()).adjusted(0, 1, 0, -1)
        if self._on or self._hov or self.isDown():
            p.setPen(Qt.PenStyle.NoPen); p.setBrush(TH.c("soft" if self._on else "hover")); p.drawRoundedRect(r, 12, 12)
        fg = TH.c("blue" if self._on else "mut"); h = self.height(); small = h < 66
        i = 24 if small else 27; f = font(12.5 if small else 13, self._on); fm = QFontMetrics(f)
        top = (h - i - fm.height() - 4) / 2; x = (self.width() - i) / 2
        paint_icon(p, self._icon, x, top, i, fg, 1.9)
        p.setPen(fg); p.setFont(f)
        w = fm.horizontalAdvance(self.text())
        if w > self.width() - 6:                                 # cỡ chữ rất lớn: co lại cho vừa thay vì cắt chữ
            f = p.font(); f.setPixelSize(max(11, int(f.pixelSize() * (self.width() - 6) / w))); p.setFont(f); fm = p.fontMetrics()
        p.drawText(QRectF(2, top + i + 4, self.width() - 4, fm.height()), Qt.AlignmentFlag.AlignCenter, fm.elidedText(self.text(), Qt.TextElideMode.ElideRight, self.width() - 6))
        if self._badge:
            p.setPen(Qt.PenStyle.NoPen); p.setBrush(TH.c("stop")); b = QRectF(x + i - 6, top - 5, 20, 18); p.drawRoundedRect(b, 9, 9)
            p.setPen(QColor("#FFFFFF")); p.setFont(font(11, True)); p.drawText(b, Qt.AlignmentFlag.AlignCenter, str(min(self._badge, 99)))
        p.end()


class Sidebar(QWidget):
    """Thanh menu bên trái. Giữ các hằng IDX_* và tín hiệu của bản 4.x."""
    page_changed = pyqtSignal(int); retranslate_requested = pyqtSignal(); toggle_requested = pyqtSignal(); main_clicked = pyqtSignal(int)
    IDX_HOME, IDX_MAPPING, IDX_NAV, IDX_ROUTES, IDX_CONVEYOR, IDX_MAPLIB, IDX_SETTINGS, IDX_FLEET = range(8)
    IDX_ALARMS, IDX_DIAG, IDX_REPORTS, IDX_STATIONS, IDX_SCHEDULE, IDX_SAFETY, IDX_FORKLIFT = range(8, 15)

    def __init__(self, role: str = "operator"):
        super().__init__()
        self.setObjectName("V5Rail"); self.setAttribute(Qt.WidgetAttribute.WA_StyledBackground, True); self.setFixedWidth(RAIL_W)
        self._role, self._hidden = role, False
        self._btns: list[tuple[RailButton, int]] = []
        lay = QVBoxLayout(self); lay.setContentsMargins(8, 10, 8, 10); lay.setSpacing(4)
        mains = NG.main_pages(role)
        for i in mains:
            if i == self.IDX_SETTINGS:
                lay.addStretch(1)
            b = RailButton(NG.MAIN_ICON[i], ""); b.clicked.connect(lambda _=False, k=i: self.main_clicked.emit(k))
            lay.addWidget(b); self._btns.append((b, i))
        self.retranslate()

    def switch(self, idx: int):
        main = NG.group_main(idx)
        for b, i in self._btns:
            b.set_active(i == main)
        self.page_changed.emit(idx)

    def set_badge(self, idx: int, n: int):
        for b, i in self._btns:
            if i == NG.group_main(idx):
                b.set_badge(n)

    def is_compact(self): return False
    def is_hidden_rail(self): return self._hidden
    def set_touch(self, _on): pass
    def set_compact(self, _c, _a=True): pass
    def set_ros_status(self, _t, ok=True): pass

    def set_hidden(self, hidden: bool, animate: bool = True):
        self._hidden = bool(hidden); self.setVisible(not hidden)

    def retranslate(self):
        for b, i in self._btns:
            b.setText(NG.main_title(i)); b.setToolTip(NG.main_title(i)); b.update()


class SubTabBar(QWidget):
    """Dải mục con (Bản đồ: Xem | Dựng | Kho | Trạm). Ẩn khi nhóm chỉ có một trang."""
    page_requested = pyqtSignal(int)

    def __init__(self, parent=None):
        super().__init__(parent)
        lay = QHBoxLayout(self); lay.setContentsMargins(14, 8, 14, 6)
        self._pages: list[int] = []; self._badges: dict[int, int] = {}
        self._seg = Seg([], None, h=38, icons=NG.SUB_ICON); self._seg.changed.connect(lambda v: self.page_requested.emit(int(v)))
        lay.addWidget(self._seg); lay.addStretch(1)
        self.setVisible(False)

    def set_group(self, pages, current):
        self._pages = list(pages)
        self._seg.set_items([(self._title(p), p) for p in pages], current)
        self.setVisible(NG.show_subtabs(pages, current))

    def set_current(self, idx): self._seg.set_value(idx)

    def set_badge(self, idx, n):
        self._badges[idx] = int(n); self._seg.set_badge(idx, n)

    def retranslate(self):
        self._seg.set_items([(self._title(p), p) for p in self._pages])

    @staticmethod
    def _title(i): return NG.sub_title(i)


_ = anim
