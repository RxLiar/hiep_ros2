"""Đăng nhập 5.0: Vận hành vào thẳng; Kỹ sư / Nâng cao dùng tài khoản và mật khẩu, có bàn phím trên màn hình."""
from __future__ import annotations

from PyQt6.QtCore import QPointF, QRectF, QSize, Qt, QTimer
from PyQt6.QtGui import QColor, QPainter, QPixmap
from PyQt6.QtWidgets import QDialog, QHBoxLayout, QLineEdit, QSizePolicy, QStackedWidget, QVBoxLayout, QWidget

from agv_hmi.core import accounts as ACC
from agv_hmi.core import prefs
from agv_hmi.core.brand import logo_pixmap
from agv_hmi.ui.i18n import LANGUAGES, T, get_lang, set_lang
from agv_hmi.ui.v5 import theme as TH
from agv_hmi.ui.v5.chrome import language_menu
from agv_hmi.ui.v5.icons import Icon, paint_icon
from agv_hmi.ui.v5.resize import EdgeResizer
from agv_hmi.ui.v5.vehicle import VehicleView
from agv_hmi.ui.v5.widgets import Btn, Label


class _Left(QWidget):
    """Mảng xanh có logo và hình xe đúng cấu hình đang dùng."""

    def __init__(self, name: str):
        super().__init__(); self._logo, self._name = logo_pixmap(True), name
        self._v = VehicleView(show_zone=False)
        try:
            from agv_hmi.core import robot_profile as RP
            self._v.set_model(RP.active_profile(RP.load_store()))
        except Exception:
            pass
        for b in self._v.belts:
            self._v.load[b["id"]] = True
        self._veh = None

    def resizeEvent(self, e):
        self._veh = None; super().resizeEvent(e)

    def paintEvent(self, _e):
        p = QPainter(self); p.setRenderHint(QPainter.RenderHint.Antialiasing); p.setRenderHint(QPainter.RenderHint.SmoothPixmapTransform)
        W, H = self.width(), self.height(); p.fillRect(self.rect(), QColor("#1475BC"))
        lw = min(270, W - 90); lh = lw * self._logo.height() / max(1, self._logo.width()); bx = QRectF((W - lw - 68) / 2, H * .17, lw + 68, lh + 48)
        p.setPen(Qt.PenStyle.NoPen); p.setBrush(QColor("#FFFFFF")); p.drawRoundedRect(bx, 20, 20); p.drawPixmap(QRectF(bx.x() + 34, bx.y() + 24, lw, lh), self._logo, QRectF(self._logo.rect()))
        if self._veh is None:                                                  # vẽ xe một lần, xoay khi dán
            r = self.devicePixelRatioF(); w, h = int(min(430, W * .82)), 230
            self._v.resize(w, h); self._veh = QPixmap(int(w * r), int(h * r)); self._veh.setDevicePixelRatio(r); self._veh.fill(Qt.GlobalColor.transparent)
            self._v.render(self._veh, flags=QWidget.RenderFlag.DrawChildren)
        p.save(); p.translate(QPointF(W / 2, H * .64)); p.rotate(-14); w, h = self._v.width(), self._v.height(); p.drawPixmap(QPointF(-w / 2, -h / 2), self._veh); p.restore()
        p.setPen(QColor("#FFFFFF")); from agv_hmi.ui.v5.widgets import font
        p.setFont(font(16, True)); p.drawText(QRectF(0, H - 56, W, 30), Qt.AlignmentFlag.AlignCenter, self._name); p.end()


class _Who(Btn):
    def __init__(self, icon):
        super().__init__("", icon, h=112); self.setCheckable(True); self.sub = ""; self.setSizePolicy(QSizePolicy.Policy.Expanding, QSizePolicy.Policy.Fixed)

    def sizeHint(self): return QSize(430, 112)

    def paintEvent(self, _e):
        from PyQt6.QtGui import QPen
        from agv_hmi.ui.v5.widgets import font
        p = QPainter(self); p.setRenderHint(QPainter.RenderHint.Antialiasing); on = self.isChecked()
        p.setPen(QPen(TH.c("blue" if on else "shade"), 3 if on else 2)); p.setBrush(TH.c("soft" if on else "hover" if self._hov else "card")); p.drawRoundedRect(QRectF(self.rect()).adjusted(2, 2, -2, -2), 17, 17)
        paint_icon(p, self._icon, 28, 33, 46, TH.c("blue"), 1.7)
        p.setPen(TH.c("ink")); p.setFont(font(23, True)); p.drawText(QRectF(98, 24, self.width() - 110, 34), Qt.AlignmentFlag.AlignVCenter, self.text())
        p.setPen(TH.c("mut")); p.setFont(font(15)); p.drawText(QRectF(98, 58, self.width() - 110, 26), Qt.AlignmentFlag.AlignVCenter, self.sub); p.end()


class Keyboard(QWidget):
    """Bàn phím chữ + số cho máy chỉ có màn cảm ứng."""
    ROWS = ("1234567890", "qwertyuiop", "asdfghjkl", "zxcvbnm._-")

    def __init__(self, target_fn, on_enter):
        super().__init__(); self._t, self._up, self._k = target_fn, False, []
        v = QVBoxLayout(self); v.setContentsMargins(0, 0, 0, 0); v.setSpacing(6)
        for i, r in enumerate(self.ROWS):
            h = QHBoxLayout(); h.setSpacing(6)
            if i == 3:
                self._sh = self._mk("", self._shift); self._sh.set_icon("chevron-up"); self._sh.setCheckable(True); h.addWidget(self._sh)
            for ch in r:
                b = self._mk(ch, lambda _=False, c=ch: self._ins(c)); self._k.append((b, ch)); h.addWidget(b)
            if i == 3:
                b = self._mk("", self._back); b.set_icon("delete"); h.addWidget(b)
            v.addLayout(h)

    def _mk(self, t, fn):
        b = Btn(t, h=44, px=17); b.setSizePolicy(QSizePolicy.Policy.Expanding, QSizePolicy.Policy.Fixed); b.setMinimumWidth(24); b.setFocusPolicy(Qt.FocusPolicy.NoFocus); b.clicked.connect(fn); return b

    def _shift(self, *_):
        self._up = not self._up; self._sh.setChecked(self._up)
        for b, c in self._k:
            b.setText(c.upper() if self._up else c)

    def _ins(self, c): self._t().insert(c.upper() if self._up else c)
    def _back(self, *_): self._t().backspace()


class LoginDialog(QDialog):
    def __init__(self):
        super().__init__(); self.setObjectName("V5Root"); self.setWindowFlags(Qt.WindowType.FramelessWindowHint | Qt.WindowType.Window); self.setWindowTitle("AGV HMI")
        self._level, self._user, self._press = "operator", "operator", None
        self.setMinimumSize(860, 560); sz = prefs.get("ui_window"); self.resize(*(sz if isinstance(sz, (list, tuple)) and len(sz) == 2 else (1280, 800)))
        from agv_hmi.core.speed_config import config_robot_id
        lay = QHBoxLayout(self); lay.setContentsMargins(0, 0, 0, 0); lay.setSpacing(0); self._left = _Left(str(config_robot_id() or "")); lay.addWidget(self._left, 9)
        right = QWidget(); right.setObjectName("V5White"); right.setAttribute(Qt.WidgetAttribute.WA_StyledBackground, True); lay.addWidget(right, 11); rv = QVBoxLayout(right); rv.setContentsMargins(60, 20, 60, 34)
        top = QHBoxLayout(); top.addStretch(1); self._lang = Btn("", "flag:" + get_lang(), "plain", 46, 15); self._lang.clicked.connect(self._open_lang); top.addWidget(self._lang)
        self._min, self._x = Btn("", "minus", "flat", 46), Btn("", "x", "flat", 46); self._min.clicked.connect(self.showMinimized); self._x.clicked.connect(self.reject)
        for b in (self._min, self._x):
            b.setFixedWidth(46); top.addWidget(b)
        rv.addLayout(top); self._st = QStackedWidget(); rv.addWidget(self._st, 1)
        # bước 1
        a = QWidget(); v = QVBoxLayout(a); v.setContentsMargins(0, 0, 0, 0); v.setSpacing(14); v.addStretch(1); self._h1 = Label("", 32, bold=True, wrap=True); v.addWidget(self._h1); v.addSpacing(8)
        self._op, self._eng = _Who("hard-hat"), _Who("wrench"); self._op.clicked.connect(lambda: self._select_role("operator")); self._eng.clicked.connect(lambda: self._select_role("engineer")); v.addWidget(self._op); v.addWidget(self._eng); v.addSpacing(4)
        self._go = Btn("", "", "primary", 76, 25); self._go.setSizePolicy(QSizePolicy.Policy.Expanding, QSizePolicy.Policy.Fixed); self._go.clicked.connect(self._do_login); v.addWidget(self._go); v.addStretch(2); self._st.addWidget(a)
        # bước 2
        b = QWidget(); v = QVBoxLayout(b); v.setContentsMargins(0, 0, 0, 0); v.setSpacing(8); v.addStretch(1); self._h2 = Label("", 28, bold=True); v.addWidget(self._h2); v.addSpacing(4)
        self._lu, self._lp = Label("", 15, "mut"), Label("", 15, "mut"); self._ue, self._pw_edit = QLineEdit(), QLineEdit(); self._pw_edit.setEchoMode(QLineEdit.EchoMode.Password)
        for w in (self._ue, self._pw_edit):
            w.setMinimumHeight(52); TH.raw_css(w, "font-size:20px;")
        v.addWidget(self._lu); v.addWidget(self._ue); v.addWidget(self._lp); h = QHBoxLayout(); h.addWidget(self._pw_edit, 1); self._eye = Btn("", "eye", "plain", 52); self._eye.setFixedWidth(56); self._eye.setCheckable(False); self._eye.clicked.connect(self._peek); h.addWidget(self._eye); v.addLayout(h)
        self._err = Label("", 15, "stop", True, wrap=True); v.addWidget(self._err)
        self._kb = Keyboard(self._target, self._do_login); self._kb.setVisible(bool(prefs.get("ui_login_keyboard"))); v.addWidget(self._kb)
        h = QHBoxLayout(); h.setSpacing(10); self._back, self._kbb, self._in = Btn("", "arrow-right", "plain", 60, 17), Btn("", "keyboard", "plain", 60), Btn("", "", "primary", 60, 21); self._back.set_icon("chevron-left"); self._back.clicked.connect(lambda: self._step(0)); self._kbb.setFixedWidth(64); self._kbb.clicked.connect(self._toggle_kb)
        self._in.setSizePolicy(QSizePolicy.Policy.Expanding, QSizePolicy.Policy.Fixed); self._in.clicked.connect(self._do_login); h.addWidget(self._back); h.addWidget(self._kbb); h.addWidget(self._in, 1); v.addLayout(h); v.addStretch(2); self._st.addWidget(b)
        self._ue.returnPressed.connect(self._pw_edit.setFocus); self._pw_edit.returnPressed.connect(self._do_login); self._last = self._pw_edit
        self._wait = QTimer(self); self._wait.setInterval(500); self._wait.timeout.connect(self._locked)
        self._select_role("operator"); self._retranslate(); self._rs = EdgeResizer(self)
        if prefs.get("ui_fullscreen") or prefs.get("operator_kiosk"):
            self.setWindowState(Qt.WindowState.WindowFullScreen)

    # ------------------------------------------------------------------
    def _target(self): return self._ue if self._ue.hasFocus() else self._pw_edit

    def _toggle_kb(self):
        on = not self._kb.isVisible(); self._kb.setVisible(on); prefs.set("ui_login_keyboard", on)

    def _peek(self):
        hid = self._pw_edit.echoMode() == QLineEdit.EchoMode.Password; self._pw_edit.setEchoMode(QLineEdit.EchoMode.Normal if hid else QLineEdit.EchoMode.Password); self._eye.set_icon("eye-off" if hid else "eye")

    def _select_role(self, role: str):
        self._level = role; self._op.setChecked(role == "operator"); self._eng.setChecked(role != "operator")

    def _step(self, i: int):
        self._st.setCurrentIndex(i); self._err.setText("")
        if i:
            self._ue.setText(self._ue.text() or str(prefs.get("ui_last_user") or "admin")); self._pw_edit.clear(); self._pw_edit.setFocus()

    def _do_login(self):
        if self._st.currentIndex() == 0:
            if self._level == "operator":
                self._user = "operator"; self.accept()
            else:
                self._step(1)
            return
        u = self._ue.text().strip().lower(); lv = ACC.login(u, self._pw_edit.text())
        if lv is None:
            if ACC.wait_s(u) > 0:
                self._wait.start(); self._locked()
            else:
                self._err.setText(T("Tài khoản hoặc mật khẩu chưa đúng"))
            self._pw_edit.selectAll(); self._pw_edit.setFocus(); return
        self._level, self._user = lv, u; prefs.set("ui_last_user", u); self.accept()

    def _locked(self):
        s = ACC.wait_s(self._ue.text()); self._in.setEnabled(s <= 0); self._err.setText(T("Sai nhiều lần. Thử lại sau {} giây", int(s) + 1) if s > 0 else "")
        if s <= 0:
            self._wait.stop()

    def result_role(self) -> str: return ACC.ui_role(self._level)
    def result_level(self) -> str: return self._level
    def result_user(self) -> str: return self._user

    # ------------------------------------------------------------------
    def _open_lang(self):
        m = language_menu(self, self._select_lang); m.exec(self._lang.mapToGlobal(self._lang.rect().bottomLeft()))

    def _select_lang(self, code: str):
        if set_lang(code):
            TH.reapply(); self._retranslate()

    def _retranslate(self):
        self._lang.set_icon("flag:" + get_lang()); self._lang.setText(next(l["label"] for l in LANGUAGES if l["code"] == get_lang())); self._h1.setText(T("Ai đang dùng xe?")); self._op.setText(T("Vận hành")); self._op.sub = T("Chạy xe, giao hàng"); self._eng.setText(T("Kỹ sư")); self._eng.sub = T("Bản đồ, lộ trình, cài đặt")
        self._go.setText(T("Vào")); self._in.setText(T("Vào")); self._back.setText(T("Quay lại")); self._h2.setText(T("Đăng nhập")); self._lu.setText(T("Tài khoản")); self._lp.setText(T("Mật khẩu")); self._err.setText(""); self._op.update(); self._eng.update()

    def mousePressEvent(self, e):
        self._press = e.globalPosition().toPoint() if e.button() == Qt.MouseButton.LeftButton else None

    def mouseMoveEvent(self, e):
        if self._press is not None and (e.globalPosition().toPoint() - self._press).manhattanLength() > 6 and not self.isFullScreen():
            self._press = None; h = self.windowHandle()
            if h:
                h.startSystemMove()

    def mouseReleaseEvent(self, _e): self._press = None


_ = Icon
