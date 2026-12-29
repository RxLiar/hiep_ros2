"""Trang Cài đặt 5.0, bố cục như Windows 11: danh mục và ô tìm bên trái, các thẻ thiết lập bên phải, trang con có nút quay lại.

Các khối cũ còn dùng được (gia tốc theo loại hàng, tự về sạc, vùng an toàn, càng nâng, fleet) được đặt vào trang con, không viết lại logic.
"""
from __future__ import annotations

import json
import os
import socket
import subprocess
import threading
import time

from PyQt6.QtCore import QSize, QEvent, QRectF, Qt, QTimer, QUrl, pyqtSignal
from PyQt6.QtGui import QDesktopServices, QPainter
from PyQt6.QtWidgets import (QAbstractButton, QComboBox, QFileDialog, QFrame, QGridLayout, QHBoxLayout, QInputDialog, QLineEdit, QMessageBox, QPlainTextEdit,
                             QScrollArea, QSizePolicy, QStackedWidget, QVBoxLayout, QWidget)

from agv_hmi.core import accounts as ACC
from agv_hmi.core import acs_proc as AP
from agv_hmi.core import backup, net_cfg, net_test, prefs
from agv_hmi.core import charge_cfg as CC
from agv_hmi.core import nav_groups as NG
from agv_hmi.core import mes_feed as MF
from agv_hmi.core import nav_params as NV
from agv_hmi.core import node_params as NP
from agv_hmi.core import robot_model as RM
from agv_hmi.core import robot_profile as RP
from agv_hmi.core import speed_config as SC
from agv_hmi.ui import theme_manager as TM
from agv_hmi.ui.accel_settings import AccelSettingsBox
from agv_hmi.ui.charge_settings import ChargeSettingsBox
from agv_hmi.ui.collapsible import CollapsiblePanel
from agv_hmi.ui.i18n import LANGUAGES, T, get_lang, set_lang, tr
from agv_hmi.ui.speed_control import SpeedController
from agv_hmi.ui.v5 import theme as TH
from agv_hmi.ui.v5.flags import flag_icon
from agv_hmi.ui.v5.icons import Icon, paint_icon
from agv_hmi.ui.v5.vehicle import VehicleView
from agv_hmi.ui.v5.widgets import set_enabled_tree, Btn, Card, Expander, Field, Label, Row, Seg, Select, Stepper, Switch, Tag, font
from agv_hmi.version import APP_VERSION

SECTIONS = ("sys", "net", "ctl", "task", "safe", "bat", "acc", "about", "adv")
ICONS = dict(sys="monitor", net="network", ctl="gauge", task="list-checks", safe="shield-check", bat="battery-charging", acc="user-round-cog", about="info", adv="terminal")
OPERATOR = {"sys", "ctl", "about"}


def sec_title(k: str) -> str:
    return {"sys": T("Hệ thống"), "net": T("Mạng & kết nối"), "ctl": T("Điều khiển & di chuyển"), "task": T("Nhiệm vụ"), "safe": T("An toàn"), "bat": T("Pin & sạc"),
            "acc": T("Tài khoản"), "about": T("Bảo trì & thông tin"), "adv": T("Nâng cao")}[k]


# ------------------------------------------------------------------ khung
class _NavItem(QAbstractButton):
    def __init__(self, icon):
        super().__init__()
        self._i, self._on, self._h, self._c = icon, False, False, False
        self.setFixedHeight(50); self.setCursor(Qt.CursorShape.PointingHandCursor); self.setProperty("v5paint", True)

    def set_on(self, on):
        if on != self._on:
            self._on = on; self.update()

    def set_compact(self, on: bool):
        self._c = on; self.setFixedHeight(44 if on else 50); self.update()

    def enterEvent(self, _e): self._h = True; self.update()
    def leaveEvent(self, _e): self._h = False; self.update()

    def paintEvent(self, _e):
        p = QPainter(self); p.setRenderHint(QPainter.RenderHint.Antialiasing)
        if self._on or self._h:
            p.setPen(Qt.PenStyle.NoPen); p.setBrush(TH.c("card", 1.0 if self._on else .55)); p.drawRoundedRect(QRectF(self.rect()), 9, 9)
        if self._on:
            p.setPen(Qt.PenStyle.NoPen); p.setBrush(TH.c("blue")); p.drawRoundedRect(QRectF(0, 14, 4, 22), 2, 2)
        if self._c:
            paint_icon(p, self._i, (self.width() - 24) / 2, 10, 24, TH.c("blue")); p.end(); return
        paint_icon(p, self._i, 14, 13, 24, TH.c("blue"))
        p.setPen(TH.c("ink")); p.setFont(font(16, self._on)); r = QRectF(52, 0, self.width() - 58, 50)
        p.drawText(r, Qt.AlignmentFlag.AlignVCenter, p.fontMetrics().elidedText(self.text(), Qt.TextElideMode.ElideRight, int(r.width()))); p.end()


class Page(QWidget):
    """Một trang thiết lập: tiêu đề (kèm nút quay lại nếu là trang con) + nội dung cuộn."""
    back = pyqtSignal()

    def __init__(self, title_fn, parent_fn=None, scroll: bool = True):
        super().__init__()
        self._title_fn, self._parent_fn = title_fn, parent_fn
        v = QVBoxLayout(self); v.setContentsMargins(14, 16, 24, 0); v.setSpacing(12)
        h = QHBoxLayout(); h.setSpacing(8)
        self._back = Btn("", "chevron-left", "flat", 44); self._back.setFixedWidth(44); self._back.setVisible(parent_fn is not None); self._back.clicked.connect(self.back); h.addWidget(self._back)
        self._t = Label("", 26, bold=True); h.addWidget(self._t); h.addStretch(1); self.head = h; v.addLayout(h)
        self._w = QWidget(); self.lay = QVBoxLayout(self._w); self.lay.setSpacing(6)
        if scroll:
            sc = QScrollArea(); sc.setWidgetResizable(True); sc.setHorizontalScrollBarPolicy(Qt.ScrollBarPolicy.ScrollBarAlwaysOff); sc.setWidget(self._w); self.scroll = sc
            self.lay.setContentsMargins(0, 0, 8, 20); v.addWidget(sc, 1)
        else:
            self.scroll = None; self.lay.setContentsMargins(0, 0, 0, 14); v.addWidget(self._w, 1)
        self.fill = lambda: None                       # nạp lại giá trị khi mở trang
        self.retitle()

    def retitle(self): self._t.setText(self._title_fn())

    def add(self, w: QWidget):
        self.lay.addWidget(w); return w

    def section(self, text: str):
        l = Label(text, 15, "ink", True); l.setContentsMargins(2, 12, 0, 2); self.lay.addWidget(l); return l

    def end(self): self.lay.addStretch(1)


class _Apply(QFrame):
    """Thanh "Chưa lưu" + nút Lưu / Bỏ cho các trang nhiều ô."""
    save = pyqtSignal(); revert = pyqtSignal()

    def __init__(self):
        super().__init__(); self.setObjectName("V5Card")
        h = QHBoxLayout(self); h.setContentsMargins(18, 10, 12, 10)
        self.msg = Label("", 15, "mut", wrap=True); h.addWidget(self.msg, 1)
        self.r, self.s = Btn(T("Bỏ thay đổi"), "undo-2", "plain", 46), Btn(T("Lưu và áp dụng"), "check", "primary", 46)
        h.addWidget(self.r); h.addWidget(self.s); self.r.clicked.connect(self.revert); self.s.clicked.connect(self.save); self.dirty(False)

    def dirty(self, on: bool, text: str = "", tok: str = ""):
        self.r.setEnabled(on); self.s.setEnabled(on)
        self.msg.setText(text or (T("Có thay đổi chưa lưu") if on else "")); self.msg.set_token(tok or ("warnink" if on else "mut"))


# ------------------------------------------------------------------ gửi tham số cho node
class NodeCtl:
    """Lưu + gửi tham số cho node đang chạy; node vừa chạy lại (Nav2) thì gửi lại các giá trị đã đổi."""

    def __init__(self, notify):
        self.ros, self.notify, self._seen = None, notify, {}

    def attach(self, ros):
        self.ros = ros
        if ros is not None and hasattr(ros, "param_result_signal"):
            ros.param_result_signal.connect(self._result)

    def ready(self, node: str) -> bool:
        return bool(self.ros is not None and hasattr(self.ros, "node_params_ready") and self.ros.node_params_ready("/" + NV.ros_node(node)))

    def set(self, node: str, values: dict):
        ok = NP.save(node, values)
        nav = node in NV.SPEC or node == NP.CTRL
        if self.ready(node):
            self.send(node, ok)
            if nav:
                if any(k in NV.RELAUNCH for k in ok):
                    self.notify(T("Đã lưu, có tác dụng từ lần mở Nav2 sau"), "ok")
            elif any(k in NP.RELAUNCH for k in ok):
                self.notify(T("Đã lưu, có tác dụng sau khi khởi động lại phần mềm xe"), "ok")
        else:
            self.notify(T("Đã lưu, áp dụng khi mở Nav2") if nav else T("Đã lưu, áp dụng khi phần mềm xe chạy"), "ok")
        return ok

    def send(self, node: str, values: dict, quiet: bool = False):
        """5.3: nhóm nav_costmap gửi cho cả hai costmap; thông số Nav2 chỉ đọc lúc khởi động thì không gửi.
        quiet (và costmap thứ hai): chỉ báo khi xe từ chối, để một lần bấm không ra nhiều thông báo."""
        if node in NV.SPEC or node == NP.CTRL:
            for i, (n, params) in enumerate(NV.targets(node, values)):
                self.ros.set_node_parameters("/" + n, params, tag="v5q" if quiet or i else "v5")
        else:
            self.ros.set_node_parameters("/" + node, list(values.items()), tag="v5q" if quiet else "v5")

    def tick(self):
        for node in (NP.CTRL, *NV.SPEC):                       # Nav2 mở bằng lệnh ngoài HMI: gửi lại giá trị đã chỉnh
            now = self.ready(node)
            if now and not self._seen.get(node):
                o = NP.overrides(node)
                if o:
                    self.send(node, o, quiet=True)
            self._seen[node] = now

    def _result(self, payload: str):
        try:
            d = json.loads(payload)
        except ValueError:
            return
        if d.get("tag") == "v5" or (d.get("tag") == "v5q" and not d.get("ok")):
            self.notify(T("Đã áp dụng") if d.get("ok") else T("Xe không nhận: {}", d.get("reason") or "?"), "ok" if d.get("ok") else "error")


# ------------------------------------------------------------------ hub
class SettingsPage(QWidget):
    language_changed = pyqtSignal(str); touch_mode_changed = pyqtSignal(bool); fullscreen_changed = pyqtSignal(bool)
    open_page = pyqtSignal(int); mes_changed = pyqtSignal(dict); toast = pyqtSignal(str, str); charge_now = pyqtSignal()
    _link_done = pyqtSignal(bool, str); _ip_done = pyqtSignal(str, object)       # 5.5.3
    gamepad_changed = pyqtSignal(dict)                        # 5.2
    jobs_toggled = pyqtSignal(bool)                          # 5.5.6
    acs_wanted = pyqtSignal()                                 # 5.5.3
    busy_fn = staticmethod(lambda: False)                     # 5.5.3: xe đang chạy nhiệm vụ?

    def __init__(self, role: str = "operator", theme_mgr=None, level: str | None = None, embeds: dict | None = None):
        super().__init__()
        self._role, self._level, self._tm, self._emb = role, level or role, theme_mgr, embeds or {}
        self.node = NodeCtl(lambda t, k: self.toast.emit(t, k))
        self.accel_box, self.charge_box = AccelSettingsBox(role), ChargeSettingsBox(role)
        self._live: dict = {}
        lay = QHBoxLayout(self); lay.setContentsMargins(0, 0, 0, 0); lay.setSpacing(0)
        side = QWidget(); self._side = side; self._side_panel = CollapsiblePanel(side, 286, "left", "settings.side", foldable=False)      # 5.4.2: kéo được
        self._side_panel.DRAG_MIN = 220
        sv = QVBoxLayout(side); sv.setContentsMargins(16, 18, 10, 14); sv.setSpacing(3)
        self._search = QLineEdit(); self._search.setMinimumHeight(44); self._search.setClearButtonEnabled(True); self._search.textChanged.connect(self._on_search); self._search.installEventFilter(self)
        sv.addWidget(self._search); sv.addSpacing(8)
        self._hits = QWidget(); self._hv = QVBoxLayout(self._hits); self._hv.setContentsMargins(0, 0, 0, 0); self._hv.setSpacing(4); self._hits.hide(); sv.addWidget(self._hits)
        self._items: dict[str, _NavItem] = {}
        self.sections = [k for k in SECTIONS if (role == "engineer" or k in OPERATOR) and (k != "adv" or self._level == "expert")]
        for k in self.sections:
            b = _NavItem(ICONS[k]); b.clicked.connect(lambda _=False, s=k: self.open(s)); self._items[k] = b; sv.addWidget(b)
        sv.addStretch(1); lay.addWidget(self._side_panel)
        self._stack = QStackedWidget(); lay.addWidget(self._stack, 1)
        self._pages: dict[str, Page] = {}; self._parent: dict[str, str] = {}; self._cur = ""
        self._link_done.connect(self._on_link_done)
        self._build(); self.retranslate(); self.open(self.sections[0])
        self._tick_t = QTimer(self); self._tick_t.setInterval(1500); self._tick_t.timeout.connect(self._tick); self._tick_t.start()

    # điều hướng ------------------------------------------------------------------
    def _page(self, key: str, title_fn, parent: str | None = None, scroll=True) -> Page:
        p = Page(title_fn, (lambda: 0) if parent else None, scroll); p.back.connect(lambda: self.open(parent))
        self._pages[key] = p; self._parent[key] = parent or key; self._stack.addWidget(p); return p

    def open(self, key: str):
        if key not in self._pages:
            key = self.sections[0]
        self._cur = key; p = self._pages[key]; p.fill()
        self._stack.setCurrentWidget(p)
        for k, b in self._items.items():
            b.set_on(k == self._root_of(key))

    def resizeEvent(self, e):
        super().resizeEvent(e)
        small = self.width() < 1040                             # cửa sổ hẹp: mục bên trái chỉ còn biểu tượng
        if small != getattr(self, "_small", False):
            self._small = small
            self._side_panel._handle.setVisible(not small); self._side_panel._show_width(76 if small else self._side_panel.expanded_width()); self._search.setVisible(not small)
            if small and self._search.text():
                self._search.clear()
            for k, b in self._items.items():
                b.set_compact(small)

    def _root_of(self, k):
        while self._parent.get(k, k) != k:
            k = self._parent[k]
        return k

    def current(self) -> str: return self._cur

    # tìm ----------------------------------------------------------------------------
    def _on_search(self, q: str):
        q = q.strip().lower()
        while self._hv.count():
            w = self._hv.takeAt(0).widget()
            if w:
                w.setParent(None); w.deleteLater()
        for b in self._items.values():
            b.setVisible(not q)
        self._hits.setVisible(bool(q))
        if not q:
            return
        n = 0
        for key, page in self._pages.items():
            for r in page.findChildren(Row):
                if q in f"{r.t_lbl.text()} {r.d_lbl.text()}".lower() and n < 9:
                    b = Btn(r.t_lbl.text(), "", "plain", 44, 15); b.setSizePolicy(QSizePolicy.Policy.Ignored, QSizePolicy.Policy.Fixed)
                    b.clicked.connect(lambda _=False, k=key, w=r: self._goto(k, w)); self._hv.addWidget(b); n += 1
        if not n:
            self._hv.addWidget(Label(T("Không có thiết lập nào khớp"), 15, "mut", wrap=True))

    def _goto(self, key: str, row: Row):
        self.open(key)
        e = row.parentWidget()
        while e is not None and not isinstance(e, Expander):
            e = e.parentWidget()
        if e is not None and row is not e.head:
            e.set_open(True)
        p = self._pages[key]
        if p.scroll:
            QTimer.singleShot(30, lambda: p.scroll.ensureWidgetVisible(row, 0, 120))
        row._hov = True; row.update(); QTimer.singleShot(1600, lambda: (setattr(row, "_hov", False), row.update()))

    # dựng ------------------------------------------------------------------------------
    def _build(self):
        for k in self.sections:
            getattr(self, f"_b_{k}")()

    @staticmethod
    def _pref_switch(key: str, extra=None) -> Switch:
        s = Switch(bool(prefs.get(key))); s.toggled.connect(lambda on: prefs.set(key, bool(on)))
        if extra:
            s.toggled.connect(extra)
        return s

    def _b_sys(self):
        p = self._page("sys", lambda: sec_title("sys")); eng = self._role == "engineer"
        self._lang = Select([(l["label"], l["code"]) for l in LANGUAGES], get_lang()); self._lang.setIconSize(QSize(33, 22)); [self._lang.setItemIcon(i, flag_icon(l["code"], 20)) for i, l in enumerate(LANGUAGES)]; self._lang.activated.connect(lambda _i: self._pick_lang(self._lang.value()))
        p.add(Card(Row("globe", T("Ngôn ngữ"), control=self._lang)))
        self._theme = Seg([(T("Sáng"), TM.THEME_LIGHT), (T("Tối"), TM.THEME_DARK), (T("Theo máy"), TM.THEME_SYSTEM)], self._tm.current_pref() if self._tm else TM.get_theme_pref())
        self._theme.changed.connect(lambda v: self._tm.set_pref(v) if self._tm else TM.set_theme_pref(v))
        self._size = Seg([(T("Vừa"), "normal"), (T("Lớn"), "large"), (T("Rất lớn"), "xl")], prefs.get("ui_text_size")); self._size.changed.connect(self._pick_size)
        p.add(Card(Row("palette", T("Giao diện"), control=self._theme), Row("a-large-small", T("Cỡ chữ"), control=self._size)))
        self._touch = self._pref_switch("operator_kiosk", self.touch_mode_changed.emit)
        c = Card(Row("hand", T("Dùng găng tay"), T("Nút to hơn, dễ chạm"), self._touch), Row("volume-2", T("Âm báo"), T("Khi có lỗi mới"), self._pref_switch("sound_enabled")))
        if eng:
            c.add(Row("phone-call", T("Còi khi gọi kỹ thuật"), T("Kêu trên xe, ngoài tin báo gửi ACS"), self._pref_switch("call_horn")))
        p.add(c)
        if eng:
            e = p.add(Expander("lightbulb", T("Đèn tháp theo trạng thái xe"), T("Chọn đèn sáng cho từng trạng thái")))
            e.add(Row("", T("Bật đèn tháp"), control=self._pref_switch("tower_enabled"), sub=True))
            for st, name in (("idle", T("Đang rảnh")), ("running", T("Đang chạy")), ("paused", T("Tạm dừng")), ("error", T("Có lỗi"))):
                e.add(Row("", name, control=_Lamps(f"tower_mask_{st}"), sub=True))
        auto = Switch(os.path.exists(self._auto_file())); auto.toggled.connect(self._set_autostart); self._auto = auto
        self._full = Switch(bool(prefs.get("ui_fullscreen"))); self._full.toggled.connect(self.fullscreen_changed)
        c = Card()
        if eng:
            c.add(Row("power", T("Tự mở app khi bật máy"), "", auto))
        c.add(Row("fullscreen", T("Toàn màn hình"), "", self._full)); c.add(Row("sparkles", T("Hiệu ứng chuyển động"), T("Tắt nếu máy chậm"), self._pref_switch("ui_animations")))
        p.add(c); p.end()

    def set_fullscreen(self, on: bool):
        self._full.blockSignals(True); self._full.setChecked(on); self._full._step(1.0 if on else 0.0); self._full.blockSignals(False)

    def _pick_lang(self, code):
        if code != get_lang() and set_lang(code):
            self.language_changed.emit(code)

    def _pick_size(self, v):
        prefs.set("ui_text_size", v); TH.reapply()

    @staticmethod
    def _auto_file():
        from agv_hmi.install_app import paths
        return paths(os.path.expanduser("~"))["auto"]

    def _set_autostart(self, on: bool):
        import shutil
        from agv_hmi.install_app import paths
        ps = paths(os.path.expanduser("~"))
        if not on:
            if os.path.exists(ps["auto"]):
                os.remove(ps["auto"])
            return
        if not os.path.exists(ps["menu"]):
            self.toast.emit(T("Chưa cài icon ứng dụng. Chạy: ros2 run agv_hmi install_app"), "warn"); self._auto.setChecked(False); return
        os.makedirs(os.path.dirname(ps["auto"]), exist_ok=True); shutil.copyfile(ps["menu"], ps["auto"])

    # mạng -------------------------------------------------------------------------------------
    def _b_net(self):
        p = self._page("net", lambda: sec_title("net"))
        e = p.add(Expander("bot", T("Xe này"), T("Mã xe, địa chỉ mạng, ROS domain"))); self._e_robot = e
        self._rid = Field("", 230, "AGV001"); self._cid = Field("", 230, "TBD_AMR_01_RSA")
        e.add(Row("", T("Mã xe"), T("Dùng với Fleet và nhật ký"), self._rid, sub=True)); e.add(Row("", T("Tên cấu hình"), T("File trong agv_config, cũng là mã xe trên ACS"), self._cid, sub=True))
        r = e.add(Row("", T("Địa chỉ IP"), sub=True)); self._r_ip = r
        r = e.add(Row("", "ROS_DOMAIN_ID", sub=True)); r.set_value(os.environ.get("ROS_DOMAIN_ID", "0"))
        e.add(self._btns((T("Lưu"), "save", "primary", self._save_robot)))
        self._b_ip(p)                                                                                                       # 5.5.3
        # ACS
        e = p.add(Expander("server", "ACS", T("Điều phối và giao việc"))); self._e_acs = e
        self._a = {"broker_host": Field("", 220), "broker_port": Stepper(8883, 1, 65535, 1, 0), "use_tls": Switch(True), "ca_cert": Field("", 330), "username": Field("", 220), "password": Field("", 220)}
        self._a["password"].setEchoMode(QLineEdit.EchoMode.Password)
        self._acs_quiet = self._acs_tested = False; self._acs_on = Switch(False); self._acs_on.toggled.connect(self._acs_toggled)
        e.add(Row("", T("Nối tới ACS"), T("HMI tự mở chương trình nối. Tắt nếu xe này không dùng ACS"), self._acs_on, sub=True))            # 5.5.3
        self._jobs_on = Switch(False); self._jobs_on.toggled.connect(lambda on: self._acs_quiet or self.jobs_toggled.emit(bool(on)))      # 5.5.6
        e.add(Row("", T("Nhận việc từ ACS"), T("HMI tự mở phần mềm nhận và chạy việc, không phải gõ lệnh. Người ở xe luôn lấy lại quyền được"), self._jobs_on, sub=True))
        self._jobs_msg = Label("", 15, "mut", wrap=True); self._jobs_msg.setContentsMargins(58, 0, 16, 10); e.add(self._jobs_msg)
        for k, t, d in (("broker_host", T("Địa chỉ IP"), ""), ("broker_port", T("Cổng"), T("8883 có mã hoá, 1883 không mã hoá. Không dùng 8443, đó là cổng màn hình ACS")), ("use_tls", T("Mã hoá TLS"), ""), ("ca_cert", T("File chứng chỉ"), ""),
                        ("username", T("Tài khoản MQTT"), T("Để trống nếu không dùng")), ("password", T("Mật khẩu MQTT"), "")):
            e.add(Row("", t, d, self._a[k], sub=True))
        self._acs_msg = Label("", 15, "mut", wrap=True)
        e.add(self._btns((T("Kiểm tra"), "activity", "plain", self._test_acs), (T("Lưu"), "save", "primary", self._save_acs), msg=self._acs_msg))
        e = p.add(Expander("bell", T("Lệnh từ ACS"), T("Hỏi người ở xe trước khi đổi quyền, đổi chế độ"))); self._e_cmd = e        # 5.5.4
        self._consent = Select([(T("Hỏi người ở xe"), "ask"), (T("Tự đồng ý"), "auto")], NP.get(NP.MQTT, "command_consent")); self._consent.activated.connect(lambda _i: self._param_set(NP.MQTT, "command_consent", self._consent.value()))
        e.add(Row("", T("Khi ACS đổi quyền hoặc chế độ"), T("Hỏi mà không ai trả lời trong 60 giây thì xe giữ nguyên. Lệnh dừng khẩn không bao giờ hỏi"), self._consent, sub=True))
        self._cmd_list = Label("", 15, "mut", wrap=True); self._cmd_list.setContentsMargins(58, 6, 16, 14); e.add(self._cmd_list)
        # MES
        e = p.add(Expander("factory", "MES", T("Nhận lệnh qua ACS. Có thể đọc thẳng trạng thái xe"))); self._e_mes = e
        self._m = {"enabled": Switch(False), "port": Stepper(8088, 1024, 65535, 1, 0), "allow_ip": Field("", 250, "192.168.1.0/24"), "api_key": Field("", 250), "plant": Field("", 180), "line": Field("", 180)}
        for k, t, d in (("enabled", T("Cho MES đọc trạng thái xe"), T("Chỉ đọc, MES không ra lệnh qua đường này")), ("port", T("Cổng trên xe"), ""), ("allow_ip", T("IP của MES hoặc gateway"), T("Để trống là mọi máy trong mạng đều đọc được")),
                        ("api_key", T("Khoá truy cập"), T("MES gửi kèm trong X-Api-Key")), ("plant", T("Mã nhà máy"), ""), ("line", T("Mã chuyền"), "")):
            e.add(Row("", t, d, self._m[k], sub=True))
        self._mes_msg = Label("", 14, "mut", wrap=True); self._mes_msg.setTextInteractionFlags(Qt.TextInteractionFlag.TextSelectableByMouse)
        e.add(self._btns((T("Lưu"), "save", "primary", self._save_mes), msg=self._mes_msg))
        if "fleet" in self._emb:
            self._r_fleet = Row("truck", "Fleet", T("Nhiều xe thấy nhau, không qua ACS"), go=True); self._r_fleet.clicked.connect(lambda: self.open("net.fleet")); p.add(Card(self._r_fleet))
            sp = self._page("net.fleet", lambda: "Fleet", "net"); sp.add(self._emb["fleet"]); sp.end()
        self._r_dev = Row("cable", T("Thiết bị trên xe"), T("PLC, driver động cơ, pin, lidar"), go=True); self._r_dev.clicked.connect(lambda: self.open("net.dev")); p.add(Card(self._r_dev)); p.end()
        p.fill = self._fill_net
        d = self._page("net.dev", lambda: T("Thiết bị trên xe"), "net")
        self._dev = {k: Row(ic, n, "") for k, ic, n in (("plc", "cpu", "PLC"), ("drv", "disc-3", T("Driver động cơ KEYA")), ("bat", "battery-medium", T("Pin Tabos")), ("lidar", "scan-line", "Lidar"), ("nav", "navigation", "Nav2"))}
        d.add(Card(*self._dev.values()))
        io = Row("activity", T("Xem đầu vào / đầu ra PLC"), T("Từng đầu nối X, Y, thử đầu ra"), go=True); io.clicked.connect(lambda: self.open_page.emit(-1)); d.add(Card(io)); d.end(); d.fill = self._fill_dev

    @staticmethod
    def _btns(*items, msg: Label | None = None) -> QWidget:
        w = QWidget(); h = QHBoxLayout(w); h.setContentsMargins(58, 6, 16, 14); h.setSpacing(10)
        h.addWidget(msg, 1) if msg is not None else h.addStretch(1)
        for t, ic, kind, fn in items:
            b = Btn(t, ic, kind, 46); b.clicked.connect(lambda _=False, f=fn: f()); h.addWidget(b)
        return w

    def _fill_net(self):
        c = _cfg(); self._rid.setText(str(c.get("robot_id") or os.environ.get("AGV_ROBOT_ID") or "")); self._cid.setText(str(SC.config_robot_id() or ""))
        self._e_robot.head.set_value(self._cid.text() or self._rid.text()); self._r_ip.set_value(", ".join(_ips()) or T("Không có mạng"))
        o = {k: NP.get(NP.MQTT, k) for k in self._a}
        self._show_acs_on(AP.enabled()); self._acs_tested = False; self.show_jobs_on()
        for k, w in self._a.items():
            w.setChecked(bool(o[k])) if isinstance(w, Switch) else w.setValue(o[k]) if isinstance(w, Stepper) else w.setText(str(o[k]))
        m = MF.normalize(prefs.get("mes"))
        for k, w in self._m.items():
            w.setChecked(m[k]) if isinstance(w, Switch) else w.setValue(m[k]) if isinstance(w, Stepper) else w.setText(m[k])
        self._show_mes(); self._tick(); self._fill_ip()

    # địa chỉ mạng của xe (5.5.3) ---------------------------------------------------------------------
    IP_KEEP_S = 30

    def _b_ip(self, p):
        e = p.add(Expander("wifi", T("Mạng của xe"), T("Đặt địa chỉ IP nhà máy cấp"))); self._e_ip = e
        self._ip_dev = Select(); self._ip_dev.setMinimumWidth(250); self._ip_dev.currentIndexChanged.connect(lambda _i: self._load_ip())
        self._ip_auto = Switch(True); self._ip_auto.toggled.connect(lambda on: [w.setEnabled(not on) for w in self._ip_f.values()])
        self._ip_f = {"ip": Field("", 220, "192.168.1.51"), "prefix": Stepper(24, 8, 30, 1, 0), "gateway": Field("", 220, "192.168.1.1"), "dns": Field("", 220)}
        e.add(Row("", T("Cổng mạng"), "", self._ip_dev, sub=True)); e.add(Row("", T("Tự nhận địa chỉ"), T("DHCP. Tắt để nhập địa chỉ được cấp"), self._ip_auto, sub=True))
        for k, t, d in (("ip", T("Địa chỉ IP"), ""), ("prefix", T("Độ dài mặt nạ mạng"), T("24 là 255.255.255.0, 16 là 255.255.0.0")), ("gateway", "Gateway", T("Để trống nếu không được cấp")), ("dns", "DNS", T("Để trống nếu không được cấp"))):
            e.add(Row("", t, d, self._ip_f[k], sub=True))
        self._ip_msg = Label("", 15, "mut", wrap=True); self._ip_old = None; self._ip_left = 0
        self._ip_save = Btn(T("Đổi địa chỉ"), "save", "primary", 46); self._ip_keep = Btn(T("Giữ lại"), "check", "primary", 46); self._ip_undo = Btn(T("Quay lại cũ"), "undo-2", "plain", 46)
        w = QWidget(); h = QHBoxLayout(w); h.setContentsMargins(58, 6, 16, 14); h.setSpacing(10); h.addWidget(self._ip_msg, 1)
        for b, f in ((self._ip_undo, lambda: self._ip_back()), (self._ip_keep, self._ip_ok), (self._ip_save, self._save_ip)):
            b.clicked.connect(lambda _=False, f=f: f()); h.addWidget(b)
        e.add(w); self._ip_keep.hide(); self._ip_undo.hide()
        self._ip_timer = QTimer(self); self._ip_timer.setInterval(1000); self._ip_timer.timeout.connect(self._ip_tick); self._ip_done.connect(self._on_ip_done)

    def _bg_ip(self, what, fn):
        def go():
            try:
                self._ip_done.emit(what, fn())
            except Exception as exc:                          # NetError có câu rõ; lỗi lạ cũng phải hiện, không để nút treo
                self._ip_done.emit("err", str(exc))
        threading.Thread(target=go, daemon=True).start()

    def _fill_ip(self):
        if self._ip_old is None:
            self._bg_ip("cards", net_cfg.cards)

    def _load_ip(self):
        dev = self._ip_dev.value()
        if dev and self._ip_old is None:
            self._bg_ip("read", lambda: (dev, net_cfg.read(dev)))

    def _ip_values(self) -> dict:
        return {"auto": self._ip_auto.isChecked(), **{k: (w.value() if isinstance(w, Stepper) else w.text()) for k, w in self._ip_f.items()}}

    def _ip_say(self, text, tok="mut"):
        self._ip_msg.set_token(tok); self._ip_msg.setText(text)

    def _save_ip(self):
        dev = self._ip_dev.value()
        if not dev:
            return
        if self.busy_fn():
            self.toast.emit(T("Xe đang chạy nhiệm vụ. Dừng xong rồi hãy đổi địa chỉ."), "warn"); return
        try:
            c = net_cfg.check(self._ip_values())
        except net_cfg.NetError as exc:
            self._ip_say(str(exc), "stop"); return
        what = T("Tự nhận địa chỉ") if c["auto"] else f"{c['ip']}/{c['prefix']}"
        if QMessageBox.question(self, T("Mạng của xe"), T("Đổi {} sang {}? Mạng ngắt vài giây. Sau {} giây không bấm Giữ lại thì tự quay về địa chỉ cũ.", dev, what, self.IP_KEEP_S)) != QMessageBox.StandardButton.Yes:
            return
        self._ip_save.setEnabled(False); self._ip_say(T("Đang đổi địa chỉ…")); self._ip_new = (dev, c); self._bg_ip("applied", lambda: net_cfg.apply(dev, c))

    def _on_ip_done(self, what: str, d):
        if what == "cards":
            cur = self._ip_dev.value(); self._ip_dev.blockSignals(True); self._ip_dev.clear()
            for c in d:
                self._ip_dev.addItem(f"{T('Mạng dây') if c['kind'] == 'ethernet' else 'Wi-Fi'} {c['dev']}" + ("" if c["plugged"] else f" ({T('chưa cắm')})"), c["dev"])
            self._ip_dev.set_value(cur) if cur else None
            self._ip_dev.blockSignals(False); self._e_ip.head.set_value(", ".join(c["ip"].split("/")[0] for c in d if c["ip"]) or T("Không có mạng")); self._ip_save.setEnabled(bool(d)); self._load_ip()
        elif what == "read" and d[0] == self._ip_dev.value():
            for k, w in self._ip_f.items():
                w.setValue(d[1][k]) if isinstance(w, Stepper) else w.setText(d[1][k])
            self._ip_auto.setChecked(d[1]["auto"]); [w.setEnabled(not d[1]["auto"]) for w in self._ip_f.values()]
        elif what == "applied":
            self._ip_old = d; self._ip_left = self.IP_KEEP_S; self._ip_save.hide(); self._ip_keep.show(); self._ip_undo.show(); self._ip_timer.start(); self._ip_tick()
        elif what == "back":
            self._ip_reset(T("Đã quay về địa chỉ cũ"))
        elif what == "err":
            self._ip_reset(str(d), "stop")

    def _ip_tick(self):
        if self._ip_old is None:
            self._ip_timer.stop(); return
        host = str(NP.get(NP.MQTT, "broker_host")); far = AP.enabled() and net_cfg.same_net(self._ip_new[1], host) is False and not self._ip_new[1]["gateway"]
        self._ip_say(T("Đã đổi. Tự quay về địa chỉ cũ sau {} giây.", self._ip_left) + ((" " + T("ACS ({}) khác lớp mạng, cần có Gateway mới tới được.", host)) if far else ""), "warnink")
        self._ip_left -= 1
        if self._ip_left < 0:
            self._ip_back()

    def _ip_ok(self):
        self._ip_reset(T("Đã giữ địa chỉ mới"), "ok")

    def _ip_back(self):
        if self._ip_old is None:
            return
        dev, old = self._ip_new[0], self._ip_old; self._ip_timer.stop(); self._ip_keep.hide(); self._ip_undo.hide(); self._ip_say(T("Đang quay về địa chỉ cũ…"))
        self._bg_ip("back", lambda: net_cfg.apply(dev, old))

    def _ip_reset(self, text, tok="mut"):
        self._ip_timer.stop(); self._ip_old = None; self._ip_keep.hide(); self._ip_undo.hide(); self._ip_save.show(); self._ip_save.setEnabled(True); self._ip_say(text, tok); self._fill_ip(); self._r_ip.set_value(", ".join(_ips()) or T("Không có mạng"))

    def _save_robot(self):
        import re
        rid = self._rid.text().strip().upper(); cid = self._cid.text().strip()
        if rid and not re.fullmatch(r"[A-Z][A-Z0-9_-]{2,31}", rid):
            self.toast.emit(T("Mã xe chỉ gồm chữ, số, gạch dưới, dài từ 3 ký tự"), "warn"); return
        c = _cfg(); c["robot_id"], c["config_robot_id"] = rid, cid; _cfg_save(c)
        self.toast.emit(T("Đã lưu, có tác dụng sau khi mở lại app"), "ok"); self._fill_net()

    def _acs_values(self) -> dict:
        return {k: (w.isChecked() if isinstance(w, Switch) else w.value() if isinstance(w, Stepper) else w.text()) for k, w in self._a.items()}

    def _save_acs(self):
        try:
            self.node.set(NP.MQTT, self._acs_values())
        except ValueError:
            self.toast.emit(T("Địa chỉ IP chưa đúng"), "warn"); return
        prefs.set("acs_on", True); self._show_acs_on(True)      # 5.5.3: đã lưu địa chỉ thì nối luôn
        self.acs_wanted.emit(); self._test_acs()

    def _show_acs_on(self, on: bool):
        self._acs_quiet = True; self._acs_on.setChecked(on); self._acs_quiet = False          # chặn tín hiệu thì nút gạt không vẽ lại

    def _acs_toggled(self, on: bool):
        if self._acs_quiet:
            return
        prefs.set("acs_on", bool(on)); self._acs_tested = False; self.acs_wanted.emit(); self.show_jobs_on()

    def show_jobs_on(self):
        from agv_hmi.core import jobs_proc
        self._acs_quiet = True; self._jobs_on.setChecked(jobs_proc.enabled()); self._jobs_on.setEnabled(AP.enabled()); self._acs_quiet = False
        n = self._live.get("jobs_note")
        if n:
            self._jobs_msg.set_token(n[1]); self._jobs_msg.setText(n[0])

    def _show_acs(self):
        """Nhãn và câu giải thích (acs_proc.note). Kết quả nút Kiểm tra được giữ cho tới khi đóng trang."""
        n = self._live.get("acs_note")
        if n is None:
            s = self._live.get("acs"); n = ({"online": T("Đã kết nối"), "lost": T("Mất kết nối")}.get(s, T("Chưa bật")), {"online": "ok", "lost": "stop"}.get(s, "off"), "", "mut")
        self._e_acs.head.set_tag(n[0], n[1]); self.show_jobs_on()
        if not self._acs_tested:
            self._acs_msg.set_token({"warn": "warnink", "stop": "stop"}.get(n[3], "mut")); self._acs_msg.setText(n[2])

    def _test_acs(self):
        v = self._acs_values(); self._acs_tested = True; self._acs_msg.set_token("mut"); self._acs_msg.setText(T("Đang thử…"))
        threading.Thread(target=lambda: self._link_done.emit(*net_test.try_link(v["broker_host"].strip(), int(v["broker_port"]), v["use_tls"], v["ca_cert"], user=v["username"].strip(), pwd=v["password"])), daemon=True).start()

    def _on_link_done(self, ok: bool, text: str):
        self._acs_msg.set_token("ok" if ok else "stop"); self._acs_msg.setText(text)

    def _save_mes(self):
        m = MF.normalize({k: (w.isChecked() if isinstance(w, Switch) else w.value() if isinstance(w, Stepper) else w.text()) for k, w in self._m.items()})
        prefs.set("mes", m); self.mes_changed.emit(m); QTimer.singleShot(200, self._show_mes)

    def _show_mes(self):
        f = self._live.get("mes"); m = MF.normalize(prefs.get("mes"))
        if m["enabled"] and f is not None and f.error:
            self._e_mes.head.set_tag(T("Lỗi"), "stop"); self._mes_msg.setText(f.error); return
        self._e_mes.head.set_tag(T("Đang mở") if m["enabled"] else T("Qua ACS"), "ok" if m["enabled"] else "info")
        ip = (_ips() or ["<ip>"])[0]
        self._mes_msg.setText((f"GET http://{ip}:{m['port']}/api/v1/status" + (("\n" + T("Lần đọc gần nhất: {} từ {}", time.strftime("%H:%M:%S", time.localtime(f.last_read)), f.last_ip)) if f is not None and f.last_read else "")) if m["enabled"] else "")

    def _fill_dev(self):
        lv = self._live.get("dev") or {}
        for k, r in self._dev.items():
            tone, tag, desc = lv.get(k, ("off", T("Chưa có dữ liệu"), "")); r.set_tag(tag, tone); r.set_desc(desc)

    # điều khiển -------------------------------------------------------------------------------------
    def _b_ctl(self):
        p = self._page("ctl", lambda: sec_title("ctl")); eng = self._role == "engineer"
        acc = Row("package", T("Độ êm theo hàng"), T("Tăng tốc, phanh, độ giật"), go=True); acc.clicked.connect(lambda: self.open("ctl.acc")); self._r_acc = acc
        if eng:
            self._r_type = Row("truck", T("Loại xe"), T("Kích thước, băng tải, cảm biến, càng nâng, lidar"), go=True); self._r_type.clicked.connect(lambda: self.open("ctl.type")); p.add(Card(self._r_type))
            self._speed_exp(p)
        p.add(Card(acc))
        if eng:
            r = Row("spline", T("Dẫn đường"), T("Vào cua, cách tường, né vật cản, kích thước xe"), go=True); r.clicked.connect(lambda: self.open("ctl.nav")); p.add(Card(r))
            r = Row("crosshair", T("Cập trạm"), T("Quãng vào theo từng phía"), go=True); r.clicked.connect(lambda: self.open("ctl.dock")); p.add(Card(r))
            self._lost_exp(p)
            self._pad_exp(p)
            self._joy_exp(p)
            if "forklift" in self._emb:
                r = Row("forklift", T("Càng nâng"), T("Chạy thử, độ cao, quãng vào pallet"), go=True); r.clicked.connect(lambda: self.open("ctl.fork")); p.add(Card(r))
                f = self._page("ctl.fork", lambda: T("Càng nâng"), "ctl", scroll=False); f.add(self._emb["forklift"])
        p.end()
        a = self._page("ctl.acc", lambda: T("Độ êm theo hàng"), "ctl"); a.add(self.accel_box); a.end()
        if eng:
            self.type_page = RobotTypePage(self); self._pages["ctl.type"] = self.type_page; self._parent["ctl.type"] = "ctl"; self.type_page.back.connect(lambda: self.open("ctl")); self._stack.addWidget(self.type_page)
            self._dock_page(); self._nav_page()
        p.fill = self._fill_ctl

    def _speed_exp(self, p):
        ctl = SpeedController.instance(); self._sctl = ctl
        e = p.add(Expander("gauge", T("Tốc độ"), "", True)); self._sp = {}
        for k, t in (("max_linear_mps", T("Chạy thẳng")), ("max_reverse_mps", T("Lùi")), ("max_angular_rps", T("Quay khi đang đi")), ("rotate_angular_rps", T("Quay tại chỗ"))):
            w = Stepper(ctl.cfg[k], SC.LOWER[k], ctl.limits.get(k, ctl.limits["max_angular_rps"]), 0.05, 2, "m/s" if "mps" in k else "rad/s"); w.changed.connect(self._speed_changed); self._sp[k] = w
            e.add(Row("", t, control=w, sub=True))
        self._sp_msg = Label("", 14, "mut", wrap=True); w = QWidget(); h = QHBoxLayout(w); h.setContentsMargins(58, 4, 16, 12); h.addWidget(self._sp_msg); e.add(w)
        self._sp_t = QTimer(self); self._sp_t.setSingleShot(True); self._sp_t.setInterval(700); self._sp_t.timeout.connect(self._speed_apply)
        ctl.changed.connect(self._speed_fill); ctl.status.connect(lambda _s, t: self._speed_msg(t)); self._speed_fill(ctl.cfg)

    def _speed_fill(self, cfg):
        for k, w in self._sp.items():
            w.box.blockSignals(True); w.box.setMaximum(self._sctl.limits.get(k, self._sctl.limits["max_angular_rps"])); w.setValue(cfg[k]); w.box.blockSignals(False)
        self._speed_msg(self._sctl.last_text)

    def _speed_msg(self, status: str):
        lim = self._sctl.limits; t = T("Tối đa {:.1f} m/s, lùi {:.1f} m/s theo cấu hình xe.", lim["max_linear_mps"], lim["max_reverse_mps"])
        try:
            import math
            c = RP.guard_ceiling(RP.active_profile(RP.load_store()))
            if math.isfinite(c) and self._sctl.cfg["max_linear_mps"] > c + .01:
                t += " " + T("Lớp an toàn đang giữ xe ở {:.2f} m/s.", c)
        except Exception:
            pass
        self._sp_msg.setText(t + "\n" + status)

    def _speed_changed(self, _v): self._sp_t.start()
    def _speed_apply(self): self._sctl.apply({k: w.value() for k, w in self._sp.items()})

    def _param_row(self, node, name, title, desc="", step=0.1, dec=1, unit="", special="", scale=1.0) -> Row:
        if unit == "°":
            scale = 57.29577951
        """Dòng thiết lập gắn thẳng với một tham số node; đổi là lưu và gửi ngay (gom 0,6 s)."""
        d, lo, hi = NP.SPEC[node][name]
        if isinstance(d, bool):
            w = Switch(bool(NP.get(node, name))); w.toggled.connect(lambda on: self._param_set(node, name, on))
        else:
            w = Stepper(NP.get(node, name) * scale, lo * scale, hi * scale, step, dec, unit, special)
            t = QTimer(w); t.setSingleShot(True); t.setInterval(600); t.timeout.connect(lambda: self._param_set(node, name, w.value() / scale)); w.changed.connect(lambda _v: t.start())
        r = Row("", title, desc, w, sub=True); r.param = (node, name, scale); return r

    def _param_set(self, node, name, v):
        if NP.clean(node, name, v) != NP.get(node, name):
            self.node.set(node, {name: v})
            if node == NV.COST:
                self._nav_check()

    def _nav_page(self):
        """5.3: thông số Nav2 quyết định xe cua, cách tường, né vật thế nào. Mỗi dòng: tên, một câu giải thích, ô số."""
        p = self._nav_p = self._page("ctl.nav", lambda: T("Dẫn đường"), "ctl"); C, K, P = NP.CTRL, NV.COST, "planner_server"; self._nav_cards = []
        self._nav_info = Row("rotate-ccw", T("Khoảng trống để quay tại chỗ"), " "); self._nav_warn = Row("triangle-alert", T("Vùng đệm nhỏ hơn góc xe"), " "); p.add(Card(self._nav_info, self._nav_warn))

        def group(title, icon, rows):
            p.section(title); c = Card()
            for node, n, t, d, st, dec, u in rows:
                r = self._param_row(node, n, t, d + (" " + T("Có tác dụng từ lần mở Nav2 sau.") if n in NV.RELAUNCH else ""), st, dec, u); r.layout().setContentsMargins(18, 8, 16, 8); r.setToolTip(n); c.add(r)
            p.add(c); self._nav_cards.append(c)
        group(T("Kích thước xe"), "", (
            (K, "footprint_padding", T("Lề quanh khung"), T("Khoảng hở thêm mỗi phía. Tăng thì an toàn hơn, khó qua chỗ hẹp hơn."), .01, 2, "m"),))
        r = self._nav_size = Row("", T("Chiều dài × rộng"), T("Gồm cả phần nhô ra. Nhỏ hơn thật thì xe quẹt tường, lớn hơn thì không dám qua lối hẹp. Sửa ở Loại xe."), go=True); r.layout().setContentsMargins(18, 8, 16, 8); r.clicked.connect(lambda: self.open("ctl.type")); self._nav_cards[0].add(r)
        group(T("Cách tường và né vật cản"), "", (
            (K, "inflation_radius", T("Vùng đệm quanh vật cản"), T("Tăng: đi xa tường. Giảm: ôm sát tường hơn."), .05, 2, "m"),
            (K, "cost_scaling_factor", T("Độ chịu đi gần tường"), T("Tăng: chịu đi gần tường. Giảm: cố né xa."), .5, 1, ""),
            (P, "GridBased.cost_travel_multiplier", T("Ưu tiên đi giữa lối"), T("Tăng: đi giữa lối. Giảm: đi đường ngắn và thẳng hơn."), .5, 1, ""),
            (C, "FollowPath.max_allowed_time_to_collision_up_to_carrot", T("Dừng trước khi va"), T("Dừng khi đoán sẽ va trong khoảng thời gian này. Tăng: dừng sớm hơn."), .1, 1, "s"),
            ("collision_monitor", "FootprintApproach.time_before_collision", T("Giảm tốc trước khi va"), T("Tăng: chậm lại từ xa hơn."), .1, 1, "s"),
            (K, "obstacle_max_range", T("Tầm ghi nhận vật cản"), T("Vật xa hơn khoảng này thì chưa tính tới."), 1, 0, "m")))
        group(T("Vào cua"), "", (
            (C, "FollowPath.lookahead_time", T("Nhìn trước"), T("Tăng: chạy êm nhưng cắt góc. Giảm: bám sát đường nhưng dễ lắc."), .1, 1, "s"),
            (C, "FollowPath.min_lookahead_dist", T("Nhìn trước ngắn nhất"), T("Dùng khi chạy chậm. Giảm: cua sát hơn, dễ lắc hơn."), .05, 2, "m"),
            (C, "FollowPath.max_lookahead_dist", T("Nhìn trước xa nhất"), T("Dùng khi chạy nhanh. Tăng: bớt lắc ở tốc độ cao."), .1, 1, "m"),
            (C, "FollowPath.regulated_linear_scaling_min_radius", T("Bắt đầu giảm tốc khi cua gắt hơn"), T("Bán kính cua nhỏ hơn số này thì chạy chậm lại."), .1, 1, "m"),
            (C, "FollowPath.regulated_linear_scaling_min_speed", T("Tốc độ thấp nhất trong cua"), T("Xe không chậm hơn mức này vì cua."), .05, 2, "m/s"),
            (C, "FollowPath.rotate_to_heading_min_angle", T("Quay tại chỗ khi lệch quá"), T("Giảm: hay dừng để quay. Tăng: vừa đi vừa cua nhiều hơn."), 5, 0, "°"),
            (C, "FollowPath.max_angular_accel", T("Độ gắt khi quay"), T("Giảm: quay êm, hàng ít xô. Tăng: quay nhanh hơn."), .1, 1, "rad/s²")))
        group(T("Đường thẳng và tới đích"), "", (
            (P, "GridBased.smoother.w_smooth", T("Làm mượt đường"), T("Tăng: đường mềm hơn, bớt gãy khúc."), .05, 2, ""),
            (P, "GridBased.smoother.w_data", T("Giữ sát đường gốc"), T("Tăng: ít lệch khỏi đường tìm được."), .05, 2, ""),
            (C, "FollowPath.approach_velocity_scaling_dist", T("Chậm dần trước đích"), T("Còn cách đích chừng này thì bắt đầu giảm tốc."), .1, 1, "m"),
            (C, "general_goal_checker.xy_goal_tolerance", T("Sai số vị trí tới đích"), T("Nhỏ quá thì xe nhích mãi không xong."), .01, 2, "m"),
            (C, "general_goal_checker.yaw_goal_tolerance", T("Sai số góc tới đích"), T("Nhỏ quá thì xe xoay qua xoay lại ở đích."), 1, 0, "°")))
        r = Row("route", T("Đi thẳng theo làn, bo góc giao lộ"), T("Nằm ở mục Nhiệm vụ. Bật đi theo làn thì xe không tự tìm đường nên vùng đệm không đổi đường đi."), go=True); r.clicked.connect(lambda: self.open("task")); p.add(Card(r))
        p.add(self._btns((T("Về mặc định"), "rotate-ccw", "plain", self._nav_reset))); p.end()
        p.fill = lambda: (self._param_fill(p), self._nav_check())

    def _nav_check(self):
        c = {k: NP.get(NV.COST, k) for k in NP.SPEC[NV.COST]}; pr = RP.active_profile(RP.load_store()); r = NV.corner_m(RP.footprint_rect(pr), c["footprint_padding"])
        self._nav_size.set_value("{:.2f} × {:.2f} m".format(pr["length_m"], pr["width_m"]))
        self._nav_info.set_desc(T("Xe cần khoảng tròn {:.1f} m. Hẹp hơn thì xe không quay đầu được.", 2 * r)); bad = c["inflation_radius"] < r - 0.005
        self._nav_warn.setVisible(bad); self._nav_warn.set_tag(T("Nên xem"), "warn"); self._nav_warn.set_desc(T("Từ tâm tới góc xe là {:.2f} m. Vùng đệm nhỏ hơn thì đuôi xe có thể quét vào tường khi cua. Tăng lên thì xe né tường rộng hơn, khó vào điểm sát tường.", r))

    def _nav_reset(self):
        for c in self._nav_cards:
            for node in {r.param[0] for r in c.rows if getattr(r, "param", None)}:
                self._param_reset(node, c, say=False)
        self._nav_check(); self.toast.emit(T("Đã về mặc định"), "ok")

    def _param_reset(self, node, e, say: bool = True):
        vals = {r.param[1]: NP.SPEC[node][r.param[1]][0] for r in e.rows if getattr(r, "param", None) and r.param[0] == node}
        NP.reset(node, vals)
        if self.node.ready(node):
            self.node.send(node, vals, quiet=True)
        self._param_fill(e)
        if say:
            self.toast.emit(T("Đã về mặc định"), "ok")

    @staticmethod
    def _param_fill(host: QWidget):
        for r in host.findChildren(Row):
            if getattr(r, "param", None):
                node, name, k = r.param; v, w = NP.get(node, name), r.control
                b = w.box if isinstance(w, Stepper) else w
                b.blockSignals(True)
                w.setValue(v * k) if isinstance(w, Stepper) else w.set_value(v) if isinstance(w, Select) else (w.setChecked(bool(v)), w._step(1.0 if v else 0.0))
                b.blockSignals(False)

    def _lost_exp(self, p):
        e = p.add(Expander("cloud-off", T("Khi mất ACS"), T("Xe tự chạy tiếp chương trình đã nạp"))); X = NP.EXEC; self._e_lost = e
        e.add(self._param_row(X, "failover_enabled", T("Tự chạy khi mất ACS"), T("Tắt thì xe đứng chờ")))
        e.add(self._param_row(X, "acs_lost_after_s", T("Mất bao lâu thì tự chạy"), "", 5, 0, "s")); e.add(self._param_row(X, "acs_restore_hold_s", T("ACS ổn định bao lâu thì trả quyền"), "", 5, 0, "s"))
        s = Select([(T("Tự trả khi xe rảnh"), "auto_idle"), (T("Chờ người bấm"), "operator")], NP.get(X, "handback_mode")); s.activated.connect(lambda _i: self._param_set(X, "handback_mode", s.value()))
        r = Row("", T("Trả quyền cho ACS"), "", s, sub=True); r.param = (X, "handback_mode", 1.0); e.add(r)

    def _pad_exp(self, p):
        """5.2: tay cầm PS5. Giá trị do chương trình tay cầm trên xe giữ (~/.agv/gamepad.json), ở đây chỉ hiện và gửi thay đổi."""
        from agv_hmi.core.gamepad_view import GamepadView
        e = self._e_pad = p.add(Expander("gamepad-2", T("Tay cầm lái xe"), T("Giữ L1 để lái, thêm R1 để chạy nhanh, R2 phanh"))); self._pad_w = {}
        w = self._pad_w["enabled"] = Switch(True); w.toggled.connect(lambda on: self._pad_send("enabled", bool(on))); e.add(Row("", T("Cho phép tay cầm"), control=w, sub=True))
        for k, t, lo, hi, u in (("v_normal", T("Tốc độ thường (L1)"), .05, 1.0, "m/s"), ("v_fast", T("Tốc độ nhanh (L1 + R1)"), .05, 1.5, "m/s"), ("w_normal", T("Quay thường (L1)"), .1, 1.0, "rad/s"), ("w_fast", T("Quay nhanh (L1 + R1)"), .1, 1.5, "rad/s")):
            w = self._pad_w[k] = Stepper(lo, lo, hi, .05, 2, u); w.changed.connect(lambda v, kk=k: self._pad_send(kk, round(v, 2))); e.add(Row("", t, control=w, sub=True))
        w = self._pad_w["steer"] = Select([(T("Cần phải"), "right"), (T("Cần trái"), "left")]); w.activated.connect(lambda _i: self._pad_send("steer", self._pad_w["steer"].value())); e.add(Row("", T("Quay bằng"), control=w, sub=True))
        for k, t, d in (("wired", T("Tay cầm có dây"), T("Tắt nếu dùng bộ thu không dây: giữ cần yên quá 3 giây thì xe tạm dừng, phòng khi mất sóng")),
                        ("swap", T("Đổi L1 R1 với L2 R2"), T("Bật khi nút trên tay cầm USB không khớp tên"))):
            w = self._pad_w[k] = Switch(False); w.toggled.connect(lambda on, kk=k: self._pad_send(kk, bool(on))); e.add(Row("", t, d, control=w, sub=True))
        self._pad_new, self._pad_hold_t = {}, 0.0
        self._pad_t = QTimer(self); self._pad_t.setSingleShot(True); self._pad_t.setInterval(400); self._pad_t.timeout.connect(self._pad_flush)
        self.set_gamepad(GamepadView())

    def _pad_send(self, k, v): self._pad_new[k] = v; self._pad_t.start()

    def _pad_flush(self):
        import time
        self.gamepad_changed.emit(self._pad_new); self._pad_new, self._pad_hold_t = {}, time.monotonic() + 1.0

    def set_gamepad(self, g):
        if not getattr(self, "_pad_w", None):
            return
        import time
        text, tone = g.status(); self._e_pad.head.set_tag(text, tone)
        on = g.alive()
        for r in self._e_pad.rows:
            if r.isEnabled() != on:
                set_enabled_tree(r, on)
        if not on or self._pad_new or time.monotonic() < self._pad_hold_t:
            return                                             # người đang chỉnh: không ghi đè lên số vừa bấm
        for k, v in g.cfg().items():
            w = self._pad_w[k]
            if isinstance(v, bool):
                if w.isChecked() != v: w.blockSignals(True); w.setChecked(v); w.blockSignals(False); w._step(1.0 if v else 0.0)
            elif k == "steer":
                if w.value() != v: w.set_value(v)
            elif abs(w.value() - v) > 1e-6:
                w.box.blockSignals(True); w.setValue(v); w.box.blockSignals(False)

    def _joy_exp(self, p):
        e = p.add(Expander("gamepad-2", T("Tay cầm khác"), T("Loại đi qua joy_node của ROS (/joy)"))); e.add(Row("", T("Cho phép tay cầm"), control=self._pref_switch("joy_enabled"), sub=True))
        for k, t, lo, hi, st, dec, u in (("joy_max_lin", T("Tốc độ thẳng"), .05, 1.5, .05, 2, "m/s"), ("joy_max_ang", T("Tốc độ quay"), .1, 2, .1, 1, "rad/s"), ("joy_deadman_button", T("Nút an toàn số"), 0, 20, 1, 0, ""),
                                         ("joy_lin_axis", T("Cần tiến lùi số"), 0, 10, 1, 0, ""), ("joy_ang_axis", T("Cần quay số"), 0, 10, 1, 0, "")):
            w = Stepper(float(prefs.get(k)), lo, hi, st, dec, u); w.changed.connect(lambda v, kk=k, d=dec: prefs.set(kk, int(v) if d == 0 else round(v, 2))); e.add(Row("", t, control=w, sub=True))

    def _dock_page(self):
        p = self._page("ctl.dock", lambda: T("Cập trạm"), "ctl"); self._dock = {}
        rows = []
        for s, ic in (("left", "arrow-up-down"), ("right", "arrow-up-down"), ("front", "arrow-left-right"), ("rear", "arrow-left-right")):
            w = Stepper(1.0, .2, 5, .1, 1, "m"); self._dock[s] = w; w.changed.connect(lambda _v: self._dock_bar.dirty(True))
            rows.append(Row(ic, {"left": T("Trạm bên trái xe"), "right": T("Trạm bên phải xe"), "front": T("Trạm trước đầu xe"), "rear": T("Trạm sau đuôi xe")}[s], T("Tiến thẳng vào") if s == "front" else T("Lùi vào"), w))
        p.add(Label(T("Khoảng cách xe chạy chậm vào trạm. Sai số, tốc độ vào và bù lệch chỉnh riêng cho từng trạm khi soạn lộ trình."), 15, "mut", wrap=True)); p.add(Card(*rows))
        self._dock_bar = _Apply(); p.add(self._dock_bar); self._dock_bar.save.connect(self._dock_save); self._dock_bar.revert.connect(self._dock_fill); p.end(); p.fill = self._dock_fill

    def _dock_fill(self):
        t = RM.transfer_of(RP.active_profile(RP.load_store()))
        for s, w in self._dock.items():
            w.box.blockSignals(True); w.setValue(t["dock"][s]["approach_dist_m"]); w.box.blockSignals(False)
        self._dock_bar.dirty(False)

    def _dock_save(self):
        t = RM.transfer_of(RP.active_profile(RP.load_store()))
        for s, w in self._dock.items():
            t["dock"][s]["approach_dist_m"] = w.value()
        self._emb["safety"].apply_external({"transfer": t}); self._dock_bar.dirty(False, T("Đã áp dụng"), "ok")

    def _fill_ctl(self):
        from agv_hmi.core import motion_profiles as MP
        self._r_acc.set_value(MP.label(MP.active(self.accel_box._store)))
        if self._role == "engineer":
            self._r_type.set_value(type_name(RP.active_profile(RP.load_store()))); self._param_fill(self._pages["ctl"])
            self._e_lost.head.set_value(T("Tự chạy sau {} giây", int(NP.get(NP.EXEC, "acs_lost_after_s"))) if NP.get(NP.EXEC, "failover_enabled") else T("Đứng chờ"))

    # nhiệm vụ ----------------------------------------------------------------------------------------------
    def _b_task(self):
        p = self._page("task", lambda: sec_title("task")); X = NP.EXEC
        p.section(T("Khi gặp tình huống"))
        e = p.add(Expander("construction", T("Có vật chắn đường"), T("Xe luôn dừng trước, rồi làm tiếp như bên dưới"))); self._e_obs = e
        e.add(self._param_row(X, "lane_retry_s", T("Thử đi tiếp sau mỗi"), "", 1, 0, "s")); e.add(self._param_row(X, "lane_bypass_after_s", T("Tự đi vòng sau"), T("Chỉ bật khi lối đi đủ rộng"), 10, 0, "s", T("Không tự vòng")))
        e.add(self._param_row(X, "lane_give_up_s", T("Báo kẹt cho ACS sau"), "", 10, 0, "s", T("Chờ mãi")))
        e = p.add(Expander("rotate-ccw", T("Không tới được điểm"), T("Đường bị chặn hoặc Nav2 báo lỗi"))); e.add(self._param_row(X, "nav_retry_max", T("Số lần thử lại"), "", 1, 0)); e.add(self._param_row(X, "nav_retry_s", T("Nghỉ giữa hai lần"), "", 1, 0, "s"))
        r = Row("map-pin-off", T("Xe không biết đang ở đâu"), T("Xe tự dừng, chờ người đặt lại vị trí")); r.set_tag(T("Luôn bật"), "ok")
        b = Row("battery-low", T("Pin yếu"), T("Ngưỡng pin, việc đang làm, trạm sạc"), go=True); b.clicked.connect(lambda: self.open("bat")); p.add(Card(r, b))
        p.section(T("Cách chạy"))
        e = p.add(Expander("route", T("Đi theo làn"), T("Đi thẳng giữa các điểm, qua giao lộ không dừng"))); e.add(self._param_row(X, "lane_follow_default", T("Đi thẳng theo làn"), T("Tắt thì Nav2 tự tìm đường")))
        e.add(self._param_row(X, "lane_corner_speed_mps", T("Tốc độ qua giao lộ"), "", .05, 2, "m/s")); e.add(self._param_row(X, "lane_junction_fillet_m", T("Bo góc ở giao lộ"), "", .1, 1, "m"))
        c = Card(Row("circle-check", T("Kiểm tra trước khi chạy"), T("Lidar, PLC, motor, vị trí, pin"), self._pref_switch("preflight_enabled")))
        s = Select([(T("Tự chọn"), "auto"), (T("Luôn dùng"), "on"), (T("Không dùng"), "off")], prefs.get("exec_mode")); s.activated.connect(lambda _i: prefs.set("exec_mode", s.value()))
        c.add(Row("cpu", T("Bộ điều phối trên xe"), T("Nên để Tự chọn"), s)); d = self._param_row(X, "dock_timeout_s", T("Cập trạm lâu nhất"), T("Quá thời gian này thì báo lỗi"), 10, 0, "s"); d.layout().setContentsMargins(18, 8, 16, 8); d.layout().insertWidget(0, Icon("timer", 24)); c.add(d); p.add(c)
        p.section(T("Nơi lưu"))
        from agv_hmi.ui.route_manager import ROUTES_DIR
        self._paths = [("folder", T("Nhật ký chuyến"), "~/.agv_hmi/mission_logs"), ("folder-cog", T("Cấu hình"), "~/.agv_hmi"), ("map", T("Bản đồ"), "~/maps"), ("route", T("Lộ trình"), ROUTES_DIR.replace(os.path.expanduser("~"), "~"))]
        c = Card()
        for ic, t, path in self._paths:
            r = Row(ic, t, path, go=True); r.clicked.connect(lambda q=path: self._open_dir(q)); c.add(r)
        k = Select([(T("Giữ mãi"), 0), (T("30 ngày"), 30), (T("90 ngày"), 90), (T("1 năm"), 365)], int(prefs.get("log_keep_days") or 0)); k.activated.connect(lambda _i: prefs.set("log_keep_days", k.value()))
        c.add(Row("history", T("Tự xoá nhật ký chuyến cũ"), "", k)); p.add(c); p.end()
        p.fill = lambda: (self._param_fill(p), self._e_obs.head.set_value(self._obs_text()))

    @staticmethod
    def _obs_text():
        b = NP.get(NP.EXEC, "lane_bypass_after_s")
        return T("Đi vòng sau {} giây", int(b)) if b else T("Dừng chờ")

    def _open_dir(self, path):
        d = os.path.expanduser(path); os.makedirs(d, exist_ok=True); QDesktopServices.openUrl(QUrl.fromLocalFile(d))

    # an toàn, pin ----------------------------------------------------------------------------------------------
    def _b_safe(self):
        p = self._page("safe", lambda: sec_title("safe"), scroll=False)
        if "safety" in self._emb:
            p.add(self._emb["safety"])

    def _b_bat(self):
        p = self._page("bat", lambda: sec_title("bat")); self._r_bat = Row("battery-medium", T("Pin hiện tại"), T("Điện áp, dòng, nhiệt độ từng cell"), go=True); self._r_bat.clicked.connect(lambda: self.open_page.emit(-2)); p.add(Card(self._r_bat))
        # 5.1: xe có thật sự tự về sạc được không, thiếu gì thì chỉ đúng chỗ
        p.section(T("Tự về trạm sạc"))
        self._cg_sum = Row("battery-charging", "", " ")
        go = Btn(T("Về sạc ngay"), "battery-charging", "primary", 46); go.clicked.connect(self.charge_now); self._cg_go = go; self._cg_sum.layout().addWidget(go, 0, Qt.AlignmentFlag.AlignVCenter)
        self._cg_st = Row("map-pin", T("Trạm sạc trên bản đồ này"), " ", go=True); self._cg_st.clicked.connect(lambda: self.open_page.emit(NG.IDX_STATIONS))
        self._cg_ex = Row("cpu", T("Bộ điều phối trên xe"), T("Phần mềm trên xe quyết định lúc nào về sạc, HMI tắt vẫn chạy")); self._cg_md = Row("gamepad-2", T("Chế độ xe"), T("Chỉ tự về sạc khi xe ở chế độ tự động"))
        p.add(Card(self._cg_sum, self._cg_st, self._cg_ex, self._cg_md)); p.section(T("Ngưỡng pin và cách xử lý")); p.add(self.charge_box); p.end(); p.fill = self._fill_charge

    def _fill_charge(self):
        st, stations, mode = self._live.get("charge") or (None, [], "")
        cfg = (st or {}).get("cfg") or self.charge_box.current_config(); r = dict(CC.readiness(cfg, st, stations, mode)); low = int(float(cfg.get("low_pct", 25)))
        names = ", ".join(s.get("name") or "?" for s in stations[:3])
        if not r["enabled"]:
            t, d, tag = T("Đang tắt"), T("Bật ở mục bên dưới rồi bấm Áp dụng cho robot"), (T("Tắt"), "off")
        elif all(r.values()):
            t, d, tag = T("Xe tự về sạc khi pin còn {}%", low), T("Khi có ACS điều phối, ACS gọi xe đi sạc. Xe chỉ tự đi khi pin khẩn cấp."), (T("Sẵn sàng"), "ok")
        else:
            t, d, tag = T("Xe chưa tự về sạc được"), T("Xử lý các dòng màu vàng bên dưới"), (T("Chưa sẵn sàng"), "warn")
        self._cg_sum.t_lbl.setText(t); self._cg_sum.set_desc(d); self._cg_sum.set_tag(*tag); self._cg_go.setEnabled(r["station"])
        self._cg_st.set_desc(names or T("Lái xe tới đúng chỗ sạc, mở Bản đồ, Trạm, bấm Lưu vị trí robot làm trạm, chọn loại Sạc")); self._cg_st.set_tag(str(len(stations)) if stations else T("Chưa có"), "ok" if stations else "warn")
        self._cg_ex.set_tag(T("Đang chạy") if r["executive"] else T("Chưa chạy"), "ok" if r["executive"] else "warn")
        self._cg_md.set_tag({"AUTO": T("Tự động"), "": T("Chưa có dữ liệu")}.get(mode, T("Lái tay")), "ok" if r["auto"] else "warn")

    # tài khoản ---------------------------------------------------------------------------------------------------
    def _b_acc(self):
        p = self._page("acc", lambda: sec_title("acc")); self._acc_host = QWidget(); self._av = QVBoxLayout(self._acc_host); self._av.setContentsMargins(0, 0, 0, 0); self._av.setSpacing(6); p.add(self._acc_host); p.end(); p.fill = self._fill_acc

    def _fill_acc(self):
        while self._av.count():
            w = self._av.takeAt(0).widget()
            if w:
                w.setParent(None); w.deleteLater()
        d = ACC.load(); weak = [u for u in d if ACC.is_default(u) and (self._level == "expert" or d[u]["level"] == "engineer")]
        if weak:
            r = Row("shield-alert", T("Đang dùng mật khẩu mặc định"), T("Đổi trước khi giao xe: {}", ", ".join(weak))); r.set_tag(T("Nên đổi"), "warn"); self._av.addWidget(Card(r))
        op = Row("hard-hat", T("Vận hành"), T("Vào thẳng, không cần mật khẩu")); c = Card(op)
        for u, a in sorted(d.items(), key=lambda x: ACC.LEVELS.index(x[1]["level"])):
            if a["level"] == "expert" and self._level != "expert":
                continue
            b = Btn(T("Đổi mật khẩu"), "key-round", "plain", 44); b.clicked.connect(lambda _=False, n=u: self._change_pw(n))
            c.add(Row("wrench" if a["level"] == "engineer" else "terminal", u, T("Kỹ sư: bản đồ, lộ trình, cài đặt") if a["level"] == "engineer" else T("Nâng cao: thêm file cấu hình và tham số gốc"), b))
        self._av.addWidget(c)
        w = QWidget(); h = QHBoxLayout(w); h.setContentsMargins(0, 6, 0, 0); a = Btn(T("Thêm kỹ sư"), "plus", "plain", 46); a.clicked.connect(self._add_acc); h.addWidget(a)
        if self._level == "expert":
            x = Btn(T("Xoá tài khoản"), "trash-2", "danger", 46); x.clicked.connect(self._del_acc); h.addWidget(x)
        h.addStretch(1); self._av.addWidget(w)

    def _ask_pw(self, user) -> str | None:
        pw, ok = QInputDialog.getText(self, user, T("Mật khẩu mới"), QLineEdit.EchoMode.Password)
        if not ok:
            return None
        pw2, ok = QInputDialog.getText(self, user, T("Nhập lại mật khẩu mới"), QLineEdit.EchoMode.Password)
        if not ok:
            return None
        if pw != pw2:
            self.toast.emit(T("Hai lần nhập không giống nhau"), "warn"); return None
        return pw

    def _change_pw(self, user, level=None):
        lv = (ACC.load().get(user) or {}).get("level")
        if self._level != "expert" and lv is not None:                   # kỹ sư phải biết mật khẩu cũ
            old, ok = QInputDialog.getText(self, user, T("Mật khẩu hiện tại"), QLineEdit.EchoMode.Password)
            if not ok:
                return
            if ACC.check(user, old) is None:
                self.toast.emit(T("Mật khẩu hiện tại chưa đúng"), "warn"); return
        pw = self._ask_pw(user)
        if pw is None:
            return
        try:
            ACC.set_password(user, pw, level)
        except ValueError as exc:
            self.toast.emit({"short": T("Mật khẩu cần ít nhất {} ký tự", ACC.MIN_LEN), "user": T("Tên chỉ gồm chữ thường, số, từ 2 ký tự")}.get(str(exc), str(exc)), "warn"); return
        self.toast.emit(T("Đã đổi mật khẩu {}", user), "ok"); self._fill_acc()

    def _add_acc(self):
        u, ok = QInputDialog.getText(self, T("Thêm kỹ sư"), T("Tên tài khoản"))
        u = u.strip().lower()
        if ok and u:
            if u in ACC.load():
                self.toast.emit(T("Tên này đã có"), "warn"); return
            self._change_pw(u, "engineer")

    def _del_acc(self):
        u, ok = QInputDialog.getItem(self, T("Xoá tài khoản"), T("Chọn tài khoản"), sorted(ACC.load()), 0, False)
        if ok and QMessageBox.question(self, T("Xoá tài khoản"), T("Xoá tài khoản {}?", u)) == QMessageBox.StandardButton.Yes:
            try:
                ACC.remove(u)
            except ValueError:
                self.toast.emit(T("Phải giữ ít nhất một tài khoản nâng cao"), "warn")
            self._fill_acc()

    # bảo trì ------------------------------------------------------------------------------------------------------------
    def _b_about(self):
        p = self._page("about", lambda: sec_title("about")); eng = self._role == "engineer"
        v = Row("info", "AMR HMI", "TBD Pacific Automation"); v.set_value(APP_VERSION); p.add(Card(v))
        if eng:
            c = Card()
            for ic, t, d, idx in (("stethoscope", T("Chẩn đoán"), T("Topic, biểu đồ, nhật ký ROS"), 9), ("cpu", T("Đầu vào / đầu ra PLC"), T("Xem từng đầu nối, thử đầu ra"), -1), ("rows-3", T("Chạy thử băng tải"), "", 4)):
                r = Row(ic, t, d, go=True); r.clicked.connect(lambda i=idx: self.open_page.emit(i)); c.add(r)
            p.add(c)
            b = Row("download", T("Sao lưu"), T("Bản đồ, lộ trình, trạm, cấu hình vào một file"), go=True); b.clicked.connect(self._backup)
            r = Row("upload", T("Khôi phục"), T("Từ file sao lưu"), go=True); r.clicked.connect(self._restore); p.add(Card(b, r))
        p.end()

    def _backup(self):
        path, _ = QFileDialog.getSaveFileName(self, tr("ss_backup"), os.path.expanduser("~/" + backup.default_name()), "Zip (*.zip)")
        if path:
            QMessageBox.information(self, tr("ss_backup"), tr("ss_backup_done", backup.make_backup(path), path))

    def _restore(self):
        path, _ = QFileDialog.getOpenFileName(self, tr("ss_restore"), os.path.expanduser("~"), "Zip (*.zip)")
        if not path or QMessageBox.question(self, tr("ss_restore"), tr("ss_restore_confirm")) != QMessageBox.StandardButton.Yes:
            return
        try:
            QMessageBox.information(self, tr("ss_restore"), tr("ss_restore_done", backup.restore_backup(path)))
        except Exception as exc:
            QMessageBox.warning(self, tr("ss_restore"), str(exc))

    # nâng cao --------------------------------------------------------------------------------------------------------------
    def _b_adv(self):
        p = self._page("adv", lambda: sec_title("adv")); p.add(Label(T("Sửa trực tiếp file và tham số gốc. Mỗi lần lưu có bản .bak để quay lại."), 15, "mut", wrap=True))
        f = QFrame(); f.setObjectName("V5Card"); v = QVBoxLayout(f); v.setContentsMargins(18, 14, 18, 16); h = QHBoxLayout()
        self._file = QComboBox(); self._file.setMinimumHeight(42); self._file.activated.connect(lambda _i: self._load_file()); h.addWidget(self._file, 1)
        b = Btn(T("Lưu file"), "save", "primary", 44); b.clicked.connect(self._save_file); h.addWidget(b); v.addLayout(h)
        self._text = QPlainTextEdit(); self._text.setMinimumHeight(330); self._text.setStyleSheet("font-family:'Ubuntu Mono','DejaVu Sans Mono',monospace;font-size:14px;"); v.addWidget(self._text); p.add(f)
        f = QFrame(); f.setObjectName("V5Card"); g = QGridLayout(f); g.setContentsMargins(18, 14, 18, 16); g.setHorizontalSpacing(12)
        g.addWidget(Label(T("Đổi tham số của node đang chạy"), 17, bold=True), 0, 0, 1, 4)
        self._pn, self._pk, self._pv = QLineEdit("/controller_server"), QLineEdit(), QLineEdit()
        for i, (w, t) in enumerate(((self._pn, "node"), (self._pk, T("Tên tham số")), (self._pv, T("Giá trị")))):
            w.setPlaceholderText(t); w.setMinimumHeight(42); g.addWidget(w, 1, i)
        b = Btn(T("Gửi"), "check", "plain", 44); b.clicked.connect(self._send_param); g.addWidget(b, 1, 3); g.addWidget(Label(T("Không lưu lại: khởi động lại node là về giá trị trong file."), 14, "mut"), 2, 0, 1, 4); p.add(f); p.end(); p.fill = self._fill_files

    def _files(self) -> list[str]:
        h = os.path.expanduser("~"); out = [NP.FILE, RP.PROFILE_FILE, prefs.PREFS_FILE, os.path.join(h, ".agv_hmi", "config.json"), os.path.join(h, ".agv_hmi", "fleet_config.json")]
        g = os.path.join(h, ".agv", "generated", str(SC.config_robot_id() or "TBD_AMR_01_RSA"))
        if os.path.isdir(g):
            out += sorted(os.path.join(g, f) for f in os.listdir(g) if f.endswith((".yaml", ".json")))
        return [f for f in out if os.path.isfile(f)]

    def _fill_files(self):
        cur = self._file.currentData(); self._file.clear()
        for f in self._files():
            self._file.addItem(f.replace(os.path.expanduser("~"), "~"), f)
        i = self._file.findData(cur); self._file.setCurrentIndex(max(0, i)); self._load_file()

    def _load_file(self):
        f = self._file.currentData()
        try:
            self._text.setPlainText(open(f, encoding="utf-8").read() if f else "")
        except OSError as exc:
            self._text.setPlainText(str(exc))

    def _save_file(self):
        import shutil
        f, t = self._file.currentData(), self._text.toPlainText()
        if not f:
            return
        try:
            if f.endswith(".json"):
                json.loads(t)
            else:
                import yaml
                yaml.safe_load(t)
        except Exception as exc:
            QMessageBox.warning(self, T("Lưu file"), T("File sai cú pháp, chưa lưu:\n{}", exc)); return
        shutil.copy2(f, f + ".bak")
        with open(f, "w", encoding="utf-8") as h:
            h.write(t)
        self.toast.emit(T("Đã lưu. Mở lại app và phần mềm xe để áp dụng"), "ok")

    def _send_param(self):
        import yaml
        n, k = self._pn.text().strip(), self._pk.text().strip()
        if not n or not k or self.node.ros is None:
            self.toast.emit(T("Chưa đủ thông tin hoặc chưa có ROS"), "warn"); return
        self.node.ros.set_node_parameters(n if n.startswith("/") else "/" + n, [(k, yaml.safe_load(self._pv.text()))], tag="v5")

    # chung --------------------------------------------------------------------------------------------------------------------
    def set_live(self, **kw):
        """dev: {plc|drv|bat|lidar|nav: (tone, tag, desc)}, acs: online|lost|None, mes: MesFeed, bat: chữ pin."""
        self._live.update(kw)
        if self.isVisible():
            self._tick()

    def _tick(self):
        self.node.tick()
        if not self.isVisible():
            return
        if "net" in self._pages:
            self._show_acs()
            if self._cur == "net":
                from agv_hmi.ui.acs_command import recent_text
                self._cmd_list.setText(recent_text(self._live.get("acs_cmds")))
            if self._cur == "net.dev":
                self._fill_dev()
            if self._cur == "net":
                self._show_mes()
                if "fleet" in self._emb:
                    lv, tx = self._live.get("fleet", ("off", "")); self._r_fleet.set_tag(tx or T("Đang tắt"), {"ok": "ok", "warn": "warn", "bad": "stop"}.get(lv, "off"))
            n = sum(1 for v in (self._live.get("dev") or {}).values() if v[0] == "ok"); self._r_dev.set_value(T("{} đang chạy tốt", n))
        if "bat" in self._pages:
            self._r_bat.set_value(self._live.get("bat", "—"))
            if self._cur == "bat":
                self._fill_charge()

    def eventFilter(self, o, e):
        if o is self._search and e.type() == QEvent.Type.KeyPress and e.key() == Qt.Key.Key_Escape:
            self._search.clear(); return True
        return super().eventFilter(o, e)

    def retranslate(self):
        self._search.setPlaceholderText(T("Tìm thiết lập"))
        for k, b in self._items.items():
            b.setText(sec_title(k)); b.setToolTip(sec_title(k)); b.update()
        for p in self._pages.values():
            p.retitle()
        self._lang.set_value(get_lang()); self.accel_box.retranslate(); self.charge_box.retranslate()
        self._theme.set_items([(T("Sáng"), TM.THEME_LIGHT), (T("Tối"), TM.THEME_DARK), (T("Theo máy"), TM.THEME_SYSTEM)]); self._size.set_items([(T("Vừa"), "normal"), (T("Lớn"), "large"), (T("Rất lớn"), "xl")])
        if hasattr(self, "type_page"):
            self.type_page.retranslate()
        self._pages[self._cur].fill() if self._cur else None


class _Lamps(QWidget):
    """4 đèn trên xe: bấm để chọn đèn sáng."""

    def __init__(self, key: str):
        super().__init__(); h = QHBoxLayout(self); h.setContentsMargins(0, 0, 0, 0); h.setSpacing(6); m = int(prefs.get(key) or 0); self._b = []
        for i in range(4):
            b = Btn(str(i + 1), "lightbulb", h=42, px=14); b.setCheckable(True); b.setChecked(bool(m >> i & 1)); b.setMinimumWidth(66); self._b.append(b); h.addWidget(b)
            b.toggled.connect(lambda _on: prefs.set(key, sum(1 << j for j, x in enumerate(self._b) if x.isChecked())))


# ------------------------------------------------------------------ loại xe
def type_name(p: dict) -> str:
    if RP.is_forklift(p):
        return T("Xe nâng")
    return T("AMR {} băng tải", len(RM.devices(p)))


class _Belt(QFrame):
    """Cấu hình một băng tải."""
    changed = pyqtSignal()

    def __init__(self, d: dict):
        super().__init__(); self.setObjectName("V5Card"); self.d = d
        v = QVBoxLayout(self); v.setContentsMargins(18, 12, 16, 14); v.setSpacing(8)
        h = QHBoxLayout(); h.addWidget(Label(T("Băng tải {}", d["id"]), 17, bold=True)); h.addStretch(); self.name = Field(d["name"], 150); self.name.setMaxLength(24); self.name.editingFinished.connect(self._emit); h.addWidget(self.name); v.addLayout(h)
        g = QGridLayout(); g.setHorizontalSpacing(12); g.setVerticalSpacing(8); g.setColumnStretch(0, 1)
        self.flow = Seg([(T("Ngang xe"), "y"), (T("Dọc xe"), "x")], d["flow"], icons={"y": "arrow-up-down", "x": "arrow-left-right"}); self.flow.changed.connect(self._flow)
        self.sens = Stepper(d["sensors"], 1, RM.MAX_SENSORS, 1, 0); self.sens.changed.connect(self._sens)
        self.speed = Stepper(d["speed_pct"], 10, 100, 5, 0, "%"); self.speed.changed.connect(self._emit)
        for i, (t, w) in enumerate(((T("Hướng lăn"), self.flow), (T("Số cảm biến"), self.sens), (T("Tốc độ băng"), self.speed))):
            g.addWidget(Label(t, 16), i, 0); g.addWidget(w, i, 1, Qt.AlignmentFlag.AlignRight)
        v.addLayout(g)
        self._sides = QHBoxLayout(); self._sides.setSpacing(6); v.addLayout(self._sides); self._pins = QHBoxLayout(); self._pins.setSpacing(6); v.addLayout(self._pins); self._rebuild()

    def _clear(self, lay):
        while lay.count():
            w = lay.takeAt(0).widget()
            if w:
                w.setParent(None); w.deleteLater()

    def _rebuild(self):
        self._clear(self._sides); self._clear(self._pins); d = self.d
        self._sides.addWidget(Label(T("Giao nhận phía"), 16)); self._sides.addStretch(); self._sb = {}
        for s in (("left", "right") if d["flow"] == "y" else ("front", "rear")):
            b = Btn({"left": T("Trái"), "right": T("Phải"), "front": T("Đầu"), "rear": T("Đuôi")}[s], h=42, px=15); b.setCheckable(True); b.setChecked(s in d["sides"]); b.toggled.connect(lambda _o: self._emit()); self._sb[s] = b; self._sides.addWidget(b)
        inv = Btn(T("Đảo chiều"), "refresh-cw", h=42, px=14); inv.setCheckable(True); s0 = d["sides"][0]; inv.setChecked(d["plc"][s0]["receive"] == "send"); inv.setToolTip(T("Bật nếu bấm Nhận mà băng lại đẩy khay ra")); inv.toggled.connect(lambda _o: self._emit()); self._inv = inv; self._sides.addWidget(inv)
        self._pins.addWidget(Label(T("Đầu nối PLC"), 16)); self._pins.addStretch(); self._pb = []
        for i, pin in enumerate(d.get("pins") or []):
            c = Select([("—", "")] + [(f"X{k}", f"X{k}") for k in (*range(8), *range(13, 20), 21, 22, 23)], pin); c.setMinimumWidth(78); c.setToolTip(T("Cảm biến {}", i + 1)); c.activated.connect(lambda _i: self._emit()); self._pb.append(c); self._pins.addWidget(c)

    def _flow(self, v):
        self.d = RM.set_belt_flow(self._collect(), v); self.d["pins"] = self.d.get("pins") or RM.default_pins(self.d["id"], self.d["sensors"], 2); self._rebuild(); self.changed.emit()

    def _sens(self, v):
        self.d = self._collect(); self.d["sensors"] = int(v); self.d["pins"] = RM.default_pins(self.d["id"], int(v), self._total()); self._rebuild(); self.changed.emit()

    def _total(self): return getattr(self, "total", 2)

    def _collect(self) -> dict:
        d = dict(self.d, name=self.name.text().strip() or f"BT{self.d['id']}", speed_pct=int(self.speed.value()))
        sides = [s for s, b in self._sb.items() if b.isChecked()] or list(self._sb)[:1]
        base = {"receive": "send", "send": "receive"} if self._inv.isChecked() else {"receive": "receive", "send": "send"}
        opp = {"receive": base["send"], "send": base["receive"]} if d["flow"] == "x" else base            # băng dọc: hai đầu ngược chiều nhau
        order = list(self._sb); d["sides"] = sides; ref = sides[0]
        d["plc"] = {s: (base if s == ref or d["flow"] == "y" else opp) for s in order if s in sides}
        d["pins"] = [c.value() for c in self._pb]
        return d

    def _emit(self, *_):
        self.d = self._collect(); self.changed.emit()

    def value(self) -> dict: return self._collect()


class RobotTypePage(Page):
    """Loại xe: chọn mẫu, kích thước, băng tải (số lượng, hướng, cảm biến, tốc độ), càng nâng, lidar, hồ sơ."""

    def __init__(self, hub: SettingsPage):
        super().__init__(lambda: T("Loại xe"), lambda: 0)
        self.hub, self.saf = hub, hub._emb["safety"]; self.p: dict = {}; self._belts: list[_Belt] = []; self._cols = 0
        self.kind = Seg([], None, h=56, px=17, icons={"b": "rows-3", "f": "forklift"}); self.kind.changed.connect(self._kind)
        self.count = Seg([(str(i), i) for i in range(1, 5)], 2, h=42, px=17); self.count.changed.connect(self._count)
        self.lay_ = Seg([], None, h=42); self.lay_.changed.connect(self._layout)
        self.add(self.kind)
        f = QFrame(); f.setObjectName("V5Card"); v = QVBoxLayout(f); v.setContentsMargins(12, 8, 12, 8); self.view = VehicleView(show_zone=False, dims=True); self.view.setFixedHeight(250); v.addWidget(self.view); self.add(f)
        self.num: dict[str, Stepper] = {}
        def n(key, lo, hi, st, dec, unit):
            w = Stepper(0, lo, hi, st, dec, unit); w.changed.connect(self._num); self.num[key] = w; return w
        self.c_size = self.add(Card(Row("move-horizontal", T("Dài"), control=n("length_m", .3, 10, .05, 2, "m")), Row("move-vertical", T("Rộng"), control=n("width_m", .2, 5, .05, 2, "m"))))
        self.r_cnt, self.r_lay = Row("rows-3", T("Số băng tải"), control=self.count), Row("columns-3", T("Cách xếp"), control=self.lay_)
        self.c_belt = self.add(Card(self.r_cnt, self.r_lay)); self.host = QWidget(); self.bg = QGridLayout(self.host); self.bg.setContentsMargins(0, 0, 0, 0); self.bg.setSpacing(6); self.add(self.host)
        self.note = Label("", 14, "mut", wrap=True); self.add(self.note)
        self.c_fork = self.add(Card(Row("forklift", T("Càng dài"), control=n("fork_length_m", .1, 5, .05, 2, "m")), Row("move-vertical", T("Hai càng rộng"), control=n("fork_width_m", .1, 3, .05, 2, "m")),
                                    Row("package", T("Pallet rộng nhất"), control=n("load_width_m", .1, 3, .05, 2, "m")), Row("ruler", T("Nâng cao nhất"), control=n("max_height_mm", 100, 8000, 50, 0, "mm"))))
        e = Expander("scan-line", "Lidar", T("Số lượng, vị trí, góc quay")); self.e_lid = self.add(e)
        self.lmode = Seg([], None, h=42); self.lmode.changed.connect(self._lidar_mode); e.add(Row("", T("Dữ liệu"), T("Một topic đã gộp, hoặc hai lidar riêng"), self.lmode, sub=True))
        self.topics = {k: Field("", 240) for k in ("lidar1_topic", "lidar2_topic")}
        self._l2: list[Row] = []
        for i, (kx, ky, ka, kt) in enumerate((("lidar_x_m", "lidar_y_m", "lidar_yaw_deg", "lidar1_topic"), ("lidar2_x_m", "lidar2_y_m", "lidar2_yaw_deg", "lidar2_topic"))):
            nm = T("Lidar trước") if i == 0 else T("Lidar sau"); w = QWidget(); h = QHBoxLayout(w); h.setContentsMargins(0, 0, 0, 0); h.setSpacing(6)
            for k, u, st, dec, lo, hi in ((kx, "x", .01, 2, -5, 5), (ky, "y", .01, 2, -2, 2), (ka, "°", 1, 0, -180, 180)):
                s = n(k, lo, hi, st, dec, u); s._m.hide(); s._p.hide(); h.addWidget(s)
            r = e.add(Row("", nm, T("x về đầu xe, y sang trái, góc"), w, sub=True)); t = e.add(Row("", T("Topic {}", nm), "", self.topics[kt], sub=True)); self.topics[kt].editingFinished.connect(self._num); self._l2.append(t)
            if i:
                self._l2.append(r)
        e = Expander("folder", T("Hồ sơ xe"), T("Mỗi mẫu xe một hồ sơ, chép sang xe khác bằng file")); self.e_prof = self.add(e)
        self.prof = Select(); self.prof.setMinimumWidth(230); self.prof.activated.connect(lambda _i: self._switch(self.prof.currentText())); e.add(Row("", T("Đang dùng"), "", self.prof, sub=True)); self.name = Field("", 230); self.name.setMaxLength(60); self.name.textEdited.connect(self._num); e.add(Row("", T("Tên hồ sơ"), "", self.name, sub=True))
        e.add(hub._btns((T("Tạo bản sao"), "copy", "plain", self._dup), (T("Xuất file"), "download", "plain", lambda: self.saf._export_model()), (T("Nhập file"), "upload", "plain", self._import), (T("Xoá"), "trash-2", "danger", self._delete)))
        self.bar = _Apply(); self.layout().addWidget(self.bar); self.bar.save.connect(self.save); self.bar.revert.connect(self.load); self.layout().setContentsMargins(14, 16, 24, 14)
        self.fill = self.load; self._ld = False; self.retranslate(); self.load(); self.end()

    def retranslate(self):
        self.retitle(); self.kind.set_items([(T("Xe băng tải"), "b"), (T("Xe nâng"), "f")]); self.lay_.set_items([(T("Nối tiếp"), "line"), (T("Cạnh nhau"), "side")]); self.lmode.set_items([(T("Đã gộp"), "merged"), (T("Hai lidar"), "dual")])

    # nạp / hiện
    def load(self):
        self.set_profile(RP.active_profile(RP.load_store())); self.bar.dirty(False)
        st = RP.load_store(); self.prof.clear(); self.prof.addItems(list(st["profiles"])); self.prof.setCurrentText(st["active"])

    def set_profile(self, p: dict):
        self._ld = True; self.p = RP.normalize(p); p = self.p; fork = RP.is_forklift(p)
        for k, w in self.num.items():
            w.setValue(p[k])
        for k, w in self.topics.items():
            w.setText(p[k])
        self.name.setText(p["name"]); self.kind.set_value("f" if fork else "b"); self.lmode.set_value(p["lidar_mode"])
        t = p["transfer"]; self.count.set_value(len(t["devices"])); self.lay_.set_value(t["layout"])
        for b in self._belts:
            b.setParent(None); b.deleteLater()
        self._belts = []
        for i, d in enumerate(t["devices"]):
            b = _Belt(d); b.total = len(t["devices"]); b.changed.connect(self._belt_changed); self._belts.append(b)
        self._cols = 0; self._place(); self._ld = False; self._vis(); self.view.set_model(p)

    def _place(self):
        """Hai cột băng tải khi đủ rộng, một cột trên tablet."""
        n = 2 if self.width() > 1060 and len(self._belts) > 1 else 1
        if n == self._cols:
            return
        self._cols = n
        for i, b in enumerate(self._belts):
            self.bg.removeWidget(b); self.bg.addWidget(b, i // n, i % n)
        self.bg.setColumnStretch(0, 1); self.bg.setColumnStretch(1, 1 if n == 2 else 0)

    def resizeEvent(self, e):
        super().resizeEvent(e); self._place()

    def _vis(self):
        fork = RP.is_forklift(self.p); dual = self.p["lidar_mode"] == "dual"
        self.c_fork.setVisible(fork); self.c_belt.setVisible(not fork); self.host.setVisible(not fork); self.r_lay.setVisible(len(self._belts) > 1)
        for r in self._l2:
            r.setVisible(dual)
        n = max((d["sensors"] for d in self.p["transfer"]["devices"]), default=0); self.note.setVisible(not fork and n > RM.MAX_PLC_SENSORS)
        self.note.setText(T("Cảm biến thứ 2 đến gần cuối chỉ để theo dõi trên màn hình. PLC hiện dừng băng theo cảm biến đầu và cuối."))

    def _touch(self):
        self.view.set_model(self.p); self._vis(); self.bar.dirty(True)

    # đổi
    def _num(self, *_):
        if self._ld:
            return
        self.p = RP.normalize(dict(self.p, name=self.name.text() or self.p["name"], **{k: w.value() for k, w in self.num.items()}, **{k: w.text() for k, w in self.topics.items()})); self._touch()

    def _kind(self, v):
        base = dict(self.p)
        base.update(RP.FORKLIFT_PRESET if v == "f" else {"robot_type": "agv", **{k: RP.DEFAULT_PROFILE[k] for k in ("length_m", "width_m")}}); self.set_profile(base); self.bar.dirty(True)

    def _count(self, n):
        self.p["transfer"] = RM.set_belt_count(self._tr(), int(n)); self.set_profile(self.p); self.bar.dirty(True)

    def _layout(self, v):
        t = self._tr(); t["layout"] = v; self.p = RP.normalize(dict(self.p, transfer=t)); self._touch()

    def _lidar_mode(self, v):
        self.p = RP.normalize(dict(self.p, lidar_mode=v)); self._touch()

    def _tr(self) -> dict:
        return {"devices": [b.value() for b in self._belts], "dock": self.p["transfer"]["dock"], "layout": self.p["transfer"]["layout"]}

    def _belt_changed(self):
        if not self._ld:
            self.p = RP.normalize(dict(self.p, transfer=self._tr())); self._touch()

    # lưu / hồ sơ
    def save(self):
        cur = RP.active_profile(RP.load_store()); patch = {k: self.p[k] for k in (*self.num, *self.topics, "name", "robot_type", "lidar_mode", "transfer")}
        if RP.is_forklift(self.p) != RP.is_forklift(cur):
            patch.update({k: self.p[k] for k in ("stop", "slow")})
        self.saf.apply_external(patch); self.load(); self.bar.dirty(False, T("Đã áp dụng cho xe"), "ok")

    def _switch(self, name):
        st = RP.load_store()
        if name in st["profiles"] and name != st["active"]:
            if QMessageBox.question(self, T("Hồ sơ xe"), T("Đổi xe này sang hồ sơ {}? Kích thước và vùng an toàn đổi theo.", name)) == QMessageBox.StandardButton.Yes:
                self.saf._combo.setCurrentText(name); self.saf.apply()
            self.load()

    def _dup(self):
        n, ok = QInputDialog.getText(self, T("Tạo bản sao"), T("Tên hồ sơ mới"), text=f"{self.p['name']} 2")
        if ok and n.strip() and n.strip() not in RP.load_store()["profiles"]:
            self.saf._store = RP.load_store(); q = RP.normalize(dict(self.p, name=n.strip())); self.saf._store["profiles"][q["name"]] = q; self.saf._store["active"] = q["name"]; RP.save_store(self.saf._store); self.saf._load_active(); self.saf.apply(); self.load()

    def _import(self):
        self.saf._import_model()
        if self.saf._dirty and QMessageBox.question(self, T("Nhập file"), T("Dùng hồ sơ {} cho xe này?", self.saf._name.text())) == QMessageBox.StandardButton.Yes:
            self.saf.apply()
        else:
            self.saf._load_active()
        self.load()

    def _delete(self):
        if len(RP.load_store()["profiles"]) <= 1:
            self.hub.toast.emit(T("Phải giữ ít nhất một hồ sơ"), "warn"); return
        if QMessageBox.question(self, T("Xoá"), T("Xoá hồ sơ {}?", self.p["name"])) == QMessageBox.StandardButton.Yes:
            self.saf._delete_profile(); self.saf.apply(); self.load()


# ------------------------------------------------------------------ tiện ích
def _cfg() -> dict:
    try:
        with open(os.path.expanduser("~/.agv_hmi/config.json"), encoding="utf-8") as f:
            d = json.load(f)
        return d if isinstance(d, dict) else {}
    except (OSError, ValueError):
        return {}


def _cfg_save(d: dict):
    p = os.path.expanduser("~/.agv_hmi/config.json"); os.makedirs(os.path.dirname(p), exist_ok=True); t = p + ".tmp"
    with open(t, "w", encoding="utf-8") as f:
        json.dump(d, f, ensure_ascii=False, indent=2)
    os.replace(t, p)


def _ips() -> list[str]:
    try:
        o = subprocess.run(["hostname", "-I"], capture_output=True, text=True, timeout=1).stdout.split()
        return [x for x in o if "." in x and not x.startswith(("127.", "172.17."))][:3]
    except (OSError, subprocess.SubprocessError):
        try:
            return [socket.gethostbyname(socket.gethostname())]
        except OSError:
            return []


_ = Tag
