"""station_page.py (5.5.0) — màn hình CÀI ĐẶT ĐIỂM NHẬN HÀNG: cây mục bên trái, hình ở giữa, thông số của mục đang chọn bên phải.

Trang làm việc trên BẢN NHÁP: chỉ khi bấm Lưu mới ghi vào điểm. NavigationPage giữ danh sách điểm và gửi / nhận lệnh docking.
Màn hình này không tự điều khiển xe. Chạy thử giao cho bộ chạy lộ trình như một lộ trình bình thường.
"""
from __future__ import annotations

import copy
import json
import math
import time

from PyQt6.QtCore import QEvent, QRectF, Qt, QTimer, pyqtSignal
from PyQt6.QtGui import QPainter
from PyQt6.QtWidgets import (QAbstractButton, QFrame, QHBoxLayout, QLineEdit, QMessageBox, QScrollArea, QSizePolicy, QVBoxLayout, QWidget)

from agv_hmi.core import prefs
from agv_hmi.core import robot_model as RM
from agv_hmi.core import station_geom as G
from agv_hmi.core import station_model as SM
from agv_hmi.ui.collapsible import CollapsiblePanel, PanelFit
from agv_hmi.ui.i18n import T
from agv_hmi.ui.station_run import dock_help
from agv_hmi.ui.station_view import StationView
from agv_hmi.ui.v5 import theme as TH
from agv_hmi.ui.v5.fit import fit
from agv_hmi.ui.v5.widgets import Btn, Label, Select, Stepper, Switch, Tag, font, hline

TREE = (("point", 0), ("landmark", 0), ("mirrors", 1), ("qr", 1), ("stop", 0), ("path", 0), ("entry", 1), ("exit", 1), ("load", 0), ("tol", 0), ("trial", 0))
OK, WARN, ERR, OFF, TODO = "ok", "warn", "error", "off", "todo"


def title_of(k: str) -> str:
    return {"point": T("Điểm và hướng"), "landmark": T("Mốc định vị"), "mirrors": T("Tấm phản quang"), "qr": T("Mã QR"), "stop": T("Vị trí dừng so với mốc"),
            "path": T("Đường đi riêng"), "entry": T("Đường vào"), "exit": T("Đường ra"), "load": T("Nhận hàng"), "tol": T("Sai số cho phép"), "trial": T("Chạy thử")}[k]


def kind_name(k: str) -> str:
    return {"straight": T("Đi thẳng"), "arc": T("Đi cung"), "shift": T("Lượn sang bên"), "track": T("Đi thẳng, bám mốc"), "rotate": T("Xoay tại chỗ"), "wait": T("Dừng chờ")}[k]


def problem_text(code: str, a: tuple) -> str:
    v = a[0] if a else 0
    return {
        "qr_no_camera": lambda: T("Chưa khai báo camera nên chưa dùng được mã QR."),
        "mirrors_few": lambda: T("Mới có {} tấm phản quang. Cần ít nhất 2.", v),
        "mirrors_two": lambda: T("Có 2 tấm phản quang thì chạy được, nhưng che mất 1 tấm là xe dừng. Nên gắn 4 tấm, mỗi đầu giá 2."),
        "mirrors_close": lambda: T("Hai tấm phản quang gần nhau dưới 15 cm, xe dễ nhầm."),
        "mirrors_even": lambda: T("Các tấm phản quang cách đều nhau, xe dễ nhận nhầm tấm. Dời một tấm lệch đi 10 cm trở lên."),
        "mirrors_view": lambda: T("Ở chỗ dừng, lidar chỉ nhìn rõ {} tấm phản quang. Gắn thêm tấm ngang tầm hai đầu xe.", v),
        "stop_hits": lambda: T("Chỗ dừng chạm vào giá. Tăng Y."),
        "stop_tight": lambda: T("Thân xe chỉ cách giá {:.0f} mm.", v * 1000),
        "entry_track_last": lambda: T("Đoạn cuối của đường vào phải là Đi thẳng, bám mốc."),
        "entry_track_short": lambda: T("Đoạn bám mốc ngắn hơn 30 cm, xe chưa kịp chỉnh thẳng."),
        "exit_track": lambda: T("Đường ra không dùng đoạn bám mốc."),
        "exit_empty": lambda: T("Đường ra chưa có đoạn nào."),
        "seg_range": lambda: T("Đoạn {} có số ngoài giới hạn.", v),
        "path_hits": lambda: T("Thân xe quẹt vào giá trên đường này."),
        "path_tight": lambda: T("Thân xe chỉ còn cách giá {:.0f} mm trên đường này.", v * 1000),
        "turn_room": lambda: T("Đầu đường này sát giá, xe không quay đầu được ở đó. Bấm Tính lại cho vừa xe."),
        "reverse": lambda: T("Có đoạn chạy lùi. Chỉ dùng khi không có lối đi tới."),
        "tol_tight": lambda: T("Sai số nhỏ hơn khả năng của lidar, xe sẽ phải vào lại nhiều lần."),
        "side_task": lambda: T("Giá đặt ở {}, còn việc băng tải chuyển hàng ở {}.", *a) if len(a) == 2 else "",
        "missing": lambda: T("Trên giá có {} tấm, danh sách mới có {}. Bấm Chạy thử, tấm còn sót sẽ hiện ra để thêm.", *a) if len(a) == 2 else "",
        "no_task": lambda: T("Chưa có việc băng tải. Xe sẽ vào đúng chỗ rồi đi ra."),
    }.get(code, lambda: code)()


# ------------------------------------------------------------------------------------------------ cây
class _Node(QAbstractButton):
    def __init__(self, key: str, sub: int, parent=None):
        super().__init__(parent)
        self.key, self.sub, self.on, self.state, self._h = key, sub, False, OFF, False
        self.setFixedHeight(TH.px(44 if sub else 50)); self.setCursor(Qt.CursorShape.PointingHandCursor); self.setProperty("v5paint", True)

    def put(self, on: bool, state: str):
        if (on, state) != (self.on, self.state):
            self.on, self.state = on, state; self.update()

    def enterEvent(self, _e): self._h = True; self.update()
    def leaveEvent(self, _e): self._h = False; self.update()

    def paintEvent(self, _e):
        p = QPainter(self); p.setRenderHint(QPainter.RenderHint.Antialiasing)
        if self.on or self._h:
            p.setPen(Qt.PenStyle.NoPen); p.setBrush(TH.c("soft" if self.on else "hover")); p.drawRoundedRect(QRectF(self.rect()), 10, 10)
        x = 34 if self.sub else 10; d = 22; y = (self.height() - d) / 2
        bg, fg, mark = {OK: ("oksoft", "ok", "✓"), WARN: ("warnsoft", "warnink", "!"), ERR: ("stopsoft", "stop", "!"), OFF: ("hover", "mut", "–"), TODO: ("hover", "mut", "")}[self.state]
        p.setPen(Qt.PenStyle.NoPen); p.setBrush(TH.c(bg)); p.drawEllipse(QRectF(x, y, d, d))
        p.setPen(TH.c(fg)); p.setFont(font(13, True)); p.drawText(QRectF(x, y, d, d), Qt.AlignmentFlag.AlignCenter, mark)
        p.setPen(TH.c("blue" if self.on else "ink")); p.setFont(font(15 if self.sub else 16, self.on or not self.sub))
        r = QRectF(x + d + 10, 0, self.width() - x - d - 14, self.height())
        p.drawText(r, Qt.AlignmentFlag.AlignVCenter, p.fontMetrics().elidedText(title_of(self.key), Qt.TextElideMode.ElideRight, int(r.width()))); p.end()


class _Pick(QAbstractButton):
    """Một dòng chọn được: gương hoặc đoạn đường."""

    def __init__(self, a: str, b: str, on: bool, dot: str = "", parent=None):
        super().__init__(parent)
        self.a, self.b, self.on, self.dot = a, b, on, dot
        self.setFixedHeight(TH.px(54)); self.setCursor(Qt.CursorShape.PointingHandCursor); self.setProperty("v5paint", True)

    def paintEvent(self, _e):
        p = QPainter(self); p.setRenderHint(QPainter.RenderHint.Antialiasing)
        p.setPen(TH.c("blue" if self.on else "line")); p.setBrush(TH.c("soft" if self.on else "card")); p.drawRoundedRect(QRectF(self.rect()).adjusted(1, 2, -1, -2), 9, 9)
        x = 12
        if self.dot:
            p.setPen(Qt.PenStyle.NoPen); p.setBrush(TH.c(self.dot)); p.drawEllipse(QRectF(x, self.height() / 2 - 5, 10, 10)); x += 20
        w = self.width() - x - 10; h = self.height() / 2
        p.setPen(TH.c("ink")); p.setFont(font(15, True)); p.drawText(QRectF(x, 3, w, h), Qt.AlignmentFlag.AlignVCenter, p.fontMetrics().elidedText(self.a, Qt.TextElideMode.ElideRight, int(w)))
        p.setPen(TH.c("mut")); p.setFont(font(14)); p.drawText(QRectF(x, h - 3, w, h), Qt.AlignmentFlag.AlignVCenter, p.fontMetrics().elidedText(self.b, Qt.TextElideMode.ElideRight, int(w))); p.end()


class StationPage(QWidget):
    dock_cmd = pyqtSignal(str)            # JSON -> /agv/dock/command
    need_dock = pyqtSignal()              # cần chương trình vào giá đang chạy
    saved = pyqtSignal(dict)              # bản sao của điểm đã sửa
    closed = pyqtSignal()
    trial_start = pyqtSignal(list)        # danh sách điểm
    trial_stop = pyqtSignal()
    leave_rack = pyqtSignal(dict)         # 5.5.1

    def __init__(self, parent=None):
        super().__init__(parent)
        self.setProperty("v5paint", True)
        self.wp: dict = {}; self.st: dict | None = None; self.profile: dict = {}
        self.key, self.seg, self.mir = "stop", 0, 0
        self.live: dict = {}; self._live_t = 0.0; self._scan_id = ""; self._note = ("", "mut")
        self.rows: list = []; self.trial_n, self.trial_on, self._ids = 5, False, set()
        self.robot_pose = None; self._dirty = False; self.busy = False           # busy: xe đang chạy lộ trình khác
        self.dock_problem = lambda: ""                                          # "" | "missing" | "crash"
        self._build()
        self._tick = QTimer(self); self._tick.setInterval(1000); self._tick.timeout.connect(self._watch)
        TH.bus.changed.connect(self._restyle)

    # ---------------------------------------------------------------- khung
    def _build(self):
        v = QVBoxLayout(self); v.setContentsMargins(0, 0, 0, 0); v.setSpacing(0)
        head = QWidget(); head.setObjectName("V5StnHead"); h = QHBoxLayout(head); h.setContentsMargins(10, 8, 14, 8); h.setSpacing(10)
        self._back = Btn("", "chevron-left", "flat", 46); self._back.setFixedWidth(46); self._back.clicked.connect(self.leave)
        self._title = Label("", 20, bold=True); self._title.setMinimumWidth(80)
        self._state = Tag("", "info")
        self._cancel = Btn(T("Huỷ"), "", "plain", 46); self._cancel.clicked.connect(self.leave)
        self._save = Btn(T("Lưu điểm"), "check", "primary", 46); self._save.clicked.connect(self.save)
        h.addWidget(self._back); h.addWidget(self._title, 1); h.addWidget(self._state); h.addWidget(self._cancel); h.addWidget(self._save)
        v.addWidget(head); v.addWidget(hline())
        b = QHBoxLayout(); b.setContentsMargins(0, 0, 0, 0); b.setSpacing(0)
        tree = QWidget(); tree.setObjectName("Panel"); tl = QVBoxLayout(tree); tl.setContentsMargins(8, 10, 8, 10); tl.setSpacing(2)
        self._nodes = {}
        for k, sub in TREE:
            n = _Node(k, sub); n.clicked.connect(lambda _=False, q=k: self.open_section(q)); self._nodes[k] = n; tl.addWidget(n)
        tl.addStretch(1)
        self._tree = CollapsiblePanel(tree, 262, "left", "station.tree"); self._tree.DRAG_MIN = 200
        mid = QWidget(); ml = QVBoxLayout(mid); ml.setContentsMargins(6, 12, 6, 10); ml.setSpacing(8)
        self.view = StationView(); self.view.dragged.connect(self._on_drag); self.view.drag_done.connect(self._fill); self.view.mirror_picked.connect(self._pick_mirror)
        ml.addWidget(self.view, 1)
        self._livebar = Label("", 15, "mut", wrap=True); self._livebar.setMinimumHeight(TH.px(15) * 3); self._livebar.setAlignment(Qt.AlignmentFlag.AlignTop)
        self._out = Btn(T("Ra khỏi giá"), "log-out", "plain", 46, 15); self._out.clicked.connect(self._leave); self._out.hide(); self._leaving = False      # 5.5.1
        lb = QHBoxLayout(); lb.setSpacing(10); lb.addWidget(self._livebar, 1); lb.addWidget(self._out, 0, Qt.AlignmentFlag.AlignTop); ml.addLayout(lb)
        self._panel_w = QWidget(); self._panel_w.setObjectName("Panel"); pl = QVBoxLayout(self._panel_w); pl.setContentsMargins(0, 0, 0, 0)
        self._scroll = QScrollArea(); self._scroll.setWidgetResizable(True); self._scroll.setFrameShape(QFrame.Shape.NoFrame)
        self._scroll.setHorizontalScrollBarPolicy(Qt.ScrollBarPolicy.ScrollBarAlwaysOff); pl.addWidget(self._scroll)
        self._panel = CollapsiblePanel(self._panel_w, 384, "right", "station.panel"); self._panel.DRAG_MIN = 330
        b.addWidget(self._tree); b.addWidget(mid, 1); b.addWidget(self._panel); v.addLayout(b, 1)
        self._fitp = PanelFit(self, self._panel, self._tree, middle=300, right_min=330, left_min=200)

    def paintEvent(self, _e):
        p = QPainter(self); p.fillRect(self.rect(), TH.c("bg")); p.end()

    def _restyle(self):
        try:
            if self.st is not None and self.isVisible():
                self._fill()
        except RuntimeError:
            pass

    # ---------------------------------------------------------------- mở / đóng
    def open_for(self, wp: dict, yaw: float, title: str, profile: dict, map_path: str = "", tasks_ok: bool = True):
        self.wp, self.profile, self._name0 = copy.deepcopy(wp), profile or {}, title
        self.st = SM.load(self.wp, yaw, self.profile)
        self._new = not isinstance(wp.get("station"), dict)
        self.extra = []
        self.rows, self.trial_on, self._ids, self.live, self._dirty, self.seg, self.mir = [], False, set(), {}, False, 0, 0
        self._note = ("", "mut"); self.view.map_path = map_path
        self.view.set_station(self.st, self.profile); self.view.set_live({})
        self.open_section("mirrors" if self._new else "stop")
        self.need_dock.emit(); self._watch(); self._tick.start()

    def is_open(self) -> bool: return self._tick.isActive()

    def leave(self):
        if self.trial_on:
            self._stop_trial()
        if self._dirty and not self._ask(T("Bỏ các thay đổi chưa lưu?")):
            return
        self._shut()

    def _ask(self, text: str) -> bool:
        return QMessageBox.question(self, title_of(self.key), text) == QMessageBox.StandardButton.Yes

    def _shut(self):
        self._tick.stop(); self.dock_cmd.emit(json.dumps({"cmd": "watch", "station": None})); self.closed.emit()

    def save(self):
        if self.trial_on:
            return
        SM.store(self.wp, self.st, self.profile)
        self._dirty = False
        self.saved.emit(copy.deepcopy(self.wp)); self._shut()

    # ---------------------------------------------------------------- trạng thái từng mục
    def issues(self) -> dict:
        out: dict = {k: [] for k, _ in TREE}
        for sec, lvl, code, a in SM.problems(self.st, self.profile):
            out.setdefault(sec, []).append((lvl, code, a))
        L = self.st["landmark"]; n = int(L.get("count") or 0)
        if L["type"] == "reflectors" and n > len(L["points"]):
            out["mirrors"].append((WARN, "missing", (n, len(L["points"]))))
        conv = [t for t in self.wp.get("tasks") or [] if t.get("type") == "conveyor"]
        if not conv:
            out["load"].append((WARN, "no_task", ()))
        for t in conv:
            if t.get("side") and t["side"] != self.st["side"]:
                out["load"].append((ERR, "side_task", (str(RM.SIDE_VI[self.st["side"]]).lower(), str(RM.SIDE_VI.get(t["side"], t["side"])).lower()))); break
        return out

    def states(self) -> dict:
        iss = self.issues(); typ = self.st["landmark"]["type"]
        lv = lambda k: ERR if any(i[0] == ERR for i in iss[k]) else WARN if iss[k] else OK  # noqa: E731
        s = {k: lv(k) for k, _ in TREE}
        s["mirrors"] = lv("mirrors") if typ == "reflectors" else OFF
        s["qr"] = lv("qr") if typ == "qr" else OFF
        worst = lambda *k: next((x for x in (ERR, WARN) if any(s[q] == x for q in k)), OK)  # noqa: E731
        s["landmark"], s["path"] = worst("mirrors", "qr"), worst("entry", "exit")
        if not any(t.get("type") == "conveyor" for t in self.wp.get("tasks") or []):
            s["load"] = TODO
        t = SM.trial_summary(self.rows, self.st["tol"]) if self.rows else self.st.get("trial")
        s["trial"] = TODO if not t else OK if t.get("pass") else WARN
        return s

    def can_run(self) -> bool:
        return not SM.errors(self.st, self.profile)

    def _refresh(self):
        """Cập nhật dấu trên cây, hình và nhãn trạng thái, không dựng lại cột phải."""
        s = self.states()
        for k, n in self._nodes.items():
            n.put(k == self.key, s[k])
        self._title.setText(T("{}: cài đặt nhận hàng", self.wp.get("name") or self._name0))
        n = sum(1 for k, _ in TREE if s[k] == ERR and k not in ("landmark", "path"))
        self._state.set(T("Đang tắt, xe chạy kiểu cũ") if not self.st.get("use", True) else T("Chạy được") if not n else T("Còn {} mục phải sửa", n),
                        "off" if not self.st.get("use", True) else "ok" if not n else "warn")
        self._save.setEnabled(not self.trial_on); self.view.update()

    def open_section(self, key: str):
        self.key = key; self._note = ("", "mut")
        self.view.set_section(key); self._fill()

    # ---------------------------------------------------------------- cột phải
    def _fill(self):
        if self.st is None:
            return
        w = QWidget(); self._l = QVBoxLayout(w); self._l.setContentsMargins(16, 16, 16, 18); self._l.setSpacing(12)
        self._l.addWidget(Label(title_of(self.key), 20, bold=True, wrap=True))
        getattr(self, "_p_" + self.key)()
        for lvl, code, a in self.issues().get(self.key, []):
            self._l.addWidget(self._warn(problem_text(code, a), lvl == ERR))
        if self._note[0]:
            self._l.addWidget(Label(self._note[0], 15, self._note[1], wrap=True))
        self._l.addStretch(1)
        pos = self._scroll.verticalScrollBar().value()
        old = self._scroll.takeWidget()
        self._scroll.setWidget(w); self._scroll.verticalScrollBar().setValue(pos)
        if old is not None:
            old.deleteLater()
        self.view.sel_seg = self.seg if self.key in ("entry", "exit") else -1
        self.view.sel_mirror = self.mir if self.key == "mirrors" else -1
        self._refresh()

    def _say(self, text: str, tok: str = "mut"):
        self._note = (text, tok)

    def _changed(self, rebuild: bool = False):
        self._dirty = True; self._note = ("", "mut")
        self.st.pop("trial", None); self.rows = []
        self.view.set_station(self.st, self.profile)
        # dựng lại sau khi nút vừa bấm xử lý xong sự kiện
        QTimer.singleShot(0, self._fill) if rebuild else (self._refresh(), self._later.start(450))

    @property
    def _later(self) -> QTimer:
        t = getattr(self, "_lt", None)
        if t is None:
            t = self._lt = QTimer(self); t.setSingleShot(True); t.timeout.connect(self._late)
        return t

    def _late(self):
        """Gõ số xong mới cập nhật dòng cảnh báo; đang giữ nút hoặc đang gõ dở thì chờ."""
        f = self.focusWidget()
        if self.view._grab is not None or any(b.isDown() for b in self._scroll.findChildren(QAbstractButton)) or isinstance(f, QLineEdit):
            self._later.start(450) if not isinstance(f, QLineEdit) else None
            return
        self._fill()

    def _text(self, t: str, tok: str = "mut"):
        l = Label(t, 15, tok, wrap=True); self._l.addWidget(l); return l

    def _warn(self, text: str, err: bool) -> QWidget:
        l = Label(text, 15, "stop" if err else "warnink", wrap=True)
        TH.raw_css(l, f"color:{TH.css('stop' if err else 'warnink')};background:{TH.css('stopsoft' if err else 'warnsoft')};border-radius:9px;padding:9px 12px;font-size:{TH.px(15)}px;")
        return l

    def _row(self, title: str, tip: str, ctl: QWidget, lay=None):
        w = QWidget(); h = QHBoxLayout(w); h.setContentsMargins(0, 0, 0, 0); h.setSpacing(8)
        c = QVBoxLayout(); c.setSpacing(0); c.addWidget(Label(title, 15, bold=True, wrap=True))
        if tip:
            c.addWidget(Label(tip, 14, "mut", wrap=True))
        h.addLayout(c, 1); h.addWidget(ctl, 0, Qt.AlignmentFlag.AlignVCenter); (lay or self._l).addWidget(w); return ctl

    def _num(self, title, tip, val, lo, hi, step, dec, unit, put):
        s = Stepper(val, lo, hi, step, dec, unit); s.box.setMinimumWidth(TH.px(60)); s.box.setFixedWidth(TH.px(100))

        def go(v):
            put(v); self._changed()
        s.changed.connect(go); return self._row(title, tip, s)

    @staticmethod
    def _flex(*bs):
        """Nút trong một hàng: co chữ lại khi khung hẹp thay vì đẩy khung rộng ra."""
        for b in bs:
            b.setSizePolicy(QSizePolicy.Policy.Expanding, QSizePolicy.Policy.Fixed)

    def _button(self, text, icon, kind, fn, on=True):
        b = Btn(text, icon, kind, 48, 15); self._flex(b); b.setEnabled(bool(on)); b.clicked.connect(lambda _=False: fn()); self._l.addWidget(b); return b

    # 1. Điểm và hướng
    def _p_point(self):
        self._text(T("Chỗ xe đỗ trên bản đồ. Nav2 chỉ đưa xe tới điểm chờ, đoạn cuối xe chạy theo mốc."))
        e = QLineEdit(str(self.wp.get("name", "") or "")); e.setMaxLength(40); e.setMinimumHeight(42); e.setPlaceholderText(self._name0)

        def name(t):
            self.wp["name"] = t.strip(); self.wp.pop("station_id", None); self._dirty = True; self._refresh()
        e.textEdited.connect(name); self._l.addWidget(Label(T("Tên điểm"), 15, bold=True)); self._l.addWidget(e)
        x, y, a = SM.stop_on_map(self.st)

        def put(i):
            def f(v):
                q = list(SM.stop_on_map(self.st)); q[i] = math.radians(v) if i == 2 else v; SM.place(self.st, *q)
            return f
        self._num("X", T("trên bản đồ"), x, -9999, 9999, .05, 3, "m", put(0))
        self._num("Y", T("trên bản đồ"), y, -9999, 9999, .05, 3, "m", put(1))
        self._num(T("Hướng xe"), T("0° nhìn sang phải, 90° nhìn lên"), math.degrees(a), -180, 180, 1, 1, "°", put(2)).box.setWrapping(True)
        self._button(T("Lấy theo chỗ xe đang đứng"), "crosshair", "plain", self._here_map, self.robot_pose is not None)
        s = Switch(self.st.get("use", True))

        def use(on):
            self.st["use"] = bool(on); self._changed()
        s.toggled.connect(use); self._row(T("Dùng cài đặt này"), T("Tắt thì xe tới điểm như trước, không theo mốc"), s)
        a = Switch(prefs.get("station_auto_open") is not False); a.toggled.connect(lambda on: prefs.set("station_auto_open", bool(on)))
        self._row(T("Tự mở màn hình này"), T("khi đặt một điểm làm việc mới"), a)

    def _here_map(self):
        SM.place(self.st, *self.robot_pose); self._changed(True)

    # 2. Mốc
    def _p_landmark(self):
        L = self.st["landmark"]
        self._text(T("Khi vào giá, xe đo vị trí của mình theo mốc này chứ không theo bản đồ."))
        self._l.addWidget(Label(T("Loại mốc"), 15, bold=True))
        s = Select([(T("Tấm phản quang"), "reflectors"), (T("Mặt giá phẳng, không dán tấm"), "surface"), (T("Mã QR, cần camera"), "qr")], L["type"])

        def typ(_i):
            L["type"] = s.value(); self._changed(True)
        s.currentIndexChanged.connect(typ); self._l.addWidget(s)
        if L["type"] == "surface":
            self._num(T("Nửa bề rộng mặt giá"), T("từ giữa giá ra mép"), float(L["half_width_m"]) * 1000, 200, 5000, 50, 0, "mm", lambda v: L.update(half_width_m=v / 1000))
            self._text(T("Mặt phẳng chỉ cho biết khoảng cách và góc. Vị trí dọc theo giá lấy từ bản đồ nên kém chính xác hơn tấm phản quang."), "warnink")
        self._l.addWidget(Label(T("Giá nằm phía nào của xe"), 15, bold=True))
        d = Select([(str(RM.SIDE_VI[k]), k) for k in ("left", "right", "front", "rear")], self.st["side"])

        def side(_i):
            self.st = SM.set_side(self.st, d.value(), self.profile); self._changed(True)
        d.currentIndexChanged.connect(side); self._l.addWidget(d)
        if L["type"] == "reflectors":
            self._button(T("Mở danh sách tấm phản quang"), "chevron-right", "plain", lambda: self.open_section("mirrors"))

    def _p_mirrors(self):
        L = self.st["landmark"]; P = L["points"]
        if L["type"] != "reflectors":
            self._text(T("Điểm này đang dùng loại mốc khác. Đổi ở mục Mốc định vị.")); return
        self._text(T("Lái xe vào ĐÚNG chỗ nhận hàng rồi bấm quét. Xe ghi lại tấm phản quang và chỗ đang đứng."))
        self._button(T("Đang quét…") if self._scan_id else T("Quét tấm quanh xe"), "radar", "primary", self.scan, not self._scan_id and not self.trial_on)
        seen = set(self.live.get("seen") or [])
        for i, m in enumerate(P):
            b = _Pick(f"{m['id']}   {float(m['x']) * 1000:+.0f} mm", T("lidar đang thấy") if m["id"] in seen else T("lidar chưa thấy lúc này"), i == self.mir, "ok" if m["id"] in seen else "shade")
            b.clicked.connect(lambda _=False, k=i: self._pick_mirror(k)); self._l.addWidget(b)
        self._p_extra()
        if 0 <= self.mir < len(P):
            m = P[self.mir]
            self._num(T("{} dọc theo giá", m["id"]), T("+ là sang phải"), float(m["x"]) * 1000, -5000, 5000, 5, 0, "mm", lambda v: m.update(x=v / 1000))
            self._num(T("{} vào trong giá", m["id"]), T("0 là ngang mặt giá"), float(m.get("y", 0)) * 1000, -500, 500, 5, 0, "mm", lambda v: m.update(y=v / 1000))
        h = QHBoxLayout(); h.setSpacing(8)
        a, r = Btn(T("Thêm tấm"), "plus", "plain", 46, 15), Btn(T("Bỏ tấm này"), "trash-2", "danger", 46, 15)
        self._flex(a, r); a.clicked.connect(self._add_mirror); r.setEnabled(0 <= self.mir < len(P)); r.clicked.connect(self._del_mirror); h.addWidget(a); h.addWidget(r); self._l.addLayout(h)
        self._num(T("Số tấm đã dán"), T("0 là không kiểm"), int(L.get("count") or 0), 0, 12, 1, 0, T("tấm"), lambda v: L.update(count=int(v)))
        self._num(T("Bề rộng tấm"), "", float(L["width_m"]) * 1000, 20, 300, 5, 0, "mm", lambda v: L.update(width_m=v / 1000))
        self._num(T("Sáng hơn xung quanh"), T("số lần, để nhận ra tấm"), float(L["ratio"]), 1.2, 20, .2, 1, "×", lambda v: L.update(ratio=v))

    def _p_extra(self):
        """5.5.1: tấm xe thấy trên mặt giá mà danh sách chưa có."""
        if not self.extra or self.st["landmark"]["type"] != "reflectors":
            return
        self._l.addWidget(self._warn(T("Xe còn thấy {} tấm chưa có trong danh sách: {} mm.", len(self.extra), ", ".join(f"{e[0] * 1000:+.0f}" for e in self.extra)), False))
        self._button(T("Thêm vào danh sách"), "plus", "primary", self._add_extra, not self.trial_on)

    def _add_extra(self):
        n = SM.add_points(self.st, self.extra); self.extra = []
        self._changed(True); self._say(T("Đã thêm {} tấm.", n), "ok")

    def _leave(self):
        self.leave_rack.emit(copy.deepcopy(self.st))

    def set_leaving(self, on: bool):
        self._leaving = bool(on); self._out_check()

    def _out_check(self):
        """Nút Ra khỏi giá: chỉ hiện khi xe đang sát giá này và không chạy lộ trình."""
        p = self.live.get("pose") if self.live.get("measured") else None
        if p is None and self.robot_pose is not None and self.st is not None:
            p = G.compose(G.inverse(tuple(self.st["map"])), self.robot_pose)
        hl, hw = SM.body_of(self.profile)
        on = self._leaving or (p is not None and self.st is not None and not self.trial_on and not self.busy and bool(self.st["exit"])
                               and G.inside(self.st, p, hl, hw) and G.leave_at(self.st, p) is not None)
        self._out.setText(T("Dừng ra khỏi giá") if self._leaving else T("Ra khỏi giá")); self._out.setVisible(on)

    def _pick_mirror(self, i: int):
        self.mir = i; QTimer.singleShot(0, self._fill)

    def _add_mirror(self):
        P = self.st["landmark"]["points"]; used = {m["id"] for m in P}
        k = next(i for i in range(1, 99) if f"M{i}" not in used); x = max([float(m["x"]) for m in P], default=-1.0) + (.35 if P else 0.0)
        P.append({"id": f"M{k}", "x": round(x, 3), "y": 0.0}); self.mir = len(P) - 1; self._changed(True)

    def _del_mirror(self):
        P = self.st["landmark"]["points"]
        if 0 <= self.mir < len(P):
            P.pop(self.mir); self.mir = max(0, self.mir - 1); self._changed(True)

    def _p_qr(self):
        self._text(T("Camera đọc mã dán trên giá hoặc dưới sàn. Phần này để sẵn chỗ, chưa chạy được."))
        self._text(T("Cần biết loại camera và chỗ lắp trên xe rồi mới làm tiếp."))

    # 3. Vị trí dừng
    def _p_stop(self):
        s = self.st["stop"]
        self._text(T("Tâm xe cách gốc đo (chấm đỏ trên mặt giá) bao nhiêu khi nhận hàng. Kéo xe trên hình hoặc nhập số."))
        self._sx = self._num(T("X, dọc theo giá"), T("+ là sang phải"), float(s["x_m"]) * 1000, -3000, 3000, 1, 0, "mm", lambda v: self._put_stop(x=v))
        self._sy = self._num(T("Y, cách mặt giá"), T("tính tới tâm xe"), float(s["dist_m"]) * 1000, 50, 5000, 1, 0, "mm", lambda v: self._put_stop(d=v))
        self._sa = self._num(T("Góc quay"), T("0° là thẳng với giá"), float(s["yaw_deg"]), -30, 30, .1, 1, "°", lambda v: self._put_stop(a=v))
        ok = bool(self.live.get("measured"))
        self._button(T("Lấy theo chỗ xe đang đứng"), "crosshair", "primary", self._here_live, ok and not self.trial_on)
        self._text(T("Lái xe vào đúng chỗ bằng tay, bấm nút trên, rồi chỉnh thêm vài mm nếu cần.") if ok else
                   T("Nút trên bật khi lidar đang thấy ít nhất 2 tấm phản quang đã khai báo."))

    def _put_stop(self, x=None, d=None, a=None):
        s = self.st["stop"]
        if x is not None: s["x_m"] = round(x / 1000, 4)
        if d is not None: s["dist_m"] = round(d / 1000, 4)
        if a is not None: s["yaw_deg"] = round(a, 2)

    def _on_drag(self, x, d):
        if self.trial_on:
            return
        self.st["stop"].update(x_m=round(x, 4), dist_m=round(d, 4)); self._dirty = True; self.st.pop("trial", None); self.rows = []
        for w, v in ((getattr(self, "_sx", None), x), (getattr(self, "_sy", None), d)):
            try:
                w.box.blockSignals(True); w.setValue(v * 1000); w.box.blockSignals(False)
            except (RuntimeError, AttributeError):
                pass
        self._refresh()

    def _here_live(self):
        SM.apply_live(self.st, self.live["pose"]); self._changed(True)

    # 4. Đường đi
    def _p_path(self):
        self._text(T("Đoạn cuối vào giá chạy theo đường này, không để Nav2 tự tìm. Gặp vật cản thì xe dừng và chờ."))
        for k in ("entry", "exit"):
            n = len(self.st[k]); L = sum(G.seg_length(s) for s in self.st[k])
            b = _Pick(title_of(k), T("{} đoạn, dài {:.2f} m", n, L), False); b.clicked.connect(lambda _=False, q=k: self.open_section(q)); self._l.addWidget(b)
        self._l.addWidget(Label(T("Kiểu vào dựng sẵn"), 15, bold=True))
        side = self.st["side"] in ("left", "right")
        for k, t in (("straight", T("Chạy thẳng dọc giá") if side else T("Đi thẳng vào giá")), ("curve", T("Lượn từ làn ngoài vào sát giá"))):
            if k == "curve" and not side:
                continue
            self._button(t, "route", "plain", lambda q=k: self._preset(q))

    def _preset(self, k):
        self.st = SM.preset_entry(self.st, k, *SM.body_of(self.profile)); self.seg = 0; self._changed(True)

    def _p_entry(self): self._segs("entry", T("Từ điểm chờ vào chỗ dừng, chạy lần lượt từng đoạn. Đoạn cuối luôn là bám mốc."))
    def _p_exit(self): self._segs("exit", T("Chạy sau khi nhận xong hàng, rồi Nav2 đi tiếp tới điểm kế."))

    @staticmethod
    def seg_text(s: dict) -> str:
        k = s["kind"]; v = f"{float(s.get('speed', .1)):.2f} m/s"
        t = {"straight": lambda: f"{float(s.get('dist', 0)):.2f} m, {v}", "track": lambda: f"{float(s.get('dist', 0)):.2f} m, {v}",
             "arc": lambda: T("bán kính {:.2f} m, {:+.0f}°, {}", float(s.get("radius", 1)), float(s.get("angle", 0)), v),
             "shift": lambda: T("tới {:.2f} m, sang bên {:+.2f} m, {}", float(s.get("length", 1)), float(s.get("side", 0)), v),
             "rotate": lambda: f"{float(s.get('angle', 0)):+.0f}°", "wait": lambda: T("tới khi giá sẵn sàng") if s.get("ready") else T("{:.0f} giây", float(s.get("seconds", 0)))}[k]()
        return t + (", " + T("lùi") if s.get("reverse") else "")

    def _segs(self, key: str, intro: str):
        S = self.st[key]; self.seg = max(0, min(self.seg, len(S) - 1)); self._text(intro)
        for i, s in enumerate(S):
            b = _Pick(f"{i + 1}. {kind_name(s['kind'])}", self.seg_text(s), i == self.seg, "ok" if s["kind"] == "track" else "")
            b.clicked.connect(lambda _=False, k=i: self._pick_seg(k)); self._l.addWidget(b)
        if S:
            s = S[self.seg]; k = s["kind"]
            up = lambda f, m=1.0: (lambda v: s.update({f: round(v / m, 4)}))  # noqa: E731
            if k in ("straight", "track"):
                self._num(T("Quãng đường"), "", float(s.get("dist", .5)), .05, 5, .05, 2, "m", up("dist"))
            if k == "arc":
                self._num(T("Bán kính"), "", float(s.get("radius", 1)), .4, 10, .1, 2, "m", up("radius"))
            if k in ("arc", "rotate"):
                self._num(T("Góc quay"), T("+ là quay trái"), float(s.get("angle", 0)), -180, 180, 5, 0, "°", up("angle"))
            if k == "shift":
                self._num(T("Đi tới"), "", float(s.get("length", 1.5)), .4, 5, .1, 2, "m", up("length"))
                self._num(T("Sang bên"), T("+ là sang trái"), float(s.get("side", 0)), -2, 2, .05, 2, "m", up("side"))
            if k in G.MOVES:
                self._num(T("Tốc độ"), "", float(s.get("speed", .1)), .02, G.V_TRACK_MAX if k == "track" else G.V_MAX, .01, 2, "m/s", up("speed"))
                r = Switch(bool(s.get("reverse")))

                def rev(on):
                    s["reverse"] = bool(on); self._changed(True)
                r.toggled.connect(rev); self._row(T("Chạy lùi"), T("chỉ khi không có lối tới"), r)
            if k == "wait":
                w = Switch(bool(s.get("ready")))

                def rdy(on):
                    s["ready"] = bool(on); self._changed(True)
                w.toggled.connect(rdy); self._row(T("Chờ giá báo sẵn sàng"), T("tín hiệu PIO"), w)
                if not s.get("ready"):
                    self._num(T("Thời gian"), "", float(s.get("seconds", 1)), 0, 120, 1, 0, T("giây"), up("seconds"))
            h = QHBoxLayout(); h.setSpacing(8)
            for ic, d in (("chevron-up", -1), ("chevron-down", 1)):
                b = Btn("", ic, "plain", 46); b.setEnabled(0 <= self.seg + d < len(S)); b.clicked.connect(lambda _=False, q=d: self._move_seg(key, q)); h.addWidget(b, 1)
            b = Btn(T("Xoá đoạn"), "trash-2", "danger", 46, 15); self._flex(b); b.clicked.connect(lambda _=False: self._del_seg(key)); h.addWidget(b, 2); self._l.addLayout(h)
        self._l.addWidget(Label(T("Thêm đoạn"), 15, bold=True))
        h = QHBoxLayout(); h.setSpacing(8)
        c = Select([(kind_name(k), k) for k in (("straight", "arc", "shift", "rotate", "wait") + (("track",) if key == "entry" and not any(s["kind"] == "track" for s in S) else ()))])
        b = Btn(T("Thêm"), "plus", "plain", 46, 15); b.clicked.connect(lambda _=False: self._add_seg(key, c.value())); h.addWidget(c, 1); h.addWidget(b); self._l.addLayout(h)
        self._button(T("Tính lại cho vừa xe"), "ruler", "plain", self._refit)

    def _pick_seg(self, i): self.seg = i; QTimer.singleShot(0, self._fill)

    def _add_seg(self, key, kind):
        d = {"straight": dict(dist=.5, speed=.15), "track": dict(dist=.8, speed=.08), "arc": dict(radius=1.0, angle=45.0, speed=.15), "shift": dict(length=1.5, side=.4, speed=.15),
             "rotate": dict(angle=90.0, speed=.3), "wait": dict(seconds=2.0)}[kind]
        S = self.st[key]; at = len(S) - 1 if key == "entry" and S and S[-1]["kind"] == "track" else len(S)      # bám mốc luôn đứng cuối
        S.insert(at, {"kind": kind, **d}); self.seg = at; self._changed(True)

    def _del_seg(self, key):
        self.st[key].pop(self.seg); self.seg = max(0, self.seg - 1); self._changed(True)

    def _move_seg(self, key, d):
        S = self.st[key]; j = self.seg + d
        if 0 <= j < len(S):
            S[self.seg], S[j] = S[j], S[self.seg]; self.seg = j; self._changed(True)

    def _refit(self):
        self.st = G.fit_paths(self.st, *SM.body_of(self.profile)); self._changed(True)

    # 5. Nhận hàng
    def _p_load(self):
        from agv_hmi.ui.task_editor import TaskEditor
        self._text(T("Băng tải chỉ chạy khi xe đã dừng đúng chỗ."))
        t = TaskEditor(); t.set_robot_type(self.profile.get("robot_type", "agv")); t.hide_docking(); t.load_tasks(copy.deepcopy(self.wp.get("tasks") or []))

        def put(tasks):
            self.wp["tasks"] = copy.deepcopy(tasks); self._dirty = True; self._refresh()
        fit(t); t._task_list.setFixedHeight(TH.px(150)); [b.setMinimumWidth(TH.px(130)) for b in (t._add_btn, t._del_btn, t._up_btn, t._dn_btn)]; t._task_list.setCurrentRow(0 if self.wp.get("tasks") else -1)
        t.tasks_changed.connect(put); self._l.addWidget(t); self._tasks = t
        s = Switch(self.st.get("require_ready", False))

        def rdy(on):
            self.st["require_ready"] = bool(on); self._changed()
        s.toggled.connect(rdy); self._row(T("Chờ giá báo sẵn sàng"), T("tín hiệu PIO, trước khi vào"), s)

    # 6. Sai số
    def _p_tol(self):
        t = self.st["tol"]
        self._text(T("Lệch quá mức này thì xe vào lại. Hết số lần mà vẫn lệch thì dừng và báo người."))
        for k, a, b, lo, hi, st, dc, u in (("x_mm", T("Dọc theo giá"), "", 1, 100, 1, 0, "mm"), ("y_mm", T("Khoảng cách tới giá"), "", 1, 100, 1, 0, "mm"), ("yaw_deg", T("Góc"), "", .1, 5, .1, 1, "°"),
                                           ("retries", T("Số lần vào lại"), T("0 là không bao giờ lùi ra"), 0, 5, 1, 0, "")):
            self._num(a, b, float(t[k]), lo, hi, st, dc, u, lambda v, q=k: t.update({q: int(v) if q == "retries" else v}))
        self._text(T("Mỗi lần vào lại, xe lùi 0,5 đến 0,8 m trong khu vực giá rồi chạy vào lại."))

    # 7. Chạy thử
    def _p_trial(self):
        self._text(T("Xe tự vào và ra nhiều lần, HMI ghi độ lệch từng lần. Băng tải không chạy."))
        n = Stepper(self.trial_n, 1, 20, 1, 0, T("lần"))
        n.changed.connect(lambda v: setattr(self, "trial_n", int(v))); n.setEnabled(not self.trial_on); self._row(T("Số lần"), "", n)
        if self.trial_on:
            self._button(T("Dừng chạy thử"), "square", "danger", self._stop_trial)
        else:
            self._button(T("Chạy thử"), "play", "primary", self._start_trial, self.can_run() and not self.busy)
            if not self.can_run():
                self._text(T("Sửa các mục có dấu chấm than trước."), "stop")
            elif self.busy:
                self._text(T("Xe đang chạy lộ trình khác."), "stop")
        old = self.st.get("trial") if not self.rows else None
        for i, r in enumerate(self.rows):
            self._l.addWidget(_Pick(T("Lần {}", i + 1), f"X {r['x_mm']:+.1f}, Y {r['y_mm']:+.1f} mm, {r['yaw_deg']:+.2f}°" if r else T("Không vào được"), False, "ok" if r else "stop"))
        if self.trial_on:
            self._text(T("Đang chạy lần {} trên {}.", min(len(self.rows) + 1, self.trial_n), self.trial_n), "blue"); return
        if self.rows or old:
            s = SM.trial_summary(self.rows, self.st["tol"]) if self.rows else old
            if s.get("ok"):
                self._text(T("{} trên {} lần đạt. Lệch lớn nhất: X {:+.1f}, Y {:+.1f} mm, góc {:+.2f}°.", s["ok"], s["n"], s["x_mm"][0], s["y_mm"][0], s["yaw_deg"][0]), "ok" if s["pass"] else "warnink")
            else:
                self._text(T("Không lần nào vào được. Xem lại tấm phản quang và đường vào."), "stop")
            self._p_extra()
            if s.get("bias") and self.rows:
                b = s["bias"]; txt = ", ".join(f"{k} {b[q]:+.1f} mm" for k, q in (("X", "x_mm"), ("Y", "y_mm")) if q in b)
                self._text(T("Các lần lệch đều về một phía. Bù {} thì đúng hơn.", txt), "ink")
                self._button(T("Áp dụng số bù"), "check", "plain", lambda: self._apply_bias(b))
        self._text(T("Số này là do lidar của xe tự đo. Vẫn cần đo tay giữa băng tải xe và giá để chỉnh X, Y lần cuối."))

    def _apply_bias(self, b):
        SM.shift_stop(self.st, b.get("x_mm", 0) / 1000, -b.get("y_mm", 0) / 1000); self._changed(True)

    def _start_trial(self):
        if not self.can_run() or self.busy or not self._ask(T("Xe sẽ tự chạy {} lần ở điểm này. Khu vực quanh giá đã trống người chưa?", self.trial_n)):
            return
        self.rows, self._ids, self.trial_on = [], set(), True; self._note = ("", "mut")
        self.trial_start.emit(SM.trial_waypoints(self.wp, self.st, self.trial_n, self.profile)); self._fill()

    def _stop_trial(self):
        self.trial_stop.emit(); self._end_trial()

    def _end_trial(self):
        if not self.trial_on:
            return
        self.trial_on = False
        if self.rows:
            self.st["trial"] = SM.trial_summary(self.rows, self.st["tol"]); self._dirty = True
        QTimer.singleShot(0, self._fill)

    def on_mission_running(self, on: bool):
        """Bộ chạy lộ trình bắt đầu / kết thúc."""
        self.busy = bool(on) and not self.trial_on
        if not on and self.trial_on:
            self._end_trial()
        elif self.isVisible() and self.key == "trial":
            QTimer.singleShot(0, self._fill)

    # ---------------------------------------------------------------- dữ liệu trực tiếp
    def scan(self):
        self._scan_id = f"scan-{int(time.time() * 1000)}"; L = self.st["landmark"]; self._note = ("", "mut")
        if len(L["points"]) >= 2 and not self._ask(T("Quét lại sẽ thay danh sách tấm phản quang và chỗ dừng hiện có. Xe đang đứng đúng chỗ nhận hàng chưa?")):
            self._scan_id = ""; return
        self.need_dock.emit()
        self.dock_cmd.emit(json.dumps({"id": self._scan_id, "cmd": "scan_mirrors", "side": self.st["side"], "ratio": L["ratio"], "width_m": L["width_m"]}))
        me = self._scan_id; QTimer.singleShot(7000, lambda: self._scan_late(me)); QTimer.singleShot(0, self._fill)

    def _scan_late(self, me):
        if self._scan_id == me:
            self._scan_id = ""; self._say(T("Chương trình vào giá không trả lời. Xem lidar và gói agv_docking đã chạy chưa."), "stop"); self._fill()

    def _watch(self):
        if self.st is None:
            return
        self.dock_cmd.emit(json.dumps({"cmd": "watch", "station": SM.for_robot(self.st), "ttl": 2.5}))
        if time.monotonic() - self._live_t > 2.5 and self.live:
            was = self.live.get("measured"); self.live = {}; self.view.set_live({})
            if was:
                self._fill()
        self._say_live()

    def _say_live(self):
        d = self.live; t, k = "", "mut"
        if not d:
            pb = self.dock_problem()
            t = T("Chưa cài gói agv_docking nên chưa xem được tấm phản quang trực tiếp.") if pb == "missing" else T("Chương trình vào giá bị lỗi, xem ~/.agv_hmi/logs/docking.log.") if pb == "crash" else T("Chưa có dữ liệu lidar.")
        elif d.get("measured") and d.get("pose"):
            e = G.compose(G.inverse(G.stop_pose(self.st)), tuple(d["pose"])); w = G.stop_pose(self.st); q = d["pose"]
            t = T("Lidar thấy {} tấm phản quang. Xe đang cách chỗ dừng X {:+.0f}, Y {:+.0f} mm, góc {:+.1f}°.", len(d.get("seen") or []), (q[0] - w[0]) * 1000, (w[1] - q[1]) * 1000, math.degrees(e[2])); k = "ok"
        elif d.get("found"):
            t = T("Lidar thấy {} vật sáng nhưng chưa khớp với tấm phản quang đã khai báo.", len(d["found"]))
        else:
            t = T("Lidar chưa thấy tấm phản quang nào quanh xe.")
        self._livebar.setText(t); self._livebar.set_token(k); self._out_check()

    def on_dock_status(self, d: dict):
        if self.st is None:
            return
        s, c = d.get("state"), d.get("cmd")
        if s == "WATCH" or (s == "RUNNING" and d.get("pose")):
            was = (bool(self.live.get("measured")), tuple(self.live.get("seen") or []))
            self.live = {"pose": d.get("pose"), "seen": d.get("seen") or [], "found": d.get("found") or [], "measured": bool(d.get("measured")) or s == "RUNNING"}
            self._live_t = time.monotonic(); self.view.set_live(self.live); self._say_live()
            self._see_extra(d.get("extra"))
            now = (bool(self.live["measured"]), tuple(self.live["seen"]))
            if was != now and self.key in ("mirrors", "stop") and self._quiet():
                self._fill()
            return
        if self._scan_id and d.get("id") == self._scan_id and s in ("TAUGHT", "FAILED"):
            self._scan_id = ""; r = d.get("result") or {}
            if s == "TAUGHT" and not r.get("map_pose") and self.robot_pose is None:
                self._say(T("Chưa biết xe ở đâu trên bản đồ. Đặt vị trí xe trên bản đồ rồi quét lại."), "stop")
            elif s == "TAUGHT" and SM.apply_scan(self.st, r, self.robot_pose):
                self.extra = []; self.mir = 0; self.st = G.fit_paths(self.st, *SM.body_of(self.profile)); self._dirty = True; self.rows = []; self.st.pop("trial", None)
                self.view.set_station(self.st, self.profile); self._say(T("Tìm thấy {} tấm phản quang và đã lấy chỗ dừng.", len(self.st["landmark"]["points"])), "ok")
            elif r.get("no_data"):
                self._say(T("Chưa có dữ liệu lidar."), "stop")
            elif r.get("no_intensity"):
                self._say(T("Lidar không gửi cường độ phản xạ nên không nhận ra tấm phản quang. Bật intensity trong driver lidar."), "stop")
            else:
                self._say(T("Chỉ thấy {} tấm phản quang ở phía {} xe. Cần ít nhất 2. Lau tấm, hoặc giảm số Sáng hơn xung quanh.", len(r.get("found") or []), str(RM.SIDE_VI[self.st["side"]]).lower()), "stop")
            self._fill(); return
        if self.trial_on and c == "dock" and s in ("DONE", "FAILED") and d.get("id") not in self._ids:
            self._ids.add(d.get("id")); r = d.get("result") or {}
            self._see_extra(r.get("extra"))
            self.rows.append({k: float(r.get(k, 0)) for k in ("x_mm", "y_mm", "yaw_deg")} if s == "DONE" and r else None)
            if s == "FAILED":
                self._say(dock_help(str(d.get("error_code") or ""), str(d.get("detail") or "")), "stop")
            self._fill()

    def _see_extra(self, ex):
        """Chỉ nhận thêm, không xoá: tấm vừa thấy lúc chạy vào có thể khuất khi xe đã đỗ."""
        P = self.st["landmark"]["points"]; new = [e for e in ex or [] if not any(math.hypot(e[0] - q[0], e[1] - q[1]) < .08 for q in self.extra)
                                                  and not any(math.hypot(e[0] - float(m["x"]), e[1] - float(m.get("y", 0))) < .12 for m in P)]
        if new:
            self.extra = sorted(self.extra + [list(e[:2]) for e in new])
            if self.key in ("mirrors", "trial") and self._quiet():
                QTimer.singleShot(0, self._fill)

    def _quiet(self) -> bool:
        """Không dựng lại cột phải khi người dùng đang bấm hoặc gõ."""
        return self.view._grab is None and not isinstance(self.focusWidget(), QLineEdit) and not any(b.isDown() for b in self._scroll.findChildren(QAbstractButton))

    def retranslate(self):
        self._save.setText(T("Lưu điểm")); self._cancel.setText(T("Huỷ"))
        for n in self._nodes.values():
            n.update()
        if self.st is not None:
            self._fill(); self._say_live()

    def changeEvent(self, e):
        if e.type() == QEvent.Type.LanguageChange:
            self.retranslate()
        super().changeEvent(e)


__all__ = ["StationPage"]
