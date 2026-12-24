"""Trang Băng tải (5.0): số thẻ, số cảm biến và tốc độ mặc định theo cấu hình xe; chạy nhận / trả bằng tay."""
from __future__ import annotations

from PyQt6.QtCore import Qt, QTimer, pyqtSignal
from PyQt6.QtWidgets import QFrame, QGridLayout, QHBoxLayout, QScrollArea, QVBoxLayout, QWidget

from agv_hmi.core import robot_model as RM
from agv_hmi.ui.i18n import T
from agv_hmi.ui.v5.icons import Icon
from agv_hmi.ui.v5.vehicle import VehicleView
from agv_hmi.ui.v5.widgets import Btn, Label, Stepper, Tag


class _Sensor(QWidget):
    def __init__(self, n: int, pin: str):
        super().__init__()
        v = QVBoxLayout(self); v.setContentsMargins(0, 0, 0, 0); v.setSpacing(2)
        self.dot = Icon("circle-dot", 28, "shade"); v.addWidget(self.dot, 0, Qt.AlignmentFlag.AlignHCenter)
        self.lbl = Label(str(n), 14, "ink", True); v.addWidget(self.lbl, 0, Qt.AlignmentFlag.AlignHCenter)
        self.pin = Label(pin or "—", 13, "mut"); v.addWidget(self.pin, 0, Qt.AlignmentFlag.AlignHCenter)

    def set_state(self, on: bool | None):
        self.dot.set("circle-dot" if on is not None else "circle", "ok" if on else "shade")


class ConveyorCard(QFrame):
    cmd_requested = pyqtSignal(dict)

    def __init__(self, dev: dict):
        super().__init__()
        self.setObjectName("V5Card")
        self._id, self._dev, self._mode = int(dev["id"]), dev, None
        self._timer = QTimer(self); self._timer.setSingleShot(True); self._timer.timeout.connect(lambda: self._running(None))
        v = QVBoxLayout(self); v.setContentsMargins(20, 16, 20, 18); v.setSpacing(12)
        h = QHBoxLayout(); self._title = Label("", 19, bold=True); self._tag = Tag(); h.addWidget(self._title); h.addStretch(); h.addWidget(self._tag); v.addLayout(h)
        s = QHBoxLayout(); s.setSpacing(22)
        self._sens = [_Sensor(i + 1, p) for i, p in enumerate(dev["pins"])]
        s.addStretch()
        for w in self._sens:
            s.addWidget(w)
        s.addStretch(); v.addLayout(s)
        g = QGridLayout(); g.setHorizontalSpacing(14); g.setVerticalSpacing(8)
        self._l_sp, self._l_du = Label("", 15, "mut"), Label("", 15, "mut")
        self._speed = Stepper(dev["speed_pct"], 10, 100, 5, 0, "%"); self._dur = Stepper(5, 0, 15, 0.5, 1, "s", special=T("Tới khi đủ khay"))
        g.addWidget(self._l_sp, 0, 0); g.addWidget(self._speed, 0, 1, Qt.AlignmentFlag.AlignRight)
        g.addWidget(self._l_du, 1, 0); g.addWidget(self._dur, 1, 1, Qt.AlignmentFlag.AlignRight); v.addLayout(g)
        b = QHBoxLayout(); b.setSpacing(10)
        self._recv, self._send, self._stop = Btn("", "download", "ok", 54), Btn("", "upload", "primary", 54), Btn("", "square", "danger", 54)
        self._recv.clicked.connect(lambda: self._cmd("receive")); self._send.clicked.connect(lambda: self._cmd("send")); self._stop.clicked.connect(self.force_stop)
        for w in (self._recv, self._send, self._stop):
            b.addWidget(w, 1)
        v.addLayout(b); self.retranslate(); self._running(None)

    def _cmd(self, mode: str):
        d = self._dur.value()
        self.cmd_requested.emit({"conveyor_id": self._id, "mode": mode, "speed": int(self._speed.value()), "duration": d})
        self._running(mode)
        if d > 0:
            self._timer.start(int(d * 1000))

    def force_stop(self):
        self._timer.stop()
        self.cmd_requested.emit({"conveyor_id": self._id, "mode": "stop", "speed": 0, "duration": 0}); self._running(None)

    def _running(self, mode):
        self._mode = mode
        self._tag.set({None: T("Đang đứng"), "receive": T("Đang nhận"), "send": T("Đang trả")}[mode], "off" if mode is None else "ok")

    def set_sensor(self, i: int, on):
        if 0 <= i < len(self._sens):
            self._sens[i].set_state(on)

    def retranslate(self):
        n = self._dev["name"]
        self._title.setText(T("Băng tải {}", self._id) + (f"  {n}" if n and n != f"BT{self._id}" else ""))
        self._l_sp.setText(T("Tốc độ")); self._l_du.setText(T("Thời gian"))
        self._recv.setText(T("Nhận")); self._send.setText(T("Trả")); self._stop.setText(T("Dừng")); self._running(self._mode)


class ConveyorPage(QWidget):
    conveyor_cmd = pyqtSignal(dict)

    def __init__(self):
        super().__init__()
        self._cards: list[ConveyorCard] = []
        root = QVBoxLayout(self); root.setContentsMargins(22, 10, 22, 18); root.setSpacing(12)
        h = QHBoxLayout(); self._title = Label("", 26, bold=True); h.addWidget(self._title); h.addStretch()
        self._stop_all = Btn("", "square", "danger", 50); self._stop_all.clicked.connect(self.stop_all); h.addWidget(self._stop_all); root.addLayout(h)
        sc = QScrollArea(); sc.setWidgetResizable(True); inner = QWidget(); sc.setWidget(inner); root.addWidget(sc, 1)
        v = QVBoxLayout(inner); v.setContentsMargins(0, 0, 6, 0); v.setSpacing(14)
        self.view = VehicleView(show_zone=False, plain=True); self.view.setFixedHeight(210); v.addWidget(self.view)
        self._grid = QGridLayout(); self._grid.setSpacing(14); v.addLayout(self._grid); v.addStretch()
        try:
            from agv_hmi.core import robot_profile as RP
            self.set_profile(RP.active_profile(RP.load_store()))
        except Exception:
            self.set_profile({})
        self.retranslate()

    def set_profile(self, p: dict):
        self.view.set_model(p)
        for c in self._cards:
            c.setParent(None); c.deleteLater()
        self._cards = []
        for i, d in enumerate(RM.devices(p)):
            c = ConveyorCard(d); c.cmd_requested.connect(self.conveyor_cmd); self._cards.append(c)
            self._grid.addWidget(c, i // 2, i % 2)
        self._grid.setColumnStretch(0, 1); self._grid.setColumnStretch(1, 1)

    def _set(self, card: ConveyorCard, i: int, on):
        card.set_sensor(i, on); self.view.set_sensor(card._id, i + 1, bool(on))

    def feed_plc(self, x_mask: int):
        """Đủ mọi cảm biến theo đầu nối đã khai báo (firmware 0.7.0 trở lên)."""
        for c in self._cards:
            for i, on in enumerate(RM.sensors_from_mask(c._dev, x_mask)):
                self._set(c, i, on)

    def update_sensor(self, sensor_id: int, on: bool):
        """Firmware cũ: 2 cảm biến mỗi băng, id 1..8."""
        k, end = divmod(int(sensor_id) - 1, 2)
        for c in self._cards:
            if c._id == k + 1:
                self._set(c, len(c._sens) - 1 if end else 0, on)

    def update_cargo(self, belt: int, on: bool):
        self.view.set_load(belt, on)

    def stop_all(self):
        for c in self._cards:
            c.force_stop()

    def retranslate(self):
        self._title.setText(T("Băng tải")); self._stop_all.setText(T("Dừng tất cả"))
        for c in self._cards:
            c.retranslate()
