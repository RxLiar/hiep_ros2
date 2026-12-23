"""4.29.0 — tab "PLC I/O" trong trang Chẩn đoán: đèn từng đầu nối X/Y, chất lượng đường truyền, nhật ký, thử đầu ra."""
from __future__ import annotations

import time

from PyQt6.QtCore import QTimer, pyqtSignal
from PyQt6.QtWidgets import (QComboBox, QFrame, QGridLayout, QGroupBox, QHBoxLayout, QLabel, QMessageBox, QPlainTextEdit,
                             QPushButton, QScrollArea, QSizePolicy, QVBoxLayout, QWidget)

from agv_hmi.core import plc_view as PV
from agv_hmi.ui.i18n import T

ON, BAD, OFF, WARN = "#3FB950", "#F85149", "#6E7681", "#E3B341"
LEVEL = {"ok": ON, "warn": WARN, "bad": BAD, "off": OFF}
TEST_S, TEST_SPEED = 3.0, 20


class _Lamp(QWidget):
    def __init__(self, pin: PV.Pin):
        super().__init__()
        self.pin, self._look = pin, None
        lay = QHBoxLayout(self); lay.setContentsMargins(4, 1, 4, 1); lay.setSpacing(8)
        self.dot = QLabel(); self.dot.setFixedSize(14, 14)
        self.term = QLabel(pin.term); self.term.setFixedWidth(30); self.term.setStyleSheet("font-weight:700;")
        self.name = QLabel(); self.name.setSizePolicy(QSizePolicy.Policy.Ignored, QSizePolicy.Policy.Preferred)
        for w in (self.dot, self.term):
            lay.addWidget(w)
        lay.addWidget(self.name, 1)

    def show_state(self, on: bool | None):
        if on is None:
            look = ("transparent", OFF)
        elif self.pin.kind == "safety":                      # thường đóng: mất tín hiệu = đang nhấn / đứt dây
            look = (ON, BAD) if on else (BAD, BAD)
        else:
            look = (ON, ON) if on else ("transparent", OFF)
        if look != self._look:
            self._look = look
            self.dot.setStyleSheet(f"background:{look[0]};border:2px solid {look[1]};border-radius:7px;")

    def retranslate(self):
        self.name.setText(PV.pin_name(self.pin.term))
        self.name.setToolTip(self.name.text())
        self.name.setStyleSheet(f"color:{OFF};" if self.pin.kind == "spare" else "")


class PlcIoTab(QWidget):
    conveyor_cmd = pyqtSignal(dict)      # -> /conveyor_cmd
    light_test = pyqtSignal(int)         # mặt nạ đèn; -1 = trả lại đèn theo trạng thái xe
    stop_all = pyqtSignal()              # -> /plc/stop_all

    def __init__(self, view: PV.PlcView):
        super().__init__()
        self.view = view
        self._log_seen = -1
        self._context = lambda: (False, False, "", None)     # (kỹ sư, đang chạy nhiệm vụ, chế độ, (v, w, tuổi))
        self._test_text = None
        self._lamp_timer = QTimer(self); self._lamp_timer.setSingleShot(True)
        self._lamp_timer.timeout.connect(self._lamp_off)
        self._build()
        self.retranslate()
        self._tick = QTimer(self); self._tick.timeout.connect(self.refresh); self._tick.start(100)

    def set_context(self, fn):
        self._context = fn

    # ── dựng giao diện ────────────────────────────────────────────────
    def _build(self):
        outer = QVBoxLayout(self); outer.setContentsMargins(0, 0, 0, 0)
        area = QScrollArea(); area.setWidgetResizable(True); area.setFrameShape(QFrame.Shape.NoFrame)
        body = QWidget(); area.setWidget(body); outer.addWidget(area)
        v = QVBoxLayout(body); v.setContentsMargins(8, 8, 8, 8); v.setSpacing(8)

        self._head = QLabel(); self._head.setStyleSheet("font-size:15px;font-weight:700;")
        self._stats = QLabel(); self._stats.setWordWrap(True)
        v.addWidget(self._head); v.addWidget(self._stats)

        row = QHBoxLayout(); row.setSpacing(8)
        self._xbox, self._ybox = QGroupBox(), QGroupBox()
        self._x = self._lamps(self._xbox, PV.x_pins(), 12)
        self._y = self._lamps(self._ybox, PV.y_pins(), 10)
        row.addWidget(self._xbox, 1); row.addWidget(self._ybox, 1)
        v.addLayout(row)
        self._legend = QLabel(); self._legend.setWordWrap(True); self._legend.setStyleSheet(f"color:{OFF};")
        v.addWidget(self._legend)

        row = QHBoxLayout(); row.setSpacing(8)
        self._logbox = QGroupBox(); lv = QVBoxLayout(self._logbox)
        self._log = QPlainTextEdit(); self._log.setReadOnly(True); self._log.setMinimumHeight(170)
        lv.addWidget(self._log)
        self._testbox = QGroupBox(); tv = QVBoxLayout(self._testbox)
        self._why = QLabel(); self._why.setWordWrap(True)
        tv.addWidget(self._why)
        g = QGridLayout()
        self._cv = QComboBox(); self._cv.addItems(["1", "2", "3", "4"])
        self._cv_lbl = QLabel()
        self._in, self._out = QPushButton(), QPushButton()
        self._horn = QPushButton()
        self._lamp = QComboBox(); self._lamp_btn = QPushButton()
        self._in.clicked.connect(lambda: self._test_belt("receive"))
        self._out.clicked.connect(lambda: self._test_belt("send"))
        self._horn.clicked.connect(self._test_horn)
        self._lamp_btn.clicked.connect(self._test_lamp)
        g.addWidget(self._cv_lbl, 0, 0); g.addWidget(self._cv, 0, 1); g.addWidget(self._in, 0, 2); g.addWidget(self._out, 0, 3)
        g.addWidget(self._lamp, 1, 0, 1, 2); g.addWidget(self._lamp_btn, 1, 2); g.addWidget(self._horn, 1, 3)
        tv.addLayout(g)
        self._stop = QPushButton(); self._stop.setMinimumHeight(52)
        self._stop.setStyleSheet(f"QPushButton{{background:{BAD};color:white;font-size:16px;font-weight:800;border-radius:8px;}}")
        self._stop.clicked.connect(self._stop_all)
        tv.addWidget(self._stop); tv.addStretch()
        row.addWidget(self._logbox, 3); row.addWidget(self._testbox, 2)
        v.addLayout(row, 1)

    @staticmethod
    def _lamps(box: QGroupBox, pins, per_col: int) -> list[_Lamp]:
        g = QGridLayout(box); g.setVerticalSpacing(0)
        out = []
        for i, p in enumerate(pins):
            w = _Lamp(p); out.append(w)
            g.addWidget(w, i % per_col, i // per_col)
        return out

    # ── thử đầu ra ────────────────────────────────────────────────────
    def _blocker(self, belt: bool = False):
        return self.view.test_blocker(*self._context(), belt=belt)

    def _allowed(self, belt: bool = False) -> bool:
        why = self._blocker(belt)                            # kiểm lại đúng lúc bấm, không dựa vào nút đang sáng
        if why:
            QMessageBox.warning(self, T("Thử đầu ra"), why)
        return why is None

    def _confirm(self, text: str) -> bool:
        return QMessageBox.question(self, T("Thử đầu ra"), text) == QMessageBox.StandardButton.Yes

    def _test_belt(self, mode: str):
        if not self._allowed(True):
            return
        n = self._cv.currentIndex() + 1
        if not self._confirm(T("Băng tải {} sẽ QUAY ở {}% trong tối đa {} giây. Không có tay người hoặc hàng trên băng tải?",
                               n, TEST_SPEED, int(TEST_S))):
            return
        if self._allowed(True):                              # trạng thái có thể đổi trong lúc hộp thoại mở
            self.conveyor_cmd.emit({"conveyor_id": n, "mode": mode, "speed": TEST_SPEED, "duration": TEST_S})

    def _test_horn(self):
        if self._allowed():
            self.conveyor_cmd.emit({"type": "buzzer", "duration": 0.5})

    def _test_lamp(self):
        if self._allowed():
            self.light_test.emit(1 << self._lamp.currentIndex())
            self._lamp_timer.start(int(TEST_S * 1000))

    def _lamp_off(self):
        self.light_test.emit(-1)

    def _stop_all(self):                                     # luôn bấm được, không hỏi lại
        self.stop_all.emit()
        if self._lamp_timer.isActive():
            self._lamp_timer.stop(); self._lamp_off()

    # ── làm mới ───────────────────────────────────────────────────────
    def refresh(self, force: bool = False):
        if not force and not self.isVisible():
            return
        s, lv = self.view.state, self.view.level()
        live = lv in ("ok", "warn")
        if s is None:
            head, stats = T("Chưa nhận được dữ liệu PLC"), T("Hãy kiểm tra node cầu PLC đã chạy và là bản 4.29 trở lên")
        else:
            head = (T("PLC đang kết nối") if live else
                    T("Node cầu PLC không còn gửi dữ liệu") if self.view.stale() else T("Mất kết nối PLC"))
            rtt = f"{s['rtt_ms']:.0f} ms" if s["rtt_ms"] >= 0 else "—"
            up = s["uptime_ms"] // 1000
            stats = T("Firmware {} · cổng {} · trả lời sau {} · chạy được {} · lỗi CRC {} / {} · bị từ chối {} · gửi lại {} · bỏ {}",
                      s["firmware"] or "?", s["port"] or "—", rtt, f"{up // 3600}:{up // 60 % 60:02d}:{up % 60:02d}",
                      s["crc_errors_host"], s["crc_errors_plc"], s["nack_count"], s["retry_count"], s["dropped_count"])
            if live and not s["raw_valid"]:
                stats += "\n" + T("Firmware PLC cũ hơn 0.7.0 nên chưa xem được từng đầu nối")
        self._head.setText("● " + head); self._head.setStyleSheet(f"font-size:15px;font-weight:700;color:{LEVEL[lv]};")
        self._stats.setText(stats)
        raw = live and s["raw_valid"]
        for lamps, key in ((self._x, "x_mask"), (self._y, "y_mask")):
            for i, w in enumerate(lamps):
                w.show_state(bool(s[key] >> i & 1) if raw else None)
        why, why_belt = self._blocker(), self._blocker(True)
        self._why.setText(why or why_belt or T("Mỗi lần thử tự tắt sau {} giây", int(TEST_S)))
        self._why.setStyleSheet(f"color:{WARN if (why or why_belt) else OFF};")
        for b in (self._in, self._out):
            b.setEnabled(why_belt is None)
        for b in (self._horn, self._lamp_btn):
            b.setEnabled(why is None)
        if force or self._log_seen != self.view.log_seq:
            self._log_seen = self.view.log_seq
            self._log.setPlainText("\n".join(
                f"{time.strftime('%H:%M:%S', time.localtime(t))}.{int(t * 1000) % 1000:03d}  {x}"
                for t, x, _ in reversed(self.view.log)))

    def retranslate(self):
        self._xbox.setTitle(T("Đầu vào X")); self._ybox.setTitle(T("Đầu ra Y"))
        for w in self._x + self._y:
            w.retranslate()
        self._legend.setText(T("Đèn sáng = đầu nối có tín hiệu. Bumper, nút dừng khẩn và STOP là tiếp điểm thường đóng: "
                               "xanh là bình thường, đỏ là đang nhấn hoặc đứt dây."))
        self._logbox.setTitle(T("Nhật ký thay đổi (200 dòng gần nhất)")); self._testbox.setTitle(T("Thử đầu ra"))
        self._cv_lbl.setText(T("Băng tải"))
        self._in.setText(T("Chạy nhận")); self._out.setText(T("Chạy trả"))
        self._horn.setText(T("Còi")); self._lamp_btn.setText(T("Bật đèn"))
        i = max(0, self._lamp.currentIndex()); self._lamp.clear()
        self._lamp.addItems([PV.pin_name(f"Y{n}") for n in range(16, 20)]); self._lamp.setCurrentIndex(i)
        self._stop.setText(T("DỪNG TẤT CẢ ĐẦU RA"))
        self.refresh(force=True)
