"""4.30.0 — bảng pin: dùng làm tab trong trang Chẩn đoán và làm cửa sổ khi bấm vào mức pin trên thanh tiêu đề."""
from __future__ import annotations

import math

from PyQt6.QtCore import QTimer
from PyQt6.QtWidgets import QDialog, QFrame, QGridLayout, QHBoxLayout, QLabel, QProgressBar, QVBoxLayout, QWidget

from agv_hmi.core import battery_view as BV
from agv_hmi.ui.i18n import T

COLOR = {"ok": "#3FB950", "warn": "#E3B341", "bad": "#F85149", "off": "#8B949E"}


class BatteryPanel(QWidget):
    def __init__(self, view: BV.BatteryView):
        super().__init__()
        self.view = view
        v = QVBoxLayout(self); v.setContentsMargins(16, 14, 16, 14); v.setSpacing(10)
        top = QHBoxLayout(); top.setSpacing(16)
        self._pct = QLabel("—"); self._pct.setMinimumWidth(130)
        right = QVBoxLayout()
        self._head = QLabel(); self._bar = QProgressBar(); self._bar.setTextVisible(False); self._bar.setFixedHeight(14)
        right.addWidget(self._head); right.addWidget(self._bar)
        top.addWidget(self._pct); top.addLayout(right, 1)
        v.addLayout(top)
        self._status = QLabel(); self._status.setWordWrap(True); v.addWidget(self._status)
        self._hint = QLabel(); self._hint.setWordWrap(True); self._hint.setStyleSheet(f"color:{COLOR['warn']};"); v.addWidget(self._hint)
        g = QGridLayout(); g.setHorizontalSpacing(28); g.setVerticalSpacing(8)
        self._cells = {}
        for i, key in enumerate(("voltage", "current", "power", "temp", "left", "energy", "soh", "cycles")):
            box = QFrame(); b = QVBoxLayout(box); b.setContentsMargins(0, 4, 0, 4); b.setSpacing(0)
            name, val = QLabel(), QLabel("—")
            name.setStyleSheet(f"color:{COLOR['off']};font-size:12px;"); val.setStyleSheet("font-size:20px;font-weight:700;")
            b.addWidget(name); b.addWidget(val)
            g.addWidget(box, i // 4, i % 4); self._cells[key] = (name, val)
        v.addLayout(g)
        self._info = QLabel(); self._info.setWordWrap(True); self._info.setStyleSheet(f"color:{COLOR['off']};font-size:12px;")
        v.addWidget(self._info); v.addStretch()
        self.retranslate()
        self._tick = QTimer(self); self._tick.timeout.connect(lambda: self.isVisible() and self.refresh()); self._tick.start(500)

    def refresh(self):
        b, m = self.view.live(), self.view.bms_live()
        text, level = self.view.headline()
        pct = b["pct"] if b else None
        color = COLOR[level]
        self._pct.setText("—" if pct is None else f"{pct}%")
        self._pct.setStyleSheet(f"font-size:46px;font-weight:800;color:{color};")
        self._head.setText(("⚡ " if b and b["charging"] else "") + text); self._head.setStyleSheet("font-size:16px;font-weight:700;")
        self._bar.setValue(pct or 0)
        self._bar.setStyleSheet(f"QProgressBar{{background:#30363D;border:none;border-radius:7px;}}QProgressBar::chunk{{background:{color};border-radius:7px;}}")
        flags = BV.status_items(m["status_bits"]) if m else []
        self._status.setVisible(m is not None)
        self._status.setText("⚠ " + " · ".join(t for _, t, _ in flags) if flags else "✓ " + T("Pin không báo lỗi"))
        self._status.setStyleSheet(f"color:{COLOR['bad' if flags else 'ok']};font-weight:700;")
        hints = self.view.hints(); self._hint.setVisible(bool(hints)); self._hint.setText("\n".join(hints))

        def put(key, value, fmt):
            ok = value is not None and not (isinstance(value, float) and math.isnan(value)) and not (key in ("soh", "cycles") and value < 0)
            self._cells[key][1].setText(fmt.format(value) if ok else "—")
        volt, cur = (b["voltage_v"], b["current_a"]) if b else (None, None)
        put("voltage", volt, "{:.2f} V"); put("current", cur, "{:+.1f} A")
        put("power", None if volt is None or cur is None else volt * cur, "{:+.0f} W")
        for key, f, fmt in (("temp", "temperature_c", "{:.1f} °C"), ("left", "remaining_ah", "{:.1f} Ah"),
                            ("energy", "remaining_wh", "{:.0f} Wh"), ("soh", "soh_pct", "{}%"), ("cycles", "cycles", "{}")):
            put(key, m[f] if m else None, fmt)
        s = self.view.bms
        self._info.setText("" if s is None else T("Mã pin {} · {} cell · kết nối {} · nhận {} / gửi {} · lỗi {}",
                                                  s["part_number"] or "—", s["cells"] if s["cells"] > 0 else "—",
                                                  s["transport"].upper(), s["rx_count"], s["tx_count"], s["error_count"]))

    def retranslate(self):
        for key, name in (("voltage", T("Điện áp")), ("current", T("Dòng (+ sạc, − dùng)")), ("power", T("Công suất")),
                          ("temp", T("Nhiệt độ pin")), ("left", T("Dung lượng còn")), ("energy", T("Năng lượng còn")),
                          ("soh", T("Độ khoẻ (SOH)")), ("cycles", T("Số chu kỳ sạc"))):
            self._cells[key][0].setText(name)
        self.refresh()


class BatteryDialog(QDialog):
    def __init__(self, view: BV.BatteryView, parent=None):
        super().__init__(parent)
        self.setWindowTitle(T("Pin"))
        self.setMinimumSize(680, 340)
        lay = QVBoxLayout(self); lay.setContentsMargins(0, 0, 0, 0)
        self.panel = BatteryPanel(view); lay.addWidget(self.panel)
