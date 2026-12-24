"""Hộp thoại nhỏ của 5.0."""
from __future__ import annotations

from PyQt6.QtCore import Qt
from PyQt6.QtWidgets import QDialog, QHBoxLayout, QVBoxLayout

from agv_hmi.ui.i18n import T
from agv_hmi.ui.v5.home import HoldBtn
from agv_hmi.ui.v5.widgets import Btn, Label


class MotorDialog(QDialog):
    """Tắt motor: bấm một lần. Bật motor: giữ 1 giây."""

    def __init__(self, state: bool | None, send, parent=None):
        super().__init__(parent); self.setWindowTitle(T("Motor")); self.setMinimumWidth(440)
        v = QVBoxLayout(self); v.setContentsMargins(28, 24, 28, 22); v.setSpacing(12)
        v.addWidget(Label({True: T("Motor đang bật"), False: T("Motor đang tắt")}.get(state, T("Không có tín hiệu từ driver motor")), 23, bold=True))
        v.addWidget(Label(T("Tắt motor thì xe đẩy tay được. Chỉ bật khi quanh xe không có người."), 16, "mut", wrap=True))
        self.on = HoldBtn(T("Giữ để bật motor"), "power", "ok", 70, 20); self.on.held.connect(lambda: (send(True), self.accept())); self.on.setVisible(state is not True); v.addWidget(self.on)
        self.off = Btn(T("Tắt motor"), "power", "danger", 64, 19); self.off.clicked.connect(lambda: (send(False), self.accept())); self.off.setVisible(state is not False); v.addWidget(self.off)
        h = QHBoxLayout(); b = Btn(T("Quay lại"), "", "flat", 46); b.clicked.connect(self.reject); h.addWidget(b, 0, Qt.AlignmentFlag.AlignRight); v.addLayout(h)
