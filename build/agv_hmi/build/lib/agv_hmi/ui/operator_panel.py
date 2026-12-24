"""operator_panel.py (4.26) — bảng NGƯỜI VẬN HÀNH đầu trang Home: trạng thái chữ lớn (nhìn từ xa),
nút lớn Xác nhận / Tạm dừng / Tiếp tục / Đặt vị trí / Báo sự cố. Logic hiển thị ở core/operator_view.py."""
from __future__ import annotations

import json

from PyQt6.QtCore import Qt, pyqtSignal
from PyQt6.QtWidgets import (QComboBox, QDialog, QDialogButtonBox, QFrame, QHBoxLayout, QLabel, QLineEdit,
                             QPushButton, QVBoxLayout)

from agv_hmi.core import operator_view as OV
from agv_hmi.ui.i18n import tr


class ReportDialog(QDialog):
    def __init__(self, parent=None):
        super().__init__(parent)
        self.setWindowTitle(tr("op_report_title"))
        v = QVBoxLayout(self)
        v.addWidget(QLabel(tr("op_report_reason")))
        self.reason = QComboBox()
        for k in OV.REPORT_REASONS:
            self.reason.addItem(tr("op_reason_" + k), k)
        self.reason.setMinimumHeight(40)
        v.addWidget(self.reason)
        v.addWidget(QLabel(tr("op_report_note")))
        self.note = QLineEdit(); self.note.setMaxLength(200); self.note.setMinimumHeight(40)
        v.addWidget(self.note)
        bb = QDialogButtonBox(QDialogButtonBox.StandardButton.Ok | QDialogButtonBox.StandardButton.Cancel)
        bb.button(QDialogButtonBox.StandardButton.Ok).setText(tr("op_report_send"))
        bb.button(QDialogButtonBox.StandardButton.Cancel).setText(tr("op_cancel"))
        bb.accepted.connect(self.accept); bb.rejected.connect(self.reject)
        v.addWidget(bb)
        self.resize(460, 220)

    def payload(self) -> dict:
        return {"reason": self.reason.currentData(), "note": self.note.text().strip()}


class OperatorPanel(QFrame):
    action_requested = pyqtSignal(str)          # CONFIRM | PAUSE | RESUME
    set_pose_requested = pyqtSignal()
    incident_requested = pyqtSignal(str)        # JSON {"reason","note"}

    def __init__(self, parent=None, dialog_factory=None):
        super().__init__(parent)
        self.setObjectName("OperatorPanel")
        self._dialog_factory = dialog_factory or (lambda: ReportDialog(self))
        self._ms, self._loc, self._link = None, None, None
        v = QVBoxLayout(self)
        v.setContentsMargins(16, 12, 16, 12)
        self._head = QLabel(); self._head.setWordWrap(True)
        self._sub = QLabel(); self._sub.setWordWrap(True); self._sub.setObjectName("HintLabel")
        self._warn = QLabel(); self._warn.setWordWrap(True); self._warn.setStyleSheet("color:#E3B341;font-size:14px;")
        v.addWidget(self._head); v.addWidget(self._sub); v.addWidget(self._warn)
        row = QHBoxLayout(); row.setSpacing(10)
        self._btn = {}
        for key, obj in (("confirm", "BtnSuccess"), ("pause", ""), ("resume", "BtnPrimary"), ("pose", ""),
                         ("report", "BtnDanger")):
            b = QPushButton(); b.setMinimumHeight(54); b.setMinimumWidth(130)
            if obj:
                b.setObjectName(obj)
            b.setStyleSheet("font-size:16px;font-weight:600;")
            row.addWidget(b, 1)
            self._btn[key] = b
        v.addLayout(row)
        self._hint = QLabel(); self._hint.setObjectName("HintLabel"); self._hint.setWordWrap(True)
        v.addWidget(self._hint)
        self._btn["confirm"].clicked.connect(lambda: self.action_requested.emit("CONFIRM"))
        self._btn["pause"].clicked.connect(lambda: self.action_requested.emit("PAUSE"))
        self._btn["resume"].clicked.connect(lambda: self.action_requested.emit("RESUME"))
        self._btn["pose"].clicked.connect(self.set_pose_requested.emit)
        self._btn["report"].clicked.connect(self._report)
        self.retranslate()

    # ------------------------------------------------------------------ dữ liệu vào
    def set_mission(self, ms: dict):
        self._ms = ms
        self._refresh()

    def set_loc_state(self, st: str | None):
        self._loc = st
        self._refresh()

    def set_link(self, ok: bool | None):
        self._link = ok
        self._refresh()

    # ------------------------------------------------------------------
    def _refresh(self):
        d = OV.view(self._ms, tr, self._loc, self._link)
        self._head.setText(d["headline"])
        self._head.setStyleSheet(f"font-size:26px;font-weight:700;color:{d['color']};")
        self.setStyleSheet(f"#OperatorPanel{{border:2px solid {d['color']};border-radius:12px;}}")
        self._sub.setText(d["sub"]); self._sub.setVisible(bool(d["sub"]))
        self._warn.setText("⚠ " + d["warn"] if d["warn"] else ""); self._warn.setVisible(bool(d["warn"]))
        for k, on in d["buttons"].items():
            self._btn[k].setEnabled(on)
        self._hint.setText(d["resume_hint"]); self._hint.setVisible(bool(d["resume_hint"]))

    def _report(self):
        dlg = self._dialog_factory()
        if dlg.exec():
            self.incident_requested.emit(json.dumps(dlg.payload(), ensure_ascii=False))

    def retranslate(self):
        for k, key in (("confirm", "op_btn_confirm"), ("pause", "op_btn_pause"), ("resume", "op_btn_resume"),
                       ("pose", "op_btn_pose"), ("report", "op_btn_report")):
            self._btn[k].setText(tr(key))
        self._refresh()
