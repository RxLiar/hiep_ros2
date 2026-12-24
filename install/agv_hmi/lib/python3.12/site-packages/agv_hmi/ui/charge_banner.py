"""charge_banner.py - dải thông báo tự về sạc dưới banner quyền điều phối (4.17.0)."""
from PyQt6.QtCore import Qt, pyqtSignal
from PyQt6.QtWidgets import QFrame, QHBoxLayout, QLabel, QPushButton

from agv_hmi.core import charge_cfg as CC
from agv_hmi.ui.i18n import tr
from agv_hmi.ui import charge_i18n  # noqa: F401

_COLORS = {"ok": "#1A7F37", "info": "#1F6FEB", "warn": "#9A6700", "error": "#B62324", "none": "#444"}


class ChargeBanner(QFrame):
    cancel_requested = pyqtSignal()
    reset_requested = pyqtSignal()

    def __init__(self, parent=None):
        super().__init__(parent)
        self.setObjectName("ChargeBanner")
        self.setAttribute(Qt.WidgetAttribute.WA_StyledBackground, True)
        lay = QHBoxLayout(self)
        lay.setContentsMargins(12, 5, 12, 5)
        lay.setSpacing(8)
        self._text = QLabel()
        self._text.setWordWrap(True)
        self._text.setStyleSheet("color:white;font-weight:700;background:transparent;")
        lay.addWidget(self._text, 1)
        self._btns: dict[str, QPushButton] = {}
        for key in ("cancel", "reset"):
            b = QPushButton()
            b.setCursor(Qt.CursorShape.PointingHandCursor)
            b.setStyleSheet("QPushButton{background:rgba(255,255,255,0.18);color:white;border:1px solid rgba(255,255,255,0.55);"
                            "border-radius:5px;padding:4px 10px;font-weight:600;}"
                            "QPushButton:hover{background:rgba(255,255,255,0.32);}")
            b.setVisible(False)
            lay.addWidget(b)
            self._btns[key] = b
        self._btns["cancel"].clicked.connect(self.cancel_requested.emit)
        self._btns["reset"].clicked.connect(self.reset_requested.emit)
        self._model: dict = {"visible": False}
        self.setVisible(False)

    def apply_status(self, status) -> dict:
        self._model = CC.describe(status)
        self._render()
        return self._model

    def retranslate(self):
        self._render()

    def _render(self):
        m = self._model
        self.setVisible(bool(m.get("visible")))
        if not m.get("visible"):
            return
        self._text.setText(tr(m["key"], *m.get("args", ())))
        self.setStyleSheet(f"#ChargeBanner{{background:{_COLORS.get(m.get('kind', 'none'), '#444')};}}")
        for key, b in self._btns.items():
            b.setVisible(key in m.get("buttons", ()))
            b.setText(tr("bc_btn_" + key))
