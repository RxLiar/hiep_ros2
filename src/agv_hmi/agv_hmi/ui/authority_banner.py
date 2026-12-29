"""authority_banner.py - dải thông báo quyền điều phối / tự chủ ở đầu cửa sổ chính (4.13)."""
from PyQt6.QtCore import Qt, pyqtSignal
from PyQt6.QtWidgets import QFrame, QHBoxLayout, QLabel, QPushButton

from agv_hmi.ui.i18n import tr
from agv_hmi.ui import exec_i18n  # noqa: F401

_COLORS = {"ok": "#1A7F37", "info": "#1F6FEB", "warn": "#9A6700", "error": "#B62324", "none": "#444"}
_BUTTONS = (("take_local", "bn_btn_take_local"), ("isolate", "bn_btn_isolate"), ("unisolate", "bn_btn_unisolate"),
            ("handback", "bn_btn_handback"), ("set_auto", "bn_btn_set_auto"), ("give_acs", "bn_btn_give_acs"))


class AuthorityBanner(QFrame):
    take_local = pyqtSignal()
    isolate = pyqtSignal(bool)        # True = cô lập, False = bỏ cô lập
    handback = pyqtSignal()
    set_auto = pyqtSignal()
    give_acs = pyqtSignal()           # 5.5.6

    def __init__(self, parent=None):
        super().__init__(parent)
        self.setObjectName("AuthBanner")
        self.setAttribute(Qt.WidgetAttribute.WA_StyledBackground, True)
        lay = QHBoxLayout(self)
        lay.setContentsMargins(12, 5, 12, 5)
        lay.setSpacing(8)
        self._text = QLabel()
        self._text.setWordWrap(True)
        self._text.setStyleSheet("color:white;font-weight:700;background:transparent;")
        lay.addWidget(self._text, 1)
        self._btns: dict[str, QPushButton] = {}
        for key, _ in _BUTTONS:
            b = QPushButton()
            b.setCursor(Qt.CursorShape.PointingHandCursor)
            b.setStyleSheet("QPushButton{background:rgba(255,255,255,0.18);color:white;border:1px solid rgba(255,255,255,0.55);"
                            "border-radius:5px;padding:4px 10px;font-weight:600;}"
                            "QPushButton:hover{background:rgba(255,255,255,0.32);}")
            b.setVisible(False)
            lay.addWidget(b)
            self._btns[key] = b
        self._btns["take_local"].clicked.connect(self.take_local.emit)
        self._btns["isolate"].clicked.connect(lambda: self.isolate.emit(True))
        self._btns["unisolate"].clicked.connect(lambda: self.isolate.emit(False))
        self._btns["handback"].clicked.connect(self.handback.emit)
        self._btns["set_auto"].clicked.connect(self.set_auto.emit)
        self._btns["give_acs"].clicked.connect(self.give_acs.emit)
        self._model: dict = {"visible": False}
        self._args: tuple = ()
        self.setVisible(False)

    def apply(self, model: dict, text_args: tuple = ()):
        self._model, self._args = model, tuple(text_args)
        self._render()

    def retranslate(self):
        self._render()

    def _render(self):
        m = self._model
        self.setVisible(bool(m.get("visible")))
        if not m.get("visible"):
            return
        self.setStyleSheet(f"#AuthBanner{{background:{_COLORS.get(m.get('level', 'info'), '#1F6FEB')};}}")
        self._text.setText(tr(m.get("key", ""), *self._args))
        for key, trkey in _BUTTONS:
            self._btns[key].setText(tr(trkey))
            self._btns[key].setVisible(bool(m.get("buttons", {}).get(key)))
