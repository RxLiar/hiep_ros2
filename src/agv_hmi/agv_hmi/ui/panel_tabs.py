"""panel_tabs.py (4.26.1) — panel bên phải dạng TAB (cùng kiểu trang Điều hướng): thanh tab trên cùng + mỗi tab
một trang cuộn riêng, để ít phải cuộn. Nhớ tab đang mở trong prefs ``ui_panel_tabs[pref_key]``."""
from __future__ import annotations

from typing import Callable

from PyQt6.QtCore import Qt
from PyQt6.QtWidgets import (QButtonGroup, QFrame, QHBoxLayout, QPushButton, QScrollArea, QStackedWidget,
                             QVBoxLayout, QWidget)

from agv_hmi.core import prefs

TAB_QSS = """
QPushButton#NavTab {
    background: transparent; border: none; border-bottom: 2px solid transparent;
    border-radius: 0; padding: 8px 4px; font-weight: 600; color: #8B949E;
}
QPushButton#NavTab:hover   { color: #C9D1D9; }
QPushButton#NavTab:checked { color: #58A6FF; border-bottom: 2px solid #58A6FF; }
"""


class PanelTabs(QWidget):
    def __init__(self, titles: list[Callable[[], str]], pref_key: str, parent=None):
        super().__init__(parent)
        self.setObjectName("Panel")
        self._titles, self._key = list(titles), pref_key
        root = QVBoxLayout(self)
        root.setContentsMargins(0, 0, 0, 0)
        root.setSpacing(0)
        bar = QWidget()
        bar.setStyleSheet(TAB_QSS)
        bl = QHBoxLayout(bar)
        bl.setContentsMargins(10, 2, 10, 0)
        bl.setSpacing(4)
        self._group = QButtonGroup(self)
        self._group.setExclusive(True)
        self.buttons, self._pages = [], []
        self.stack = QStackedWidget()
        for i in range(len(self._titles)):
            b = QPushButton()
            b.setObjectName("NavTab")
            b.setCheckable(True)
            b.setCursor(Qt.CursorShape.PointingHandCursor)
            self._group.addButton(b, i)
            self.buttons.append(b)
            bl.addWidget(b, 1)
            sa = QScrollArea()
            sa.setWidgetResizable(True)
            sa.setHorizontalScrollBarPolicy(Qt.ScrollBarPolicy.ScrollBarAlwaysOff)
            sa.setFrameShape(QFrame.Shape.NoFrame)
            inner = QWidget()
            lay = QVBoxLayout(inner)
            lay.setContentsMargins(10, 10, 10, 10)
            lay.setSpacing(10)
            sa.setWidget(inner)
            self.stack.addWidget(sa)
            self._pages.append(lay)
        root.addWidget(bar)
        root.addWidget(self.stack, 1)
        self._group.idClicked.connect(self.set_current)
        try:
            start = int((prefs.get("ui_panel_tabs") or {}).get(pref_key, 0))
        except (TypeError, ValueError):
            start = 0
        self.set_current(start if 0 <= start < len(self._titles) else 0, save=False)
        self.retranslate()

    def page(self, i: int) -> QVBoxLayout:
        return self._pages[i]

    def finish(self):
        """Đẩy nội dung mỗi tab lên trên."""
        for lay in self._pages:
            lay.addStretch()

    def set_current(self, i: int, save: bool = True):
        self.stack.setCurrentIndex(i)
        self.buttons[i].setChecked(True)
        if save:
            try:
                prefs.set("ui_panel_tabs", {**(prefs.get("ui_panel_tabs") or {}), self._key: int(i)})
            except Exception:
                pass

    def current(self) -> int:
        return self.stack.currentIndex()

    def show_widget(self, w: QWidget):
        """Mở tab chứa widget ``w`` (vd. khi có sự cố cần người xử lý)."""
        for i in range(self.stack.count()):
            if self.stack.widget(i).isAncestorOf(w):
                self.set_current(i, save=False)
                return

    def retranslate(self):
        for b, t in zip(self.buttons, self._titles):
            b.setText(t())


def move_widgets(src_layout, assignment: dict, tabs: PanelTabs) -> None:
    """Chuyển các widget đã dựng trong ``src_layout`` sang tab theo ``assignment`` {widget: số tab}, giữ thứ tự
    trong ``assignment``. Widget không có trong bảng thì vào tab 0."""
    items = []
    while src_layout.count():
        it = src_layout.takeAt(0)
        if it.widget() is not None:
            items.append(it.widget())
    for w, i in assignment.items():
        tabs.page(i).addWidget(w)
        if w in items:
            items.remove(w)
    for w in items:
        tabs.page(0).addWidget(w)
