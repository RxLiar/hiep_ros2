"""Cho khung bên của các trang cũ co theo bề rộng thật (5.0): nút chia đều, ô chọn thu lại, đoạn giải thích dài gấp vào dấu (i)."""
from __future__ import annotations

from PyQt6.QtCore import QEvent, QObject, Qt
from PyQt6.QtWidgets import QAbstractSpinBox, QBoxLayout, QComboBox, QFormLayout, QLabel, QLineEdit, QPushButton, QScrollArea, QSizePolicy, QVBoxLayout, QWidget

from agv_hmi.ui.i18n import T

_P = QSizePolicy.Policy


def _layout_of(w: QWidget):
    p = w.parentWidget(); top = p.layout() if p is not None else None
    todo = [top] if top is not None else []
    while todo:
        q = todo.pop()
        if q.indexOf(w) >= 0:
            return q
        todo += [q.itemAt(i).layout() for i in range(q.count()) if q.itemAt(i).layout() is not None]
    return None


def fit(root: QWidget) -> None:
    for f in root.findChildren(QFormLayout):
        f.setRowWrapPolicy(QFormLayout.RowWrapPolicy.WrapLongRows)
    for s in root.findChildren(QAbstractSpinBox):
        if s.maximumWidth() > 5000 and s.minimumWidth() < 100 and not isinstance(s.parentWidget(), QAbstractSpinBox):
            s.setSizePolicy(_P.Ignored, s.sizePolicy().verticalPolicy()); s.setMinimumWidth(76)
    for b in root.findChildren(QPushButton):
        q = _layout_of(b)
        if q is not None and any(q.itemAt(i).spacerItem() is not None for i in range(q.count())) and not isinstance(q, QVBoxLayout):
            continue                                              # hàng có khoảng đệm: nút giữ bề rộng theo chữ
        if b.maximumWidth() > 5000 and b.minimumWidth() < 60:
            b.setSizePolicy(_P.Ignored if b.objectName() != "NavTab" else _P.Expanding, b.sizePolicy().verticalPolicy())
            b.setMinimumWidth(36)
            if not b.toolTip():
                b.setProperty("v5tip", True)
    for c in root.findChildren(QComboBox):
        c.setSizeAdjustPolicy(QComboBox.SizeAdjustPolicy.AdjustToMinimumContentsLengthWithIcon); c.setMinimumContentsLength(5)
        c.setSizePolicy(_P.Expanding if c.maximumWidth() > 5000 else c.sizePolicy().horizontalPolicy(), _P.Fixed)
    for l in root.findChildren(QLabel):
        if isinstance(_layout_of(l), QFormLayout):
            continue
        if len(l.text()) > 26 and "<" not in l.text():
            l.setWordWrap(True)
        if l.wordWrap():
            l.setMinimumWidth(40)
    for e in root.findChildren(QLineEdit):
        if not isinstance(e.parentWidget(), QAbstractSpinBox):
            e.setMinimumWidth(min(e.minimumWidth(), 60))
    for s in root.findChildren(QScrollArea):
        s.setHorizontalScrollBarPolicy(Qt.ScrollBarPolicy.ScrollBarAlwaysOff)


class Hint(QWidget):
    """Nút (i) nhỏ, bấm mới hiện đoạn giải thích."""

    def __init__(self, label: QLabel):
        super().__init__()
        from agv_hmi.ui.v5.widgets import Btn
        v = QVBoxLayout(self); v.setContentsMargins(0, 0, 0, 0); v.setSpacing(2)
        self.b = Btn(T("Hướng dẫn"), "info", "flat", 34, 14); v.addWidget(self.b, 0, Qt.AlignmentFlag.AlignLeft); v.addWidget(label)
        self.l = label; label.setVisible(False); self.b.clicked.connect(lambda: label.setVisible(not label.isVisible()))


def fold(label: QLabel) -> None:
    """Thay nhãn giải thích dài trong bố cục bằng nút (i)."""
    p = label.parentWidget(); lay = p.layout() if p is not None else None
    for q in ([lay] if lay is not None else []) + (p.findChildren(QBoxLayout) if p is not None else []):
        i = q.indexOf(label)
        if i >= 0 and isinstance(q, QBoxLayout):
            q.removeWidget(label); q.insertWidget(i, Hint(label)); return


class Columns(QObject):
    """Xếp các khung thành 2 cột khi vùng chứa đủ rộng, 1 cột khi hẹp."""

    def __init__(self, host: QWidget, grid, boxes: list, need: int = 820):
        super().__init__(host); self.h, self.g, self.b, self.need, self.n = host, grid, boxes, need, 0
        host.installEventFilter(self); self.place(host.width())

    def place(self, w: int) -> None:
        n = 2 if w >= self.need else 1
        if n == self.n:
            return
        self.n = n
        for i, x in enumerate(self.b):
            self.g.removeWidget(x); self.g.addWidget(x, i // n, i % n)

    def eventFilter(self, o, e):
        if e.type() == QEvent.Type.Resize:
            self.place(e.size().width())
        return False
