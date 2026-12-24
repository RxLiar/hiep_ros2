"""Kéo mép cửa sổ không viền để đổi cỡ (5.0). Tám dải mỏng trong suốt ở mép và góc; startSystemResize giao việc kéo cho trình quản lý
cửa sổ nên chạy cả X11 và Wayland, app chỉ vẽ lại theo cỡ mới."""
from __future__ import annotations

from PyQt6.QtCore import QEvent, QObject, Qt
from PyQt6.QtWidgets import QWidget

E, G = 6, 16                 # bề dày dải ở cạnh, cỡ ô ở góc
_ED, _CS = Qt.Edge, Qt.CursorShape
GRIPS = ((_ED.LeftEdge, _CS.SizeHorCursor), (_ED.RightEdge, _CS.SizeHorCursor), (_ED.TopEdge, _CS.SizeVerCursor), (_ED.BottomEdge, _CS.SizeVerCursor),
         (_ED.LeftEdge | _ED.TopEdge, _CS.SizeFDiagCursor), (_ED.RightEdge | _ED.BottomEdge, _CS.SizeFDiagCursor),
         (_ED.RightEdge | _ED.TopEdge, _CS.SizeBDiagCursor), (_ED.LeftEdge | _ED.BottomEdge, _CS.SizeBDiagCursor))


def grip_rect(ed, w: int, h: int) -> tuple[int, int, int, int]:
    L, R, T_, B = _ED.LeftEdge, _ED.RightEdge, _ED.TopEdge, _ED.BottomEdge
    if ed in (L, R):
        return (0 if ed == L else w - E, G, E, h - 2 * G)
    if ed in (T_, B):
        return (G, 0 if ed == T_ else h - E, w - 2 * G, E)
    c = G // 2
    return (0 if ed & L else w - c, 0 if ed & T_ else h - c, c, c)


class _Grip(QWidget):
    def __init__(self, win, ed, cur):
        super().__init__(win); self._ed = ed; self.setCursor(cur)

    def mousePressEvent(self, e):
        h = self.window().windowHandle()
        if e.button() == Qt.MouseButton.LeftButton and h is not None:
            h.startSystemResize(self._ed)


class EdgeResizer(QObject):
    def __init__(self, win: QWidget):
        super().__init__(win)
        self._w, self._g = win, [_Grip(win, e, c) for e, c in GRIPS]
        win.installEventFilter(self); self.place()

    def place(self):
        free = not (self._w.isFullScreen() or self._w.isMaximized())
        for g in self._g:
            g.setVisible(free)
            if free:
                g.setGeometry(*grip_rect(g._ed, self._w.width(), self._w.height())); g.raise_()

    def eventFilter(self, _o, e):
        if e.type() in (QEvent.Type.Resize, QEvent.Type.Show, QEvent.Type.WindowStateChange):
            self.place()
        return False
