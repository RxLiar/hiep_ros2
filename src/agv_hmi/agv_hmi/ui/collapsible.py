"""collapsible.py - toolbars / panels that hide with a slide and come back on click (4.7.0).

* ``CollapsiblePanel``  - wraps a side panel; a slim handle on its inner edge hides / shows it.
                         4.24.1: KÉO thanh đó sang trái/phải để đổi độ rộng panel (nhớ theo máy, nhấp đúp = mặc định).
* ``attach_group_collapse`` / ``make_groups_collapsible`` - click a group-box title to fold it.
* ``collapse_panels``   - collapse / restore every panel inside a page (focus mode).

Collapsed state is remembered in ``~/.agv_hmi/hmi_prefs.json`` (keys ``ui_panels`` / ``ui_groups``).
"""
from __future__ import annotations

from PyQt6.QtCore import QEvent, QObject, QPointF, QRectF, Qt, QTimer, QVariantAnimation, pyqtSignal
from PyQt6.QtGui import QPainter, QPen, QPolygonF
from PyQt6.QtWidgets import QAbstractButton, QGroupBox, QHBoxLayout, QScrollArea, QSizePolicy, QSplitter, QSplitterHandle, QWidget

from agv_hmi.core import prefs
from agv_hmi.ui import anim
from agv_hmi.ui.i18n import T, tr

_BIG = 16777215


def _saved(pref_key: str, key: str) -> bool:
    try:
        return bool((prefs.get(pref_key) or {}).get(key, False))
    except Exception:
        return False


def _save(pref_key: str, key: str, value: bool) -> None:
    if not key:
        return
    try:
        data = dict(prefs.get(pref_key) or {})
        data[key] = bool(value)
        prefs.set(pref_key, data)
    except Exception:
        pass


# ── Edge handle ───────────────────────────────────────────────────────

def paint_grip(p: QPainter, r: QRectF, hover: float, c: dict) -> None:
    """5.4.2: tay kéo có hình ↔ để nhìn là biết kéo được."""
    p.setPen(QPen(anim.mix(c["border"], c["accent"], 0.35 + 0.65 * hover), 1))
    p.setBrush(anim.mix(c["card"], c["accent"], 0.10 + 0.25 * hover)); p.drawRoundedRect(r, 6, 6)
    # hình ↔ đặc, đủ to để nhìn từ xa trên màn hình xe
    p.setPen(Qt.PenStyle.NoPen); p.setBrush(anim.mix(c["muted"], c["accent"], 0.75 + 0.25 * hover))
    x, y, w, a, h, t = r.center().x(), r.center().y(), r.width() / 2.0 - 2.0, 5.5, 6.5, 1.6
    p.drawPolygon(QPolygonF([
        QPointF(x - w, y), QPointF(x - w + a, y - h), QPointF(x - w + a, y - t), QPointF(x + w - a, y - t), QPointF(x + w - a, y - h),
        QPointF(x + w, y), QPointF(x + w - a, y + h), QPointF(x + w - a, y + t), QPointF(x - w + a, y + t), QPointF(x - w + a, y + h)]))


class _EdgeHandle(QAbstractButton):
    """Vạch giữa hai khung. 5.4.2: kéo ở BẤT KỲ chỗ nào trên vạch để đổi độ rộng (con trỏ ↔); chỉ nút mũi tên phía trên
    tay kéo mới ẩn khung, để kéo hụt không làm khung biến mất. Khung đang ẩn: bấm chỗ nào cũng mở lại."""

    WIDTH = 24
    DRAG_PX = 4
    drag_started = pyqtSignal()
    dragged = pyqtSignal(int)          # dịch chuyển (px) từ lúc bấm, dương = sang phải
    drag_finished = pyqtSignal()
    reset_requested = pyqtSignal()

    def __init__(self, side: str, parent=None, foldable: bool = True):
        super().__init__(parent)
        self._press_x: float | None = None
        self._dragging = False
        self._foldable, self._closed = foldable, False
        self._side = side                        # side of the SCREEN the panel lives on
        self._open_dir = 1 if side == "right" else -1
        self._hover = 0.0
        self._flip = 0.0                         # 0 = panel open, 1 = panel hidden
        self.setFixedWidth(self.WIDTH)
        self.setSizePolicy(QSizePolicy.Policy.Fixed, QSizePolicy.Policy.Expanding)
        self.setCursor(Qt.CursorShape.SplitHCursor)
        self.setMouseTracking(True)
        self.setFocusPolicy(Qt.FocusPolicy.NoFocus)
        self._hover_anim = QVariantAnimation(self)
        self._hover_anim.setDuration(anim.DUR_FAST)
        self._hover_anim.valueChanged.connect(self._on_hover)
        self._flip_anim = QVariantAnimation(self)
        self._flip_anim.setEasingCurve(anim.EASE_OUT)
        self._flip_anim.valueChanged.connect(self._on_flip)

    def fold_rect(self) -> QRectF:
        """Nút ẩn / hiện khung."""
        cy = self.height() / 2.0
        return QRectF(1.5, cy - 24, self.width() - 3, 48) if self._closed else QRectF(1.5, cy - 72, self.width() - 3, 36)

    def grip_rect(self) -> QRectF:
        return QRectF(1.5, self.height() / 2.0 - 28, self.width() - 3, 56)

    def _folds(self, pos) -> bool:
        return self._foldable and (self._closed or self.fold_rect().adjusted(-3, -4, 3, 4).contains(pos))

    def _on_hover(self, v):
        self._hover = float(v)
        self.update()

    def _on_flip(self, v):
        self._flip = float(v)
        self.update()

    def set_collapsed(self, collapsed: bool, animate: bool = True):
        end = 1.0 if collapsed else 0.0
        self._closed = bool(collapsed)
        self.setCursor(Qt.CursorShape.PointingHandCursor if collapsed else Qt.CursorShape.SplitHCursor)
        self._flip_anim.stop()
        d = anim.dur(anim.DUR_MED) if animate else 0
        if d == 0:
            self._flip = end
            self.update()
            return
        self._flip_anim.setDuration(d)
        self._flip_anim.setStartValue(self._flip)
        self._flip_anim.setEndValue(end)
        self._flip_anim.start()

    def _go(self, target: float):
        self._hover_anim.stop()
        d = anim.dur(anim.DUR_FAST)
        if d == 0:
            self._hover = target
            self.update()
            return
        self._hover_anim.setDuration(d)
        self._hover_anim.setStartValue(self._hover)
        self._hover_anim.setEndValue(target)
        self._hover_anim.start()

    def enterEvent(self, e):
        self._go(1.0)
        super().enterEvent(e)

    # 4.24.1: kéo để đổi độ rộng; 5.4.2: chỉ nút mũi tên mới ẩn / hiện
    def mousePressEvent(self, e):
        if e.button() == Qt.MouseButton.LeftButton:
            self._press_x = e.globalPosition().x()
            self._dragging = False
            self._press_fold = self._folds(e.position())
        super().mousePressEvent(e)

    def mouseMoveEvent(self, e):
        if self._press_x is not None:
            dx = e.globalPosition().x() - self._press_x
            if not self._dragging and abs(dx) >= self.DRAG_PX:
                self._dragging = True
                self.setCursor(Qt.CursorShape.SplitHCursor)
                self.drag_started.emit()
            if self._dragging:
                self.dragged.emit(int(dx))
                return
        elif not self._closed:
            self.setCursor(Qt.CursorShape.PointingHandCursor if self._folds(e.position()) else Qt.CursorShape.SplitHCursor)
        super().mouseMoveEvent(e)

    def mouseReleaseEvent(self, e):
        was = self._dragging
        self._press_x, self._dragging = None, False
        if was:
            self.setDown(False)                 # không coi là bấm -> không ẩn panel
            self.setCursor(Qt.CursorShape.SplitHCursor)
            self.drag_finished.emit()
            return
        if not getattr(self, "_press_fold", True):
            self.setDown(False)
            return
        super().mouseReleaseEvent(e)

    def mouseDoubleClickEvent(self, e):
        if not self._folds(e.position()):
            self.reset_requested.emit()

    def leaveEvent(self, e):
        self._go(0.0)
        super().leaveEvent(e)

    def paintEvent(self, _e):
        p = QPainter(self)
        p.setRenderHint(QPainter.RenderHint.Antialiasing)
        c = anim.theme_colors()
        p.fillRect(self.rect(), anim.mix(c["bg_deep"], c["hover"], self._hover * 0.8))
        p.setPen(QPen(c["border"], 1))
        edge = 0.5 if self._side == "right" else self.width() - 0.5
        p.drawLine(QPointF(edge, 0), QPointF(edge, self.height()))

        if not self._closed:
            paint_grip(p, self.grip_rect(), self._hover, c)
        if not self._foldable:
            return
        pill = self.fold_rect(); cx, cy = pill.center().x(), pill.center().y()
        fill = anim.mix(c["card"], c["accent"], self._hover * 0.20)
        p.setPen(QPen(anim.mix(c["border"], c["accent"], self._hover), 1))
        p.setBrush(fill)
        p.drawRoundedRect(pill, 6, 6)

        direction = self._open_dir * (1.0 - 2.0 * self._flip)
        pen = QPen(anim.mix(c["muted"], c["accent"], self._hover), 2)
        pen.setCapStyle(Qt.PenCapStyle.RoundCap)
        pen.setJoinStyle(Qt.PenJoinStyle.RoundJoin)
        p.setPen(pen)
        p.setBrush(Qt.BrushStyle.NoBrush)
        p.translate(cx, cy)
        p.scale(direction, 1.0)
        p.drawPolyline([QPointF(-2.5, -6), QPointF(2.5, 0), QPointF(-2.5, 6)])


# ── Clip area ─────────────────────────────────────────────────────────

class _Clip(QWidget):
    """Fixed-width window onto the content; the content keeps its size and slides out."""

    def __init__(self, side: str, parent=None):
        super().__init__(parent)
        self._side = side
        self._content: QWidget | None = None

    def set_content(self, content: QWidget):
        self._content = content
        content.setParent(self)
        self._place()

    def resizeEvent(self, e):
        super().resizeEvent(e)
        self._place()

    def _place(self):
        c = self._content
        if c is None:
            return
        w = c.width()
        x = 0 if self._side == "left" else self.width() - w
        c.setGeometry(x, 0, w, self.height())


# ── Collapsible side panel ────────────────────────────────────────────

class CollapsiblePanel(QWidget):
    """Side panel with a hide / show handle.

    ``side`` is the side of the screen the panel sits on ("left" or "right"). ``key`` makes the
    state persistent. The panel keeps ``expanded_width`` when open and 0 when hidden (the handle
    stays so it can be opened again).
    """

    def __init__(self, content: QWidget, expanded_width: int, side: str = "right",
                 key: str = "", parent=None, foldable: bool = True):
        super().__init__(parent)
        self._side = side
        self._key = key
        self._default_w = int(expanded_width)
        self._expanded_w = self._load_width(key, int(expanded_width))
        self._content = content
        self._collapsed = False
        self._drag_w0 = self._expanded_w
        self._fit: PanelFit | None = None              # 5.3: giữ cho khung không tràn khỏi cửa sổ

        self._clip = _Clip(side, self)
        content.setFixedWidth(self._expanded_w)
        self._clip.set_content(content)
        self._clip.setFixedWidth(self._expanded_w)

        for sa in ([content] if isinstance(content, QScrollArea) else []) + content.findChildren(QScrollArea):
            ScrollIfCut(sa)
        self._handle = _EdgeHandle(side, self, foldable); self._foldable = foldable
        self._handle.clicked.connect(self.toggle)
        self._handle.drag_started.connect(self._on_drag_start)
        self._handle.dragged.connect(self._on_drag)
        self._handle.drag_finished.connect(self._on_drag_end)
        self._handle.reset_requested.connect(self._on_reset)
        self._update_tip()

        lay = QHBoxLayout(self)
        lay.setContentsMargins(0, 0, 0, 0)
        lay.setSpacing(0)
        if side == "right":
            lay.addWidget(self._handle)
            lay.addWidget(self._clip)
        else:
            lay.addWidget(self._clip)
            lay.addWidget(self._handle)
        self.setSizePolicy(QSizePolicy.Policy.Fixed, QSizePolicy.Policy.Expanding)

        self._anim = QVariantAnimation(self)
        self._anim.setEasingCurve(anim.EASE_INOUT)
        self._anim.valueChanged.connect(lambda v: self._clip.setFixedWidth(int(v)))
        self._anim.finished.connect(self._finish)

        if foldable and key and _saved("ui_panels", key):
            self.set_collapsed(True, animate=False, persist=False)

    # 4.24.1: độ rộng kéo được -------------------------------------
    MIN_W = 220                                   # cửa sổ quá hẹp mới thu tới đây
    DRAG_MIN = 280                                # 5.4.2: kéo tay không hẹp hơn mức này, vì nội dung bắt đầu bị cắt

    def user_width(self) -> int | None:
        """Bề rộng người dùng đã tự kéo, None nếu chưa kéo lần nào."""
        try:
            return int((prefs.get("ui_panel_widths") or {})[self._key])
        except Exception:
            return None

    def _on_reset(self) -> None:
        self.set_expanded_width(self._default_w)
        try:
            prefs.set("ui_panel_widths", {k: v for k, v in (prefs.get("ui_panel_widths") or {}).items() if k != self._key})
        except Exception:
            pass

    def _max_w(self) -> int:
        win = self.window()
        ww = win.width() if win is not None and win.width() > 0 else 1600
        return max(self.MIN_W + 40, int(ww * 0.65))

    @staticmethod
    def _load_width(key: str, default: int) -> int:
        try:
            w = int((prefs.get("ui_panel_widths") or {}).get(key, default)) if key else default
        except Exception:
            w = default
        return max(CollapsiblePanel.MIN_W, min(1400, w))

    def _save_width(self) -> None:
        if not self._key:
            return
        try:
            data = dict(prefs.get("ui_panel_widths") or {})
            data[self._key] = int(self._expanded_w)
            prefs.set("ui_panel_widths", data)
        except Exception:
            pass

    def set_expanded_width(self, w: int) -> None:
        w = max(self.MIN_W, min(self._max_w(), int(w)))
        if self._fit is not None:
            w = min(w, self._fit.room_for(self))
        self._expanded_w = w
        self._show_width(w)
        if self._fit is not None:
            self._fit.apply()

    def shown_width(self) -> int:
        """Bề rộng đang hiện: bằng bề rộng người dùng chọn, hoặc hẹp hơn khi cửa sổ không đủ chỗ."""
        return self._content.width()

    def _show_width(self, w: int) -> None:
        self._content.setFixedWidth(w)
        if not self._collapsed:
            self._anim.stop()
            self._clip.setFixedWidth(w)
        self._clip._place()

    def _on_drag_start(self):
        if self._collapsed:                       # kéo khi đang ẩn: mở ra rồi kéo
            self.set_collapsed(False, animate=False)
        self._drag_w0 = self.shown_width()               # 5.4.2: từ bề rộng ĐANG hiện, nếu không kéo một đoạn đầu không thấy gì

    def _on_drag(self, dx: int):
        self.set_expanded_width(max(min(self.DRAG_MIN, self._default_w), self._drag_w0 + (-dx if self._side == "right" else dx)))

    def _on_drag_end(self):
        self._save_width()

    # public ---------------------------------------------------------
    def is_collapsed(self) -> bool:
        return self._collapsed

    def content(self) -> QWidget:
        return self._content

    def expanded_width(self) -> int:
        return self._expanded_w

    def toggle(self):
        self.set_collapsed(not self._collapsed)

    def set_collapsed(self, collapsed: bool, animate: bool = True, persist: bool = True):
        collapsed = bool(collapsed)
        if collapsed == self._collapsed:
            return
        self._collapsed = collapsed
        self._handle.set_collapsed(collapsed, animate)
        self._update_tip()
        if not collapsed:
            self._content.show()
        if not collapsed and self._fit is not None:
            self._fit.apply()
        target = 0 if collapsed else self.shown_width()
        self._anim.stop()
        d = anim.dur(anim.DUR_MED) if animate else 0
        if d == 0:
            self._clip.setFixedWidth(target)
            self._finish()
        else:
            self._anim.setDuration(d)
            self._anim.setStartValue(self._clip.width())
            self._anim.setEndValue(target)
            self._anim.start()
        if persist:
            _save("ui_panels", self._key, collapsed)
        if collapsed and self._fit is not None:
            self._fit.apply()

    def retranslate(self):
        self._update_tip()

    # internals ------------------------------------------------------
    def _finish(self):
        if self._collapsed:
            self._content.hide()
        else:
            self._content.show()

    def _update_tip(self):
        hint = tr("panel_drag_hint")
        self._handle.setToolTip(tr("panel_show") if self._collapsed else hint + ("\n" + T("Nút mũi tên: ẩn khung") if self._foldable else ""))


class ScrollIfCut(QObject):
    """5.4.2: nội dung không thể co vừa khung thì cho cuộn ngang, thay vì cắt mất phần bên phải mà không báo."""

    def __init__(self, area: QScrollArea):
        super().__init__(area)
        self._a = area; area.installEventFilter(self)
        if area.widget() is not None:
            area.widget().installEventFilter(self)

    def eventFilter(self, _o, e):
        if e.type() in (QEvent.Type.Resize, QEvent.Type.LayoutRequest, QEvent.Type.Show):
            QTimer.singleShot(0, self._check)
        return False

    def _check(self):
        try:
            w = self._a.widget()
            cut = w is not None and w.minimumSizeHint().width() > self._a.viewport().width() + 2
            want = Qt.ScrollBarPolicy.ScrollBarAsNeeded if cut else Qt.ScrollBarPolicy.ScrollBarAlwaysOff
            if self._a.horizontalScrollBarPolicy() != want:
                self._a.setHorizontalScrollBarPolicy(want)
        except RuntimeError:                       # khung đã bị xoá
            pass


class PanelFit(QObject):
    """5.3: trang có khung hai bên. Cửa sổ hẹp, hoặc khung đã được kéo rộng ở màn hình lớn hơn, thì thu khung lại cho vừa,
    không để khung bên phải tràn ra ngoài cửa sổ. Bề rộng người dùng chọn vẫn được nhớ, cửa sổ rộng ra là trở lại như cũ."""

    def __init__(self, page: QWidget, right: CollapsiblePanel, left: CollapsiblePanel | None = None, middle: int = 300,
                 right_min: int = 316, left_min: int = 276):
        super().__init__(page)
        self._page, self._r, self._l, self._mid, self._rmin, self._lmin = page, right, left, middle, right_min, left_min
        self._busy = self._auto = False                       # _auto: khung trái đang tự ẩn vì hết chỗ
        for p in self._panels():
            p._fit = self
        page.installEventFilter(self)

    def _panels(self):
        return [p for p in (self._l, self._r) if p is not None]

    def eventFilter(self, _o, e):
        if e.type() in (QEvent.Type.Resize, QEvent.Type.Show):
            self.apply()
        return False

    def _avail(self) -> int:
        return self._page.width() - self._mid - sum(p._handle.width() for p in self._panels())

    def room_for(self, p: CollapsiblePanel) -> int:
        """Rộng nhất mà khung này được kéo tới."""
        o = self._l if p is self._r else self._r
        other = 0 if o is None or o.is_collapsed() else min(o.expanded_width(), self._lmin if o is self._l else self._rmin)
        return max(p.MIN_W, self._avail() - other)

    def apply(self):
        if self._busy or self._page.width() < 200:
            return
        self._busy = True
        try:
            room, r, l = self._avail(), self._r, self._l
            if l is not None and (not l.is_collapsed() or self._auto):
                tight = not r.is_collapsed() and room < min(self._rmin, r.expanded_width()) + min(self._lmin, l.expanded_width())
                if tight != self._auto:
                    self._auto = tight
                    l.set_collapsed(tight, animate=False, persist=False)
            lw = 0 if l is None or l.is_collapsed() else l.expanded_width()
            if not r.is_collapsed():
                rw = min(r.expanded_width(), max(CollapsiblePanel.MIN_W, room - min(lw, self._lmin)))     # khung phải (công cụ) được ưu tiên chỗ
                r._show_width(rw)
                room -= rw
            if lw:
                l._show_width(min(lw, max(CollapsiblePanel.MIN_W, room)))
        finally:
            self._busy = False


def collapse_panels(widget: QWidget, collapse: bool, animate: bool = True,
                    only: list | None = None) -> list:
    """Collapse (or restore) the panels inside ``widget``. Returns the panels that changed."""
    changed = []
    panels = only if only is not None else widget.findChildren(CollapsiblePanel)
    for p in panels:
        if p.is_collapsed() != collapse:
            p.set_collapsed(collapse, animate=animate, persist=False)
            changed.append(p)
    return changed


# ── Collapsible group boxes ───────────────────────────────────────────

class _Chevron(QWidget):
    def __init__(self, parent):
        super().__init__(parent)
        self.setAttribute(Qt.WidgetAttribute.WA_TransparentForMouseEvents)
        self.setFixedSize(14, 14)
        self._t = 0.0                     # 0 = open (v), 1 = folded (>)

    def set_t(self, t: float):
        self._t = t
        self.update()

    def paintEvent(self, _e):
        p = QPainter(self)
        p.setRenderHint(QPainter.RenderHint.Antialiasing)
        c = anim.theme_colors()
        p.fillRect(self.rect(), c["bg"])          # hides the box border behind the chevron
        pen = QPen(c["muted"], 1.8)
        pen.setCapStyle(Qt.PenCapStyle.RoundCap)
        pen.setJoinStyle(Qt.PenJoinStyle.RoundJoin)
        p.setPen(pen)
        p.translate(self.width() / 2.0, self.height() / 2.0)
        p.rotate(-90.0 * self._t)
        p.drawPolyline([QPointF(-4, -2), QPointF(0, 2), QPointF(4, -2)])


class GroupCollapser(QObject):
    """Makes a QGroupBox fold when its title row is clicked."""

    def __init__(self, box: QGroupBox, key: str = ""):
        super().__init__(box)
        self.box = box
        self.key = key
        self.collapsed = False
        self._hidden: list[QWidget] = []
        self._expanded_h = 0
        self._chev = _Chevron(box)
        self._chev.show()
        self._anim = QVariantAnimation(self)
        self._anim.setEasingCurve(anim.EASE_INOUT)
        self._anim.valueChanged.connect(self._on_value)
        self._anim.finished.connect(self._finish)
        box.installEventFilter(self)
        box.setProperty("_group_collapser", True)
        self._place()
        if key and _saved("ui_groups", key):
            QTimer.singleShot(0, lambda: self.set_collapsed(True, animate=False, persist=False))

    def _header_h(self) -> int:
        return max(20, self.box.contentsRect().top())

    def _collapsed_h(self) -> int:
        return max(18, self._header_h() - 2)

    def _place(self):
        self._chev.move(self.box.width() - 30, max(3, min(self._header_h(), 40) // 2 - 7))
        self._chev.raise_()

    def eventFilter(self, obj, ev):
        if obj is self.box:
            t = ev.type()
            if t in (QEvent.Type.Resize, QEvent.Type.Show):
                self._place()
            elif (t == QEvent.Type.MouseButtonRelease
                  and ev.button() == Qt.MouseButton.LeftButton
                  and ev.position().y() <= self._header_h()
                  and self.box.rect().contains(ev.position().toPoint())):
                self.toggle()
        return False

    def toggle(self):
        self.set_collapsed(not self.collapsed)

    def _children(self) -> list[QWidget]:
        return [w for w in self.box.findChildren(
            QWidget, options=Qt.FindChildOption.FindDirectChildrenOnly) if w is not self._chev]

    def set_collapsed(self, collapsed: bool, animate: bool = True, persist: bool = True):
        collapsed = bool(collapsed)
        if collapsed == self.collapsed:
            return
        self.collapsed = collapsed
        box, lay = self.box, self.box.layout()
        self._anim.stop()
        if collapsed:
            self._expanded_h = max(box.sizeHint().height(), box.height())
            self._hidden = [w for w in self._children() if w.isVisibleTo(box)]
            if lay is not None:
                lay.setEnabled(False)          # freeze children while the box shrinks
            start, end = box.height(), self._collapsed_h()
        else:
            for w in self._hidden:
                w.show()
            start, end = box.height(), self._expanded_h or box.sizeHint().height()
        d = anim.dur(anim.DUR_MED) if animate else 0
        if d == 0:
            self._on_value(end)
            self._chev.set_t(1.0 if collapsed else 0.0)
            self._finish()
        else:
            self._anim.setDuration(d)
            self._anim.setStartValue(start)
            self._anim.setEndValue(end)
            self._anim.start()
        if persist:
            _save("ui_groups", self.key, collapsed)

    def _on_value(self, v):
        h = int(v)
        self.box.setFixedHeight(h)
        span = max(1, self._expanded_h - self._collapsed_h())
        frac = (h - self._collapsed_h()) / span
        self._chev.set_t(1.0 - max(0.0, min(1.0, frac)))

    def _finish(self):
        box, lay = self.box, self.box.layout()
        if self.collapsed:
            for w in self._hidden:
                w.hide()
            self._chev.set_t(1.0)
        else:
            box.setMinimumHeight(0)
            box.setMaximumHeight(_BIG)
            if lay is not None:
                lay.setEnabled(True)
                lay.activate()
            self._chev.set_t(0.0)


def attach_group_collapse(box: QGroupBox, key: str = "") -> GroupCollapser | None:
    if box is None or box.layout() is None:
        return None
    for ch in box.children():
        if isinstance(ch, GroupCollapser):
            return ch
    return GroupCollapser(box, key)


def make_groups_collapsible(container: QWidget, prefix: str) -> list[GroupCollapser]:
    """Make every top-level QGroupBox in ``container`` foldable (nested ones are left alone)."""
    out = []
    boxes = container.findChildren(QGroupBox)
    for i, g in enumerate(boxes):
        p = g.parentWidget()
        nested = False
        while p is not None and p is not container:
            if isinstance(p, QGroupBox):
                nested = True
                break
            p = p.parentWidget()
        if nested:
            continue
        c = attach_group_collapse(g, f"{prefix}.{i}")
        if c is not None:
            out.append(c)
    return out


# ── 4.24.1: thanh chia kéo được, nhớ kích thước ───────────────────────

class _GripHandle(QSplitterHandle):
    def __init__(self, o, sp):
        super().__init__(o, sp); self._hv = 0.0; self.setCursor(Qt.CursorShape.SplitHCursor); self.setToolTip(tr("panel_drag_hint"))

    def enterEvent(self, e): self._hv = 1.0; self.update(); super().enterEvent(e)
    def leaveEvent(self, e): self._hv = 0.0; self.update(); super().leaveEvent(e)
    def mouseDoubleClickEvent(self, _e): self.splitter().reset()

    def paintEvent(self, _e):
        p = QPainter(self); p.setRenderHint(QPainter.RenderHint.Antialiasing); c = anim.theme_colors()
        p.fillRect(self.rect(), anim.mix(c["bg_deep"], c["hover"], self._hv * 0.8))
        paint_grip(p, QRectF(1.5, self.height() / 2.0 - 28, self.width() - 3, 56), self._hv, c)


class GripSplitter(QSplitter):
    """5.4.2: QSplitter ngang có tay kéo nhìn thấy được, nhớ kích thước (prefs ui_splitters[key]), bấm đúp = mặc định."""

    def __init__(self, key: str, stretches: list, parent=None):
        super().__init__(Qt.Orientation.Horizontal, parent)
        self._key, self._st = key, stretches
        self.setChildrenCollapsible(False); self.setHandleWidth(_EdgeHandle.WIDTH)
        self.splitterMoved.connect(self._save)

    def createHandle(self):
        return _GripHandle(self.orientation(), self)

    def restore(self) -> None:
        for i, n in enumerate(self._st):
            self.setStretchFactor(i, int(n))
        try:
            sz = (prefs.get("ui_splitters") or {}).get(self._key)
            if sz and len(sz) == self.count():
                self.setSizes([int(x) for x in sz])
        except Exception:
            pass

    def reset(self) -> None:
        k = max(1, sum(self._st)); self.setSizes([int(self.width() * n / k) for n in self._st]); self._save()

    def _save(self, *_):
        try:
            prefs.set("ui_splitters", {**(prefs.get("ui_splitters") or {}), self._key: self.sizes()})
        except Exception:
            pass


def persistent_splitter(key: str, widgets: list, stretches: list | None = None, min_w: int = 260):
    """GripSplitter chứa sẵn ``widgets``."""
    sp = GripSplitter(key, stretches or [1] * len(widgets))
    for w in widgets:
        w.setMinimumWidth(min_w)
        sp.addWidget(w)
    sp.restore()
    return sp
