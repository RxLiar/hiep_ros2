"""Khối giao diện dùng chung của HMI 5.0: nút lớn, công tắc, bộ tăng giảm, thanh chọn, thẻ thiết lập kiểu Windows 11."""
from __future__ import annotations

from PyQt6.QtCore import QEvent, QPointF, QRectF, QSize, Qt, QVariantAnimation, pyqtSignal
from PyQt6.QtGui import QColor, QFont, QFontMetrics, QPainter, QPen
from PyQt6.QtWidgets import (QAbstractButton, QAbstractSpinBox, QComboBox, QDoubleSpinBox, QFrame, QHBoxLayout, QLabel, QLineEdit, QPushButton,
                             QSizePolicy, QVBoxLayout, QWidget)

from agv_hmi.ui import anim
from agv_hmi.ui.v5 import theme as TH
from agv_hmi.ui.v5.icons import Icon, paint_icon


def font(px: float, bold: bool = False) -> QFont:
    f = QFont("Be Vietnam Pro"); f.setPixelSize(TH.px(px)); f.setWeight(QFont.Weight.DemiBold if bold else QFont.Weight.Normal)
    return f


class Label(QLabel):
    """Chữ theo cỡ / màu trong bộ màu."""

    def __init__(self, text: str = "", px: float = 15, token: str = "ink", bold: bool = False, wrap: bool = False, parent=None):
        super().__init__(text, parent)
        self._px, self._tok, self._b = px, token, bold
        self.setWordWrap(wrap)
        TH.bus.changed.connect(self._style)
        self._style()

    def set_token(self, token: str):
        if token != self._tok:
            self._tok = token; self._style()

    def _style(self):
        try:
            col = self._tok if self._tok.startswith("#") else TH.css(self._tok)
            TH.raw_css(self, f"color:{col};font-size:{TH.px(self._px)}px;font-weight:{600 if self._b else 400};background:transparent;")
        except RuntimeError:
            pass


class Btn(QAbstractButton):
    """Nút vẽ tay: kind = plain | primary | ok | danger | flat; big = nút chính cỡ lớn."""

    def __init__(self, text: str = "", icon: str = "", kind: str = "plain", h: int = 48, px: float = 16, parent=None):
        super().__init__(parent)
        self._icon, self._kind, self._h, self._px = icon, kind, h, px
        self.setText(text)
        self.setProperty("v5paint", True)
        self.setCursor(Qt.CursorShape.PointingHandCursor)
        self.setSizePolicy(QSizePolicy.Policy.Minimum, QSizePolicy.Policy.Fixed)
        self.setMinimumHeight(h)
        self._hov = False

    def set_icon(self, name: str):
        self._icon = name; self.updateGeometry(); self.update()

    def set_kind(self, kind: str):
        if kind != self._kind:
            self._kind = kind; self.update()

    def setText(self, t: str):  # noqa: N802
        if t != self.text():
            super().setText(t); self.updateGeometry()

    def _isz(self) -> float:
        return TH.px(self._px) * 1.35

    def sizeHint(self) -> QSize:
        w = QFontMetrics(font(self._px, True)).horizontalAdvance(self.text()) if self.text() else 0
        i = self._isz() if self._icon else 0
        gap = TH.px(9) if self.text() and self._icon else 0
        return QSize(int(w + i + gap + (max(20, self._h * 0.42) * 2 if self.text() else self._h - i)), self._h)

    def minimumSizeHint(self) -> QSize:
        s = self.sizeHint()
        return QSize(min(s.width(), 60 if self._icon else 40), self._h)

    def enterEvent(self, e): self._hov = True; self.update(); super().enterEvent(e)
    def leaveEvent(self, e): self._hov = False; self.update(); super().leaveEvent(e)

    def paintEvent(self, _e):
        p = QPainter(self); p.setRenderHint(QPainter.RenderHint.Antialiasing)
        on, k = self.isEnabled(), self._kind
        fill = {"primary": "blue", "ok": "ok", "stop": "stop"}.get(k)
        if self.isCheckable() and self.isChecked():
            fill = "blue"
        r = QRectF(self.rect()).adjusted(1, 1, -1, -1)
        rad = min(16.0, self._h * 0.22)
        if fill:
            bg = TH.c(fill if on else "line")
            if on and (self._hov or self.isDown()):
                bg = anim.mix(bg, QColor("#000000"), 0.16 if self.isDown() else 0.08)
            fg, edge = (QColor("#FFFFFF") if on else TH.c("mut")), None
        else:
            bg = TH.c("soft" if self.isDown() else "hover" if self._hov and on else "card")
            if k == "flat" and not self._hov:
                bg.setAlpha(0)
            fg = TH.c({"danger": "stop", "flat": "blue"}.get(k, "ink") if on else "mut")
            edge = None if k == "flat" else TH.c({"danger": "stop"}.get(k, "shade") if on else "line")
        p.setPen(QPen(edge, 1.5) if edge else Qt.PenStyle.NoPen); p.setBrush(bg); p.drawRoundedRect(r, rad, rad)
        if not on:
            fg.setAlphaF(0.75)
        f = font(self._px, True); fm = QFontMetrics(f); i = self._isz() if self._icon else 0
        gap = TH.px(9) if self.text() and self._icon else 0
        avail = self.width() - 16 - i - gap
        t = fm.elidedText(self.text(), Qt.TextElideMode.ElideRight, int(avail)) if self.text() else ""
        w = i + gap + fm.horizontalAdvance(t)
        x = (self.width() - w) / 2
        if self._icon:
            paint_icon(p, self._icon, x, (self.height() - i) / 2, i, fg, 2.0)
        p.setPen(fg); p.setFont(f)
        p.drawText(QRectF(x + i + gap, 0, self.width(), self.height()), Qt.AlignmentFlag.AlignVCenter | Qt.AlignmentFlag.AlignLeft, t)
        if self.hasFocus() and self.focusPolicy() & Qt.FocusPolicy.TabFocus:
            p.setPen(QPen(TH.c("blue"), 2, Qt.PenStyle.DotLine)); p.setBrush(Qt.BrushStyle.NoBrush); p.drawRoundedRect(r.adjusted(3, 3, -3, -3), rad, rad)
        p.end()


class Switch(QAbstractButton):
    def __init__(self, on: bool = False, parent=None):
        super().__init__(parent)
        self.setCheckable(True); self.setChecked(on)
        self.setProperty("v5paint", True)
        self.setFixedSize(52, 32); self.setCursor(Qt.CursorShape.PointingHandCursor)
        self._t = 1.0 if on else 0.0
        self._a = QVariantAnimation(self); self._a.valueChanged.connect(self._step)
        self.toggled.connect(self._go)

    def _step(self, v): self._t = float(v); self.update()

    def _go(self, on):
        d = anim.dur(anim.DUR_FAST) if self.isVisible() else 0
        self._a.stop()
        if not d:
            self._step(1.0 if on else 0.0); return
        self._a.setDuration(d); self._a.setStartValue(self._t); self._a.setEndValue(1.0 if on else 0.0); self._a.start()

    def paintEvent(self, _e):
        p = QPainter(self); p.setRenderHint(QPainter.RenderHint.Antialiasing)
        r = QRectF(2, 3, 48, 26); on = TH.c("blue" if self.isEnabled() else "shade"); off = TH.c("mut" if self.isEnabled() else "shade")
        card = TH.c("card")
        p.setPen(QPen(anim.mix(off, on, self._t), 2)); p.setBrush(anim.mix(card, on, self._t)); p.drawRoundedRect(r, 13, 13)
        p.setPen(Qt.PenStyle.NoPen); p.setBrush(anim.mix(off, QColor("#FFFFFF"), self._t))
        rad = 7.5 + self._t
        p.drawEllipse(QPointF(15 + 22 * self._t, 16), rad, rad); p.end()


class _NoWheel:
    """Cuộn trang bằng chuột / ngón tay không vô tình đổi số khi con trỏ đi qua ô."""

    def wheelEvent(self, e):
        e.ignore()


class Select(_NoWheel, QComboBox):
    def __init__(self, items=(), value=None, parent=None):
        super().__init__(parent)
        self.setMinimumHeight(42); self.setMinimumWidth(150)
        for text, data in items:
            self.addItem(text, data)
        if value is not None:
            self.set_value(value)

    def set_value(self, v):
        i = self.findData(v)
        if i >= 0:
            self.setCurrentIndex(i)

    def value(self): return self.currentData()


class Stepper(QFrame):
    """Số kèm nút trừ / cộng to, vẫn gõ số trực tiếp được."""
    changed = pyqtSignal(float)

    def __init__(self, value=0.0, lo=0.0, hi=100.0, step=1.0, dec=0, unit="", special="", parent=None):
        super().__init__(parent)
        self.setObjectName("V5Step")
        lay = QHBoxLayout(self); lay.setContentsMargins(0, 0, 0, 0); lay.setSpacing(4)
        self._m, self._p = Btn("", "minus", h=42, px=14), Btn("", "plus", h=42, px=14)
        self.box = _Spin(); self.box.setDecimals(dec); self.box.setRange(lo, hi); self.box.setSingleStep(step)
        self.box.setButtonSymbols(QAbstractSpinBox.ButtonSymbols.NoButtons); self.box.setKeyboardTracking(False)
        self.box.setAlignment(Qt.AlignmentFlag.AlignCenter); self.box.setFixedHeight(42); self.box.setMinimumWidth(TH.px(104))
        self.box.setSuffix(f" {unit}" if unit else "")
        if special:
            self.box.setSpecialValueText(special)
        TH.raw_css(self.box, "padding:0 6px;")
        self.box.setValue(float(value))
        for b, s in ((self._m, -1), (self._p, 1)):
            b.setFixedWidth(44); b.setAutoRepeat(True); b.setAutoRepeatDelay(400); b.setAutoRepeatInterval(80)
            b.clicked.connect(lambda _=False, k=s: self.box.stepBy(k))
        lay.addWidget(self._m); lay.addWidget(self.box); lay.addWidget(self._p)
        self.box.valueChanged.connect(self.changed)

    def value(self) -> float: return self.box.value()

    def setValue(self, v):  # noqa: N802
        self.box.setValue(float(v))


class _Spin(_NoWheel, QDoubleSpinBox):
    pass


class Seg(QWidget):
    """Thanh chọn một trong vài mục."""
    changed = pyqtSignal(object)

    def __init__(self, items, value=None, h: int = 42, icons=None, px: float = 15, parent=None):
        super().__init__(parent)
        self._items, self._h, self._icons, self._px = list(items), h, icons or {}, px
        self._v = value if value is not None else (self._items[0][1] if self._items else None)
        self._badge: dict = {}
        self.setProperty("v5paint", True)
        self.setCursor(Qt.CursorShape.PointingHandCursor)
        self.setFixedHeight(h + 8)
        self.setSizePolicy(QSizePolicy.Policy.Maximum, QSizePolicy.Policy.Fixed)

    def set_items(self, items, value=None):
        self._items = list(items)
        if value is not None:
            self._v = value
        self.updateGeometry(); self.update()

    def relang(self, look):
        """Đổi ngôn ngữ khi đang chạy (v5/relang.py)."""
        self.set_items([(look.item(t), v) for t, v in self._items])

    def value(self): return self._v

    def set_value(self, v, emit=False):
        if v != self._v:
            self._v = v; self.update()
            if emit:
                self.changed.emit(v)

    def set_badge(self, v, n: int):
        self._badge[v] = int(n); self.updateGeometry(); self.update()

    def _text(self, t, v):
        n = self._badge.get(v, 0)
        return f"{t}  {n}" if n else t

    def _ws(self):
        fm = QFontMetrics(font(self._px, True)); i = TH.px(self._px) * 1.4
        return [fm.horizontalAdvance(self._text(t, v)) + 34 + (i + 6 if v in self._icons else 0) for t, v in self._items]

    def sizeHint(self) -> QSize:
        return QSize(int(sum(self._ws())) + 10, self._h + 8)

    def minimumSizeHint(self) -> QSize:
        return QSize(min(60 * len(self._items) + 10, self.sizeHint().width()), self._h + 8)

    def _rects(self):
        ws = self._ws(); tot = sum(ws) or 1; k = min(1.0, (self.width() - 10) / tot); x = 5.0; out = []
        for w in ws:
            out.append(QRectF(x, 4, w * k, self._h)); x += w * k
        return out

    def mousePressEvent(self, e):
        for r, (_t, v) in zip(self._rects(), self._items):
            if r.contains(e.position()):
                self.set_value(v, True); break

    def paintEvent(self, _e):
        p = QPainter(self); p.setRenderHint(QPainter.RenderHint.Antialiasing)
        w = self.sizeHint().width()
        p.setPen(QPen(TH.c("line"), 1)); p.setBrush(TH.c("card")); p.drawRoundedRect(QRectF(0.5, 0.5, min(w, self.width()) - 1, self.height() - 1), 11, 11)
        f = font(self._px, True); p.setFont(f); fm = QFontMetrics(f); i = TH.px(self._px) * 1.4
        for r, (t, v) in zip(self._rects(), self._items):
            on = v == self._v
            if on:
                p.setPen(Qt.PenStyle.NoPen); p.setBrush(TH.c("blue")); p.drawRoundedRect(r, 8, 8)
            fg = QColor("#FFFFFF") if on else TH.c("mut"); p.setPen(fg); rr = QRectF(r)
            if v in self._icons:
                txt = fm.elidedText(self._text(t, v), Qt.TextElideMode.ElideRight, int(max(0, r.width() - i - 26)))
                x = r.center().x() - (i + 6 + fm.horizontalAdvance(txt)) / 2
                paint_icon(p, self._icons[v], x, r.center().y() - i / 2, i, fg, 2.0)
                rr.setLeft(x + i + 6); p.setPen(fg)
                p.drawText(rr, Qt.AlignmentFlag.AlignVCenter | Qt.AlignmentFlag.AlignLeft, txt)
            else:
                p.drawText(rr, Qt.AlignmentFlag.AlignCenter, fm.elidedText(self._text(t, v), Qt.TextElideMode.ElideRight, int(r.width() - 10)))
        p.end()


class Tag(QLabel):
    """Nhãn trạng thái nhỏ: ok | warn | stop | info | off."""

    def __init__(self, text="", tone="info", parent=None):
        super().__init__(text, parent)
        self._tone = tone
        TH.bus.changed.connect(self._style); self._style()
        self.setSizePolicy(QSizePolicy.Policy.Maximum, QSizePolicy.Policy.Maximum)

    def set(self, text: str, tone: str):
        self.setText(text); self.setVisible(bool(text))
        if tone != self._tone:
            self._tone = tone; self._style()

    def _style(self):
        fg, bg = {"ok": ("ok", "oksoft"), "warn": ("warnink", "warnsoft"), "stop": ("stop", "stopsoft"), "off": ("mut", "hover")}.get(self._tone, ("blue", "soft"))
        try:
            TH.raw_css(self, f"color:{TH.css(fg)};background:{TH.css(bg)};border-radius:7px;padding:4px 11px;font-weight:600;font-size:{TH.px(14)}px;")
        except RuntimeError:
            pass


class Row(QFrame):
    """Một dòng thiết lập: biểu tượng, tên, mô tả ngắn, ô điều khiển bên phải."""
    clicked = pyqtSignal()

    def __init__(self, icon: str, title: str, desc: str = "", control: QWidget | None = None, go: bool = False, sub: bool = False, parent=None):
        super().__init__(parent)
        self.title, self.desc, self.control = title, desc, control
        self._go, self._hov, self._first = go, False, True
        self.setProperty("v5paint", True)
        lay = QHBoxLayout(self); lay.setContentsMargins(58 if sub else 18, 8, 16, 8); lay.setSpacing(16)
        if icon and not sub:
            lay.addWidget(Icon(icon, 24, "mut"))
        col = QVBoxLayout(); col.setSpacing(1); col.setContentsMargins(0, 0, 0, 0)
        self.t_lbl = Label(title, 16, wrap=True); col.addWidget(self.t_lbl)
        self.d_lbl = Label(desc, 14, "mut", wrap=True); self.d_lbl.setVisible(bool(desc)); col.addWidget(self.d_lbl)
        lay.addLayout(col, 1)
        self.tag = Tag(); self.tag.hide(); lay.addWidget(self.tag, 0, Qt.AlignmentFlag.AlignVCenter)
        self.val = Label("", 15, "mut"); self.val.hide(); lay.addWidget(self.val, 0, Qt.AlignmentFlag.AlignVCenter)
        if control is not None:
            lay.addWidget(control, 0, Qt.AlignmentFlag.AlignVCenter | Qt.AlignmentFlag.AlignRight)
        self.arrow = None
        if go:
            self.arrow = Icon("chevron-right", 22, "mut"); lay.addWidget(self.arrow)
            self.setCursor(Qt.CursorShape.PointingHandCursor)
        self.setMinimumHeight(56 if sub else 64)

    def set_value(self, text: str): self.val.setText(text); self.val.setVisible(bool(text))
    def set_tag(self, text: str, tone: str = "info"): self.tag.set(text, tone)
    def set_desc(self, text: str): self.d_lbl.setText(text); self.d_lbl.setVisible(bool(text))

    def enterEvent(self, e):
        if self._go: self._hov = True; self.update()
        super().enterEvent(e)

    def leaveEvent(self, e):
        self._hov = False; self.update(); super().leaveEvent(e)

    def mouseReleaseEvent(self, e):
        if self._go and self.rect().contains(e.position().toPoint()):
            self.clicked.emit()
        super().mouseReleaseEvent(e)

    def paintEvent(self, _e):
        p = QPainter(self); p.setRenderHint(QPainter.RenderHint.Antialiasing)
        if self._hov:
            p.setPen(Qt.PenStyle.NoPen); p.setBrush(TH.c("hover")); p.drawRoundedRect(QRectF(self.rect()).adjusted(2, 2, -2, -2), 9, 9)
        if not self._first:
            p.setPen(QPen(TH.c("line"), 1)); p.drawLine(0, 0, self.width(), 0)
        p.end()


class Card(QFrame):
    """Nhóm dòng thiết lập trong một khung bo góc."""

    def __init__(self, *rows, parent=None):
        super().__init__(parent)
        self.setObjectName("V5Card")
        self.lay = QVBoxLayout(self); self.lay.setContentsMargins(1, 1, 1, 1); self.lay.setSpacing(0)
        self.rows: list[Row] = []
        for r in rows:
            self.add(r)

    def add(self, r: QWidget):
        if isinstance(r, Row):
            r._first = self.lay.count() == 0
            self.rows.append(r)
        self.lay.addWidget(r)
        return r


class Expander(QFrame):
    """Dòng bấm để mở / đóng phần chi tiết bên dưới (như Windows 11)."""
    opened = pyqtSignal(bool)

    def __init__(self, icon: str, title: str, desc: str = "", open_: bool = False, parent=None):
        super().__init__(parent)
        self.setObjectName("V5Card")
        v = QVBoxLayout(self); v.setContentsMargins(1, 1, 1, 1); v.setSpacing(0)
        self.head = Row(icon, title, desc, go=True); v.addWidget(self.head)
        self.body = QWidget(); self.blay = QVBoxLayout(self.body); self.blay.setContentsMargins(0, 0, 0, 0); self.blay.setSpacing(0)
        v.addWidget(self.body)
        self.rows: list[Row] = []
        self.head.clicked.connect(lambda: self.set_open(not self.is_open()))
        self._open = not open_; self.set_open(open_)

    def add(self, w: QWidget):
        if isinstance(w, Row):
            w._first = False; self.rows.append(w)
        self.blay.addWidget(w)
        return w

    def is_open(self) -> bool: return self._open

    def set_open(self, on: bool):
        if on != self._open:
            self._open = on
            self.body.setVisible(on); self.head.arrow.set("chevron-up" if on else "chevron-down")
            self.opened.emit(on)


class Field(QLineEdit):
    def __init__(self, text="", w: int = 190, hint: str = "", parent=None):
        super().__init__(text, parent)
        self.setMinimumHeight(42); self.setFixedWidth(w); self.setPlaceholderText(hint)


def hline() -> QFrame:
    f = QFrame(); f.setObjectName("V5Line"); f.setFixedHeight(1)
    return f


class Vis(QWidget):
    """Khung rỗng đổi nền theo token."""

    def __init__(self, token="card", radius=0, parent=None):
        super().__init__(parent)
        self._t, self._r = token, radius
        self.setProperty("v5paint", True)

    def paintEvent(self, _e):
        p = QPainter(self); p.setRenderHint(QPainter.RenderHint.Antialiasing)
        p.setPen(Qt.PenStyle.NoPen); p.setBrush(TH.c(self._t))
        p.drawRoundedRect(QRectF(self.rect()), self._r, self._r) if self._r else p.drawRect(self.rect())
        p.end()


def set_enabled_tree(w: QWidget, on: bool):
    w.setEnabled(on)
    for ch in w.findChildren(QWidget):
        if ch.property("v5paint"):
            ch.update()


__all__ = ["Btn", "Card", "Expander", "Field", "Icon", "Label", "Row", "Seg", "Select", "Stepper", "Switch", "Tag", "Vis", "font", "hline", "QEvent", "QPushButton"]
