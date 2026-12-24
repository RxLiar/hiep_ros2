"""anim.py - small animation / theme helpers shared by the 4.7.0 UI widgets.

* ``enabled()``  - animations can be switched off in Settings (slow HMI PCs).
* ``fade_in()``  - short opacity fade used for page changes and toasts.
* ``AnimatedStack`` - QStackedWidget that fades the new page in.
* ``theme_colors()`` - colours for custom-painted widgets (follows the active QSS theme).
"""
from __future__ import annotations

from PyQt6.QtCore import QEasingCurve, QPropertyAnimation
from PyQt6.QtGui import QColor
from PyQt6.QtWidgets import QApplication, QGraphicsOpacityEffect, QStackedWidget, QWidget

from agv_hmi.core import prefs

DUR_FAST = 130
DUR_MED = 230
DUR_SLOW = 320
EASE_OUT = QEasingCurve.Type.OutCubic
EASE_INOUT = QEasingCurve.Type.InOutCubic

# tên màu của khối tự vẽ cũ -> bộ màu 5.0
_MAP = {"bg": "card", "bg_deep": "bg", "card": "card", "hover": "hover", "active": "soft", "border": "line",
        "text": "ink", "muted": "mut", "accent": "blue", "danger": "stop", "danger_hi": "stop"}


def enabled() -> bool:
    try:
        return bool(prefs.get("ui_animations"))
    except Exception:
        return True


def dur(ms: int) -> int:
    """Duration to use: 0 when animations are off."""
    return int(ms) if enabled() else 0


def is_dark() -> bool:
    from agv_hmi.ui.v5 import theme
    return theme.is_dark()


def theme_colors() -> dict[str, QColor]:
    from agv_hmi.ui.v5 import theme
    return {k: theme.c(v) for k, v in _MAP.items()}


def mix(a: QColor, b: QColor, t: float) -> QColor:
    t = max(0.0, min(1.0, t))
    return QColor(
        int(a.red() + (b.red() - a.red()) * t),
        int(a.green() + (b.green() - a.green()) * t),
        int(a.blue() + (b.blue() - a.blue()) * t),
        int(a.alpha() + (b.alpha() - a.alpha()) * t),
    )


def fade_in(widget: QWidget, ms: int = DUR_MED):
    """Fade ``widget`` from transparent to opaque, then drop the effect (keeps painting fast)."""
    if widget is None or not enabled() or not widget.isVisible():
        return None
    eff = QGraphicsOpacityEffect(widget)
    eff.setOpacity(0.0)
    widget.setGraphicsEffect(eff)
    anim = QPropertyAnimation(eff, b"opacity", widget)
    anim.setDuration(ms)
    anim.setStartValue(0.0)
    anim.setEndValue(1.0)
    anim.setEasingCurve(EASE_OUT)

    def _done():
        if widget.graphicsEffect() is eff:
            widget.setGraphicsEffect(None)

    anim.finished.connect(_done)
    anim.start(QPropertyAnimation.DeletionPolicy.DeleteWhenStopped)
    return anim


class AnimatedStack(QStackedWidget):
    """QStackedWidget whose pages fade in when the index changes."""

    def setCurrentIndex(self, index: int) -> None:  # noqa: N802 - Qt naming
        if index == self.currentIndex():
            return
        super().setCurrentIndex(index)
        fade_in(self.currentWidget(), DUR_MED)
