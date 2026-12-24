"""Dọn chữ của các trang cũ khi hiện lên màn hình (5.0): ký tự hình (💾 🗑 ▶ …) ở đầu nút đổi thành biểu tượng nét, ở nhãn thì bỏ;
tiêu đề VIẾT HOA CẢ DÒNG đổi thành chữ thường. Bảng dịch và mã các trang giữ nguyên, chỉ đổi lúc vẽ."""
from __future__ import annotations

import re
from functools import lru_cache

from PyQt6.QtCore import QSize, QTimer
from PyQt6.QtWidgets import QAbstractButton, QCheckBox, QComboBox, QGroupBox, QLabel, QPushButton, QTabBar, QTabWidget

ICON = {"💾": "save", "🗑": "trash-2", "▶": "play", "⏵": "play", "⏸": "pause", "⏹": "square", "⏭": "corner-up-right", "⬛": "square", "■": "square", "➕": "plus", "✏": "pencil", "✎": "pencil", "📂": "folder",
        "📁": "folder", "🔄": "refresh-cw", "↺": "refresh-cw", "↻": "refresh-cw", "⟳": "refresh-cw", "🧹": "sparkles", "🔍": "search", "🔎": "search", "📍": "map-pin", "📌": "map-pin", "🗺": "map", "🧭": "route", "🤖": "truck", "👆": "hand",
        "⚙": "settings", "📤": "upload", "📥": "download", "⇩": "download", "⇧": "upload", "⬇": "download", "⬆": "upload", "📋": "list", "📜": "history", "🕘": "history", "🔁": "refresh-cw", "✅": "check", "✔": "check", "✓": "check", "❌": "x", "✖": "x",
        "✕": "x", "✛": "crosshair", "⛔": "ban", "🚫": "ban", "⚠": "triangle-alert", "📡": "radar", "🌐": "globe", "📷": "image", "📐": "ruler", "📏": "ruler", "🎯": "crosshair", "🎮": "gamepad-2", "🔌": "plug-zap", "🏭": "factory", "🧱": "brick-wall", "🔒": "lock", "🔓": "lock",
        "👁": "eye", "ℹ": "info", "⏱": "timer", "📦": "package", "🚚": "truck", "🛡": "shield-check", "🏠": "house", "🔋": "battery-medium", "📝": "pencil", "🪄": "sparkles", "✨": "sparkles", "⊙": "locate-fixed", "🔧": "wrench", "📊": "chart-column", "⛶": "fullscreen", "🔔": "bell", "🔊": "volume-2",
        "🧽": "eraser", "↩": "undo-2", "↪": "redo-2", "⏳": "timer", "🚧": "construction", "🟥": "", "🟧": "", "🟩": "", "🟨": "", "🟦": "", "⬜": "", "🚀": "", "💡": "lightbulb", "🗂": "folder", "🖨": "", "👷": "hard-hat", "⏺": "circle-dot", "🧲": "", "📎": "", "⬅": "chevron-left", "➡": "chevron-right", "⊳": "navigation", "←": "chevron-left", "🛑": "octagon-x", "🚗": "truck", "🖐": "hand", "✋": "hand", "🏁": "flag", "🅿": "", "🏷": "", "📶": "wifi", "🧪": "", "🔗": "cable", "🧾": "", "📨": "", "🗒": "", "🔀": "", "🖱": "", "🌍": "globe", "💻": "monitor", "☀": "", "🌙": "", "🔥": "", "🚦": "", "🧰": "wrench", "⛽": "plug-zap", "⚡": "", "🛗": "arrow-up-down", "⌫": "delete"}
_LEAD = re.compile("^[\\s\u2009]*([" + "".join(ICON) + "])[\ufe0f\u200d]?\\s*")
_ANY = re.compile("[\U0001F300-\U0001FAFF\u2600-\u26FF\u2B1B\u2B1C\u2705\u274C\u2795\ufe0f]\\s?")
_KEEP = {"PLC", "ACS", "HMI", "ROS", "ROS2", "IO", "I/O", "MES", "AGV", "AMR", "SLAM", "PIO", "ID", "BT", "X", "Y", "TF", "CSV", "IP", "MQTT", "KEYA", "FPS", "STOP", "CAN", "A", "B", "C", "D", "E043", "E-STOP", "OK", "QR", "2D", "3D"}
_FIX = {"NAV2": "Nav2", "LIDAR": "Lidar", "MAPPING": "Mapping", "FLEET": "Fleet", "JOYSTICK": "Joystick"}
_o = {}
_CJK = re.compile("[\u3040-\u30ff\u4e00-\u9fff\uac00-\ud7a3]")
SRC_ROLE = 0x0100 + 577


def split(text: str) -> tuple[str, str]:
    """(chữ đã bỏ ký tự hình, tên biểu tượng hoặc "")."""
    m = _LEAD.match(text)
    ic = ""
    if m:
        ic, text = ICON[m.group(1)], text[m.end():]
    return _ANY.sub("", text).strip() if m or _ANY.search(text) else text, ic


def sentence(t: str) -> str:
    """'ĐIỂM ĐI (WAYPOINT)' -> 'Điểm đi (waypoint)'. Giữ tên viết tắt."""
    if len(t) < 3 or not t.isupper() or _CJK.search(t) or t in _KEEP or "_" in t:
        return t
    ws = [w if w.strip("():,.") in _KEEP or any(c.isdigit() for c in w) and w not in _FIX else _FIX.get(w, w.lower()) for w in t.split(" ")]
    out = " ".join(ws)
    return out[:1].upper() + out[1:]


def _iconize(b: QAbstractButton, name: str):
    from agv_hmi.ui.v5 import theme as TH
    from agv_hmi.ui.v5.icons import qicon
    if not name:
        return
    n = b.objectName(); on = b.isCheckable() and b.isChecked()
    if b.isCheckable() and not b.property("v5tog"):
        b.setProperty("v5tog", True); b.toggled.connect(lambda _=False, w=b: _again(w))
    col = TH.c("blue") if on and n == "NavTab" else "#FFFFFF" if on or n in ("BtnPrimary", "BtnSuccess") else TH.c("stop") if n == "BtnDanger" else TH.c("mut")
    b.setProperty("v5icon", name); p = 6 if b.text() else 0; b.setIcon(qicon(name, 20, col, TH.c("mut"), p)); b.setIconSize(QSize(TH.px(18) + p, TH.px(18)))


def _again(b):
    try:
        _iconize(b, b.property("v5icon"))
    except RuntimeError:
        pass


@lru_cache(maxsize=1)
def _en_titles() -> frozenset:
    """Tiêu đề tiếng Anh viết hoa trong bảng dịch (ROUTES, MAP LIBRARY). Dữ liệu viết hoa như AUTO, ONLINE không nằm đây nên giữ nguyên."""
    from agv_hmi.ui.i18n import _S
    return frozenset(split(v["en"])[0] for v in _S.values() if len(v.get("en", "")) > 4 and v["en"].isascii() and v["en"].isupper() and v.get("vi") != v["en"])


def _btn(self, text):
    self._v5src = getattr(text, "src", None)
    t, ic = split(text) if text else (text, "")
    if ic and not t:
        _o["btn"](self, "")
    else:
        _o["btn"](self, t)
    if ic and isinstance(self, QPushButton):
        _iconize(self, ic)
        QTimer.singleShot(0, lambda: _again(self))              # objectName thường đặt sau khi tạo nút


def _lbl(self, text):
    self._v5src = getattr(text, "src", None)
    if text and "<" not in text:
        t, _ = split(text); text = t if t.isascii() and t not in _en_titles() else sentence(t)
    _o["lbl"](self, text)


def _title(self, text):
    self._v5src = getattr(text, "src", None)
    _o["title"](self, sentence(split(text)[0]) if text else text)


def _tab(self, i, text):
    _o["tab"](self, i, split(text)[0].replace("  ", " ") if text else text)


def _wtab(self, i, text):
    _o["wtab"](self, i, split(text)[0].replace("&&", "&").replace("&", "&&") if text else text)


def _clean_tab(s: str) -> str:
    return split(s)[0].replace("&&", "&").replace("&", "&&") if s else s


def _add_tab(self, w, *a):
    return _o["addtab"](self, w, *(_clean_tab(x) if isinstance(x, str) else x for x in a))


def _add_item(self, *a):
    _o["additem"](self, *a)
    t = next((x for x in a[:2] if isinstance(x, str)), None)
    if getattr(t, "src", None):
        self.setItemData(self.count() - 1, t.src, SRC_ROLE)


def _wrap_init(cls, setter):
    old = cls.__init__

    def init(self, *a, **k):
        old(self, *a, **k)
        if a and isinstance(a[0], str) and a[0]:
            setter(self, a[0])
    cls.__init__ = init


def refresh_icons(app) -> None:
    for w in app.allWidgets():
        n = w.property("v5icon")
        if n:
            _iconize(w, n)


def install() -> None:
    if _o:
        return
    _o.update(btn=QAbstractButton.setText, lbl=QLabel.setText, title=QGroupBox.setTitle, tab=QTabBar.setTabText, wtab=QTabWidget.setTabText, addtab=QTabWidget.addTab)
    QTabWidget.addTab = _add_tab; _o["additem"] = QComboBox.addItem; QComboBox.addItem = _add_item
    QAbstractButton.setText, QLabel.setText, QGroupBox.setTitle, QTabBar.setTabText, QTabWidget.setTabText = _btn, _lbl, _title, _tab, _wtab
    _wrap_init(QPushButton, _btn); _wrap_init(QLabel, _lbl); _wrap_init(QGroupBox, _title); _wrap_init(QCheckBox, _btn)
