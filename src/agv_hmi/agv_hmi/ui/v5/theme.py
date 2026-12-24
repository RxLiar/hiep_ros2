"""Bộ màu 5.0 (sáng / tối), cỡ chữ và QSS chung.

* ``c("ink")`` trả QColor theo giao diện đang dùng, ``css("ink")`` trả mã màu cho QSS.
* Các trang cũ viết cứng mã màu trong setStyleSheet. ``install()`` bọc QWidget.setStyleSheet: mã màu cũ được đổi sang bộ màu 5.0
  theo vai trò (chữ / nền / viền), chữ nhỏ hơn 13 px được nâng lên, và đổi giao diện khi app đang mở thì các chỗ đó đổi theo.
"""
from __future__ import annotations

import os
import re
from functools import lru_cache

from PyQt6.QtCore import QObject, Qt, pyqtSignal
from PyQt6.QtGui import QColor, QFontDatabase, QPainter, QPixmap
from PyQt6.QtWidgets import QAbstractButton, QApplication, QLabel, QWidget

from agv_hmi.core import prefs
from agv_hmi.core.brand import ASSETS

LIGHT = dict(bg="#E8EEF4", card="#FFFFFF", line="#D3DEE8", ink="#0C2C4D", mut="#54708B", blue="#1475BC", bluehi="#0F64A3", soft="#DCEBF7",
             ok="#17814B", oksoft="#DCEFE5", warn="#F2A516", warnink="#8A5A00", warnsoft="#FCEBCB", stop="#D23A2A", stopsoft="#F9E0DC",
             field="#F4F8FB", shade="#C4D3E0", floor="#F3F7FA", hover="#EDF3F8", override="#B4560B", violet="#6B4FBB")
DARK = dict(bg="#0A1D31", card="#13324F", line="#24496B", ink="#EAF2FA", mut="#9DB8D1", blue="#3E9BE0", bluehi="#64B2EA", soft="#1B4870",
            ok="#2AA866", oksoft="#134A3D", warn="#F2A516", warnink="#F5BE55", warnsoft="#4A3C1B", stop="#E0503F", stopsoft="#4F2A31",
            field="#0F2942", shade="#2D557A", floor="#0F2942", hover="#1A3D5E", override="#F0883E", violet="#A48BEA")
SCALES = {"normal": 1.0, "large": 1.12, "xl": 1.26}
_orig_set = QWidget.setStyleSheet
_installed = False
_fonts_ok = False
_family = None
_CJK = {"ko": ("Noto Sans CJK KR", "Noto Sans KR"), "ja": ("Noto Sans CJK JP", "Noto Sans JP"), "zh": ("Noto Sans CJK SC", "Noto Sans SC")}


class _Bus(QObject):
    changed = pyqtSignal()                       # đổi giao diện hoặc cỡ chữ: các khối tự vẽ cần vẽ lại


bus = _Bus()


def is_dark() -> bool:
    app = QApplication.instance()
    return app is not None and app.property("hmi_theme") == "dark"


def tokens() -> dict:
    return DARK if is_dark() else LIGHT


def css(name: str) -> str:
    return tokens()[name]


def c(name: str, alpha: float | None = None) -> QColor:
    q = QColor(tokens()[name])
    if alpha is not None:
        q.setAlphaF(alpha)
    return q


def scale() -> float:
    return SCALES.get(prefs.get("ui_text_size") or "normal", 1.0)


def px(v: float) -> int:
    return max(1, round(v * scale()))


def family() -> str:
    from agv_hmi.ui.i18n import get_lang
    first = _CJK.get(get_lang(), ())
    rest = tuple(f for v in _CJK.values() for f in v if f not in first)
    return ", ".join(f'"{f}"' for f in ("Be Vietnam Pro",) + first + rest + ("Ubuntu", "Noto Sans", "sans-serif"))


# ------------------------------------------------------------------ mã màu cũ -> 5.0
_ROLE = {
    "color": {"ink": "E6EDF3 C9D1D9 F0F6FC", "mut": "8B949E 6E7681 484F58 59636E 57606A", "ok": "3FB950 2EA043 1A7F37 56D364", "blue": "58A6FF 79B8FF 79C0FF 1F6FEB 388BFD 0969DA",
              "stop": "F85149 FF7B72 DA3633 B62324 FF4D4D CF222E", "warnink": "E3B341 D29922 9E6A03 9A6700 F0B72F FFA657", "override": "F0883E", "violet": "A371F7 D2A8FF"},
    "bg": {"field": "0D1117 010409 161B22 1C1C1C 1A2030", "hover": "21262D 30363D", "soft": "1C2D40", "oksoft": "1B3629", "warnsoft": "2E2000", "stopsoft": "3D1515",
           "ok": "3FB950 2EA043 1A7F37", "blue": "58A6FF 1F6FEB 1158C7 388BFD 185FA5", "stop": "F85149 DA3633 B62324 8B0000 B22222", "warn": "E3B341 9A6700 9E6A03", "override": "F0883E", "violet": "A371F7"},
    "border": {"line": "30363D 21262D", "shade": "484F58 8B949E", "blue": "58A6FF 1F6FEB 388BFD", "ok": "3FB950 2EA043", "warn": "E3B341 9E6A03 D29922", "stop": "F85149 DA3633 B62324", "override": "F0883E", "violet": "A371F7"},
}
_MAP = {r: {h: t for t, hs in m.items() for h in hs.split()} for r, m in _ROLE.items()}
_DECL = re.compile(r"([\w-]+)(\s*:\s*)([^;{}]+)")
_HEX = re.compile(r"#([0-9A-Fa-f]{6})([0-9A-Fa-f]{2})?\b")
_FS = re.compile(r"(\d+(?:\.\d+)?)px")


def _decl(m, tok):
    prop, sep, val = m.group(1), m.group(2), m.group(3)
    role = "border" if prop.startswith("border") else "bg" if prop.startswith("background") else "color" if prop.endswith("color") else None
    if role:
        def one(h):
            t = _MAP[role].get(h.group(1).upper())
            if not t:
                return h.group(0)
            if h.group(2):                                   # kiểu cũ "#58A6FF25" = màu + độ trong
                q = QColor(tok[t])
                return f"rgba({q.red()},{q.green()},{q.blue()},{round(int(h.group(2), 16) / 255, 2)})"
            return tok[t]
        val = _HEX.sub(one, val)
    elif prop == "font-size":
        val = _FS.sub(lambda x: f"{max(1, round(max(13.0, float(x.group(1))) * _CUR[0]))}px", val)
    return prop + sep + val


_CUR = [1.0]


@lru_cache(maxsize=2048)
def _tr(text: str, dark: bool, sc: float) -> str:
    _CUR[0] = sc
    tok = DARK if dark else LIGHT
    return _DECL.sub(lambda m: _decl(m, tok), text)


def translate(text: str) -> str:
    return _tr(text, is_dark(), scale()) if text else text


_CLEAR = re.compile(r"^\s*background(-color)?\s*:\s*transparent\s*;?\s*$")


def _set(self, text):
    if text and _CLEAR.match(text) and not isinstance(self, (QLabel, QAbstractButton)):
        text = ""                                # nền mặc định đã trong suốt; để nguyên thì lan xuống làm mất nền nút con
    if text:
        if self.property("v5raw") != text:
            self.setProperty("v5raw", text)
    elif self.property("v5raw") is not None:
        self.setProperty("v5raw", None)
    _orig_set(self, translate(text))


def raw_css(w: QWidget, text: str) -> None:
    """Đặt QSS đã đúng màu 5.0, không qua bộ đổi."""
    _orig_set(w, text)


_OLD = {**_MAP["color"], **{h: t for h, t in _MAP["bg"].items() if h not in _MAP["color"]}}


def qc(v, alpha: int | None = None) -> QColor:
    """QColor cho các khối tự vẽ cũ: mã màu cũ -> màu 5.0."""
    t = _OLD.get(str(v).lstrip("#").upper())
    q = c(t) if t else QColor(v)
    if alpha is not None:
        q.setAlpha(alpha)
    return q


_RGB = {(13, 17, 23): "floor", (22, 27, 34): "card", (33, 38, 45): "line", (48, 54, 61): "line", (72, 79, 88): "shade", (139, 148, 158): "mut", (201, 209, 217): "ink", (230, 237, 243): "ink",
        (63, 185, 80): "ok", (248, 81, 73): "stop", (240, 136, 62): "override", (88, 166, 255): "blue", (55, 138, 221): "blue"}


def qn(r: int, g: int, b: int, a: int = 255) -> QColor:
    """QColor(r, g, b, a) của các khối tự vẽ cũ -> màu 5.0 (đổi theo sáng / tối)."""
    t = _RGB.get((r, g, b))
    q = c(t) if t else QColor(r, g, b)
    q.setAlpha(a)
    return q


# ------------------------------------------------------------------ QSS chung
def _arrow(name: str, color: str, size: int = 14) -> str:
    from agv_hmi.ui.v5.icons import paint_icon
    d = os.path.join(os.path.expanduser("~/.agv_hmi/cache"))
    os.makedirs(d, exist_ok=True)
    f = os.path.join(d, f"{name}_{color.lstrip('#')}_{size}.png")
    if not os.path.isfile(f):
        pm = QPixmap(size * 2, size * 2); pm.fill(Qt.GlobalColor.transparent)
        p = QPainter(pm); paint_icon(p, name, 0, 0, size * 2, QColor(color), 2.6); p.end()
        pm.save(f)
    return f.replace("\\", "/")


def build_qss() -> str:
    t = dict(tokens()); s = scale()
    t["font"] = family()
    t["down"], t["up"], t["check"] = _arrow("chevron-down", t["mut"]), _arrow("chevron-up", t["mut"]), _arrow("check", "#FFFFFF")
    out = _QSS
    for k, v in t.items():
        out = out.replace(f"@{k};", f"{v};").replace(f"@{k} ", f"{v} ").replace(f"@{k})", f"{v})")
    return re.sub(r"(\d+)fpx", lambda m: f"{round(int(m.group(1)) * s)}px", out)


_QSS = """
* { outline: none; }
QWidget { background-color: transparent; color: @ink; font-family: @font; font-size: 15fpx; }
QMainWindow, QDialog, QMessageBox, QFileDialog, QInputDialog, #V5Root { background-color: @bg; }
QMenu { background-color: @card; border: 1px solid @line; border-radius: 10px; padding: 6px; }
QMenu::item { padding: 11px 20px; border-radius: 7px; font-weight: 600; }
QMenu::item:selected { background-color: @soft; color: @blue; }
#V5Lang { icon-size: 34px; }
QMenu::separator { height: 1px; background: @line; margin: 5px 8px; }
QToolTip { background-color: @ink; color: @card; border: none; padding: 7px 11px; font-size: 14fpx; }

QPushButton { background-color: @card; color: @ink; border: 1px solid @shade; border-radius: 9px; padding: 5px 15px; font-weight: 600; min-height: 28px; }
QPushButton:hover { background-color: @hover; }
QPushButton:pressed { background-color: @soft; }
QPushButton:disabled { color: @shade; border-color: @line; background-color: transparent; }
QPushButton:checked { background-color: @blue; border-color: @blue; color: #FFFFFF; }
QPushButton#BtnPrimary { background-color: @blue; border-color: @blue; color: #FFFFFF; }
QPushButton#BtnPrimary:hover { background-color: @bluehi; }
QPushButton#BtnSuccess { background-color: @ok; border-color: @ok; color: #FFFFFF; }
QPushButton#BtnDanger { background-color: @card; border-color: @stop; color: @stop; }
QPushButton#BtnDanger:hover { background-color: @stop; color: #FFFFFF; }
QPushButton#BtnPrimary:disabled, QPushButton#BtnSuccess:disabled, QPushButton#BtnDanger:disabled { background-color: @line; border-color: @line; color: @mut; }

QLabel { background: transparent; }
QLabel#PageTitle, QLabel#H1 { font-size: 26fpx; font-weight: 600; }
QLabel#H2 { font-size: 20fpx; font-weight: 600; }
QLabel#SectionHeader { font-weight: 600; color: @mut; }
QLabel#StatusLabel, QLabel#HintLabel, QLabel#EmptyHint, QLabel#Mut { color: @mut; font-size: 14fpx; }
QLabel#EmptyHint { qproperty-alignment: AlignCenter; }
QLabel#ErrorLabel { color: @stop; }
QLabel#MonoVal { color: @blue; font-weight: 600; }
#ChipNormal, #ChipGreen, #ChipAmber, #ChipRed { border-radius: 8px; padding: 4px 11px; font-weight: 600; background-color: @soft; color: @blue; }
#ChipGreen { background-color: @oksoft; color: @ok; }
#ChipAmber { background-color: @warnsoft; color: @warnink; }
#ChipRed { background-color: @stopsoft; color: @stop; }

#Panel, #RoutesListPanel { background-color: @card; border: none; }
QGroupBox { background-color: @card; border: 1px solid @line; border-radius: 12px; margin-top: 0px; padding: 40px 14px 14px 14px; font-weight: 600; }
QGroupBox::title { subcontrol-origin: border; subcontrol-position: top left; left: 14px; top: 11px; color: @ink; font-size: 16fpx; }
QGroupBox QGroupBox { background-color: @field; }
QGroupBox QWidget { font-weight: 400; }
QGroupBox QPushButton { font-weight: 600; }

QLineEdit, QComboBox, QSpinBox, QDoubleSpinBox, QTimeEdit, QDateEdit, QDateTimeEdit, QPlainTextEdit, QTextEdit {
  background-color: @field; border: 1px solid @line; border-bottom: 2px solid @shade; border-radius: 8px; padding: 5px 10px; min-height: 26px; color: @ink; selection-background-color: @blue; selection-color: #FFFFFF; }
QLineEdit:focus, QComboBox:focus, QSpinBox:focus, QDoubleSpinBox:focus, QTimeEdit:focus, QPlainTextEdit:focus, QTextEdit:focus { border-bottom-color: @blue; background-color: @card; }
QLineEdit:disabled, QComboBox:disabled, QSpinBox:disabled, QDoubleSpinBox:disabled { color: @mut; border-bottom-color: @line; }
QComboBox { padding-right: 26px; }
QComboBox::drop-down { border: none; width: 26px; }
QComboBox::down-arrow { image: url(@down); width: 14px; height: 14px; }
QComboBox QAbstractItemView { background-color: @card; border: 1px solid @line; padding: 4px; selection-background-color: @soft; selection-color: @blue; }
QComboBox QAbstractItemView::item { min-height: 36px; padding: 3px 9px; border-radius: 6px; }
QSpinBox, QDoubleSpinBox, QTimeEdit { padding-right: 24px; }
QSpinBox::up-button, QDoubleSpinBox::up-button, QTimeEdit::up-button { subcontrol-origin: border; subcontrol-position: top right; width: 24px; border: none; }
QSpinBox::down-button, QDoubleSpinBox::down-button, QTimeEdit::down-button { subcontrol-origin: border; subcontrol-position: bottom right; width: 24px; border: none; }
QSpinBox::up-arrow, QDoubleSpinBox::up-arrow, QTimeEdit::up-arrow { image: url(@up); width: 11px; height: 11px; }
QSpinBox::down-arrow, QDoubleSpinBox::down-arrow, QTimeEdit::down-arrow { image: url(@down); width: 11px; height: 11px; }
QCheckBox, QRadioButton { background: transparent; spacing: 10px; min-height: 28px; }
QCheckBox::indicator { width: 20px; height: 20px; border: 2px solid @mut; border-radius: 5px; background-color: @card; }
QCheckBox::indicator:checked { background-color: @blue; border-color: @blue; image: url(@check); }
QCheckBox::indicator:disabled { border-color: @line; }
QRadioButton::indicator { width: 18px; height: 18px; border: 2px solid @mut; border-radius: 11px; background-color: @card; }
QRadioButton::indicator:checked { border: 6px solid @blue; width: 10px; height: 10px; }

QSlider::groove:horizontal { height: 6px; background: @line; border-radius: 3px; }
QSlider::sub-page:horizontal { background: @blue; border-radius: 3px; }
QSlider::handle:horizontal { background: @blue; border: 3px solid @card; width: 18px; height: 18px; margin: -9px 0; border-radius: 12px; }
QProgressBar { background-color: @line; border: none; border-radius: 4px; height: 8px; color: transparent; }
QProgressBar::chunk { background-color: @blue; border-radius: 4px; }

QListWidget, QListView, QTreeView, QTreeWidget, QTableWidget, QTableView { background-color: @card; border: 1px solid @line; border-radius: 12px; padding: 4px; gridline-color: @line; alternate-background-color: @field; selection-background-color: @soft; selection-color: @blue; }
QListWidget::item, QListView::item { padding: 11px 12px; border-radius: 8px; }
QListWidget::item:selected, QListView::item:selected { background-color: @soft; color: @blue; }
QListWidget::item:hover:!selected { background-color: @hover; }
QTableWidget::item, QTableView::item { padding: 6px 10px; border: none; }
QTableWidget::item:selected, QTableView::item:selected { background-color: @soft; color: @blue; }
QHeaderView { background-color: transparent; }
QHeaderView::section { background-color: @card; color: @mut; border: none; border-bottom: 1px solid @line; padding: 9px 10px; font-weight: 600; }
QTableCornerButton::section { background-color: @card; border: none; }

QTabWidget::pane { border: none; }
QTabBar { background: transparent; }
QTabBar::tab { background: transparent; color: @mut; padding: 9px 15px; border: none; border-bottom: 3px solid transparent; font-weight: 600; }
QTabBar::tab:selected { color: @blue; border-bottom-color: @blue; }
QTabBar::tab:hover:!selected { color: @ink; }

QScrollArea { border: none; background: transparent; }
QScrollBar:vertical { background: transparent; width: 12px; margin: 0; }
QScrollBar:horizontal { background: transparent; height: 12px; margin: 0; }
QScrollBar::handle:vertical { background-color: @shade; border-radius: 4px; min-height: 44px; margin: 2px; }
QScrollBar::handle:horizontal { background-color: @shade; border-radius: 4px; min-width: 44px; margin: 2px; }
QScrollBar::handle:hover { background-color: @mut; }
QScrollBar::add-line, QScrollBar::sub-line { width: 0; height: 0; }
QScrollBar::add-page, QScrollBar::sub-page { background: none; }
QSplitter::handle { background-color: @line; }
QSplitter::handle:hover { background-color: @blue; }
QSplitter::handle:horizontal { width: 4px; }
QSplitter::handle:vertical { height: 4px; }

#V5Card { background-color: @card; border: 1px solid @line; border-radius: 12px; }
#V5Card[on="true"] { border: 2px solid @blue; }
#V5Side { background-color: @card; border: none; border-left: 1px solid @line; }
#V5Rail { background-color: @card; border: none; border-right: 1px solid @line; }
#V5Float { background-color: @card; border: 1px solid @line; border-radius: 12px; }
#V5Line { background-color: @line; border: none; }
#V5Bg { background-color: @bg; }
#V5White { background-color: @card; }
"""


def load_fonts() -> None:
    global _fonts_ok
    if _fonts_ok:
        return
    d = os.path.join(ASSETS, "fonts")
    if os.path.isdir(d):
        for f in sorted(os.listdir(d)):
            if f.endswith(".ttf"):
                QFontDatabase.addApplicationFont(os.path.join(d, f))
    _fonts_ok = True


def install(app: QApplication, dark: bool) -> None:
    """Áp giao diện cho cả app; gọi lại khi đổi sáng / tối, cỡ chữ hoặc ngôn ngữ."""
    global _installed
    load_fonts()
    if not _installed:
        QWidget.setStyleSheet = _set
        from agv_hmi.ui.v5 import textfix
        textfix.install()
        _installed = True
    app.setProperty("hmi_theme", "dark" if dark else "light")
    global _family
    _family = family(); app.setStyleSheet(build_qss())
    for w in app.allWidgets():
        raw = w.property("v5raw")
        if raw:
            _orig_set(w, translate(raw))
        if w.property("v5paint"):
            w.update()
    from agv_hmi.ui.v5 import textfix
    textfix.refresh_icons(app)
    bus.changed.emit()


def relang() -> None:
    """Đổi ngôn ngữ: chỉ áp lại giao diện khi phông chữ phải đổi (Hàn / Nhật / Trung), vì áp lại cả app mất khoảng một giây."""
    if _installed and family() != _family:
        reapply()


def reapply() -> None:
    app = QApplication.instance()
    if app is not None:
        install(app, is_dark())
