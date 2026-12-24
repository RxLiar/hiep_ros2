"""Đổi ngôn ngữ khi đang chạy (5.0): sau khi các trang tự dịch lại, đi hết các widget và dịch nốt chữ còn ở ngôn ngữ cũ.

Mỗi chữ trên màn hình được tra ngược trong hai bảng dịch (tr và T), kể cả câu có tham số như "Khoảng {} phút".
Widget nào nhận chữ thẳng từ T() / tr() thì nhớ sẵn câu gốc (i18n.TStr) và dịch lại đúng câu đó, không phải tra ngược.
Chữ do người dùng đặt (tên lộ trình, tên trạm) nằm trong widget có thuộc tính ``v5data`` hoặc trong ô nhập thì không đụng tới."""
from __future__ import annotations

import re

from PyQt6.QtWidgets import (QAbstractButton, QAbstractSpinBox, QComboBox, QDoubleSpinBox, QGroupBox, QLabel, QLineEdit, QSpinBox,
                             QTabBar, QTableWidget, QTabWidget, QWidget)

from agv_hmi.ui import i18n
from agv_hmi.ui.v5 import textfix

_PH = re.compile(r"\{[^{}]*\}")
_SEP = re.compile("(: |, |：|，)")
_LET = re.compile(r"[^\W\d_]{2}")


class Lookup:
    def __init__(self, old: str, new: str):
        from agv_hmi.ui.i18n_500 import merge_keys
        merge_keys(i18n._S)
        self.old, self.new, self.exact, self.pat, self.memo = old, new, {}, [], {}
        for row in list(i18n._S.values()) + [{"vi": k, **v} for k, v in i18n._SRC.items()]:
            a, b = self._of(row, old), self._of(row, new)
            if not a or not b:
                continue
            for f in (lambda s: s, self._clean, lambda s: textfix.sentence(textfix.split(s)[0]), str.strip):
                x, y = f(a), f(b)
                if _PH.search(x):
                    lit = max(_PH.split(x), key=len)
                    if len(lit.strip()) >= 2 and _LET.search(lit):
                        self.pat.append((lit, x, y))
                elif _LET.search(x) or not x.isascii():
                    self.exact.setdefault(x, y)
        self.pat.sort(key=lambda t: -len(t[0]))
        self.long = sorted(((a, b) for a, b in self.exact.items() if len(a) >= (6 if old in ("ko", "ja", "zh") else 12) and a != b), key=lambda t: -len(t[0]))

    @staticmethod
    def _of(row, lang):
        return row.get(lang) or row.get("en") or row.get("vi")

    @staticmethod
    def _clean(s):
        t = textfix.split(s)[0]
        return t if t.isascii() else textfix.sentence(t)

    def __call__(self, text: str) -> str | None:
        if not text or not text.strip():
            return None
        if text not in self.memo:
            self.memo[text] = self._find(text)
        return self.memo[text]

    def _find(self, text):
        y = self.exact.get(text)
        if y is not None:
            return y if y != text else None
        t = text.strip()
        y = self.exact.get(t)
        if y is not None:
            return text.replace(t, y)
        for lit, x, y in self.pat:
            if lit not in text:
                continue
            rx, n = "", 0
            for i, part in enumerate(_PH.split(x)):
                rx += ("(.+?)" if i else "") + re.escape(part); n = i
            m = re.fullmatch(rx, text, re.S)
            if m:
                it = iter([self._find_arg(g) for g in m.groups()])
                out = _PH.sub(lambda _m: next(it, ""), y)
                return out if out != text else None
        if "\n" in text:                                         # nhãn ghép nhiều dòng
            ls = [self(p) or p for p in text.split("\n")]
            out = "\n".join(ls)
            return out if out != text else None
        out = text                                               # nhãn ghép nhiều câu: thay từng câu trọn vẹn
        for x, y in self.long:
            if x in out and y not in out:
                out = out.replace(x, y)
        if out != text or ", " in text:
            out = "".join(self.exact.get(p, p) if i % 2 == 0 else p for i, p in enumerate(_SEP.split(out)))
        return out if out != text else None

    def item(self, t: str) -> str:
        src = getattr(t, "src", None)
        return i18n.again(src) if src else (self(t) or t)

    def _find_arg(self, g):
        return self.exact.get(g, g)


def _seq(w: QWidget, look: Lookup) -> None:
    def do(get, put, src=None):
        s = get(); n = i18n.again(src) if src and s else look(s)
        if n and n != s:
            put(n)
    if w.property("v5data"):
        return
    if hasattr(w, "relang"):
        w.relang(look)
    elif isinstance(w, (QLabel, QAbstractButton)):
        do(w.text, w.setText, getattr(w, "_v5src", None))
    elif isinstance(w, QGroupBox):
        do(w.title, w.setTitle, getattr(w, "_v5src", None))
    elif isinstance(w, QLineEdit):
        do(w.placeholderText, w.setPlaceholderText)
    elif isinstance(w, QComboBox) and not w.isEditable():
        old = w.blockSignals(True)
        for i in range(w.count()):
            do(lambda i=i: w.itemText(i), lambda t, i=i: w.setItemText(i, t), w.itemData(i, textfix.SRC_ROLE))
        w.blockSignals(old)
    elif isinstance(w, (QTabWidget, QTabBar)):
        if isinstance(w, QTabWidget) or not isinstance(w.parentWidget(), QTabWidget):
            for i in range(w.count()):
                do(lambda i=i: w.tabText(i), lambda t, i=i: w.setTabText(i, t))
    elif isinstance(w, QTableWidget):
        for i in range(w.columnCount()):
            h = w.horizontalHeaderItem(i)
            if h is not None:
                do(h.text, h.setText)
    elif isinstance(w, (QSpinBox, QDoubleSpinBox)):
        do(w.specialValueText, w.setSpecialValueText); do(w.suffix, w.setSuffix); do(w.prefix, w.setPrefix)
    if w.toolTip():
        do(w.toolTip, w.setToolTip)


def refresh(root: QWidget, old: str, new: str) -> int:
    """Dịch nốt chữ còn sót từ ``old`` sang ``new``; trả về số widget đã xét."""
    if old == new:
        return 0
    look = Lookup(old, new); ws = [root] + root.findChildren(QWidget)
    for w in ws:
        if not isinstance(w.parentWidget(), QAbstractSpinBox):
            _seq(w, look)
    return len(ws)
