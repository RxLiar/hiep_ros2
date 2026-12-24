"""model_transfer.py (4.24.1) — khung "Model xe: chuyển hàng" trong trang Robot & An toàn.

Mỗi thiết bị chuyển hàng (băng tải BT1..BT4) có: tên, các PHÍA chuyển hàng thực tế làm được (hông trái/phải,
đầu xe, đuôi xe) và, cho từng phía, có ĐẢO chiều lệnh PLC hay không (PLC mega2560 chỉ biết receive/send).
Kèm quãng lùi/tiến docking mặc định theo phía, mẫu model nhanh, và Xuất/Nhập file model (*.agvmodel.json).
"""
from __future__ import annotations

import copy

from PyQt6.QtCore import pyqtSignal
from PyQt6.QtWidgets import (
    QWidget, QVBoxLayout, QHBoxLayout, QGridLayout, QLabel, QLineEdit, QCheckBox, QPushButton, QComboBox,
    QDoubleSpinBox, QGroupBox)

from agv_hmi.core import robot_model as RM
from agv_hmi.ui.i18n import T  # 4.26: chuỗi tiếng Việt -> bản dịch theo câu gốc


class _DeviceRow:
    def __init__(self, grid: QGridLayout, row: int, did: int, on_change):
        self.did = did
        self.lbl = QLabel(f"#{did}")
        self.name = QLineEdit(); self.name.setMaxLength(24); self.name.setMinimumWidth(70)
        self.name.textChanged.connect(on_change)
        grid.addWidget(self.lbl, row, 0); grid.addWidget(self.name, row, 1)
        self.use, self.inv = {}, {}
        for c, s in enumerate(RM.SIDES):
            box = QWidget(); h = QHBoxLayout(box); h.setContentsMargins(0, 0, 0, 0); h.setSpacing(2)
            u = QCheckBox(); u.setToolTip(T("{}: thiết bị chuyển hàng được về phía này", RM.SIDE_VI[s]))
            i = QCheckBox("⇄"); i.setToolTip(T("Đảo chiều lệnh PLC ở phía này (nhận -> lệnh send, giao -> lệnh receive).\n"
                                             "Dùng khi PLC chỉ hiểu CHIỀU LĂN của băng tải."))
            u.toggled.connect(on_change); i.toggled.connect(on_change)
            u.toggled.connect(i.setVisible)
            h.addWidget(u); h.addWidget(i); h.addStretch()
            grid.addWidget(box, row, 2 + c)
            self.use[s], self.inv[s] = u, i
        self.widgets = [self.lbl, self.name] + [self.use[s].parentWidget() for s in RM.SIDES]

    def set(self, d: dict):
        self.name.setText(d["name"])
        for s in RM.SIDES:
            on = s in d["sides"]
            self.use[s].setChecked(on); self.inv[s].setVisible(on)
            self.inv[s].setChecked(on and d["plc"][s]["receive"] == "send")

    def get(self) -> dict:
        sides = [s for s in RM.SIDES if self.use[s].isChecked()]
        plc = {s: ({"receive": "send", "send": "receive"} if self.inv[s].isChecked() else
                   {"receive": "receive", "send": "send"}) for s in sides}
        return {"id": self.did, "name": self.name.text().strip() or f"BT{self.did}", "sides": sides, "plc": plc}

    def show(self, on: bool):
        for w in self.widgets:
            w.setVisible(on)


class TransferEditor(QGroupBox):
    """Sửa khối profile["transfer"]. Phát `changed` khi người dùng sửa; xuất/nhập do trang chủ xử lý."""
    changed = pyqtSignal()
    export_requested = pyqtSignal()
    import_requested = pyqtSignal()

    def __init__(self, parent=None):
        super().__init__(T("Model xe: thiết bị & hướng chuyển hàng"), parent)
        self._loading = False
        self._n = 2
        v = QVBoxLayout(self)
        top = QHBoxLayout()
        self._preset = QComboBox()
        self._preset.addItem(T("Mẫu model…"), None)
        for k, (title, _t) in RM.PRESETS.items():
            self._preset.addItem(title, k)
        self._preset.activated.connect(self._apply_preset)
        top.addWidget(self._preset, 1)
        self._b_add, self._b_rm = QPushButton(T("+ thiết bị")), QPushButton(T("− thiết bị"))
        self._b_add.clicked.connect(lambda: self._set_count(self._n + 1))
        self._b_rm.clicked.connect(lambda: self._set_count(self._n - 1))
        top.addWidget(self._b_add); top.addWidget(self._b_rm)
        v.addLayout(top)

        g = QGridLayout(); g.setHorizontalSpacing(8)
        g.addWidget(QLabel(T("Tên")), 0, 1)
        for c, s in enumerate(RM.SIDES):
            h = QLabel(RM.SIDE_VI[s]); h.setStyleSheet("font-weight:600;")
            g.addWidget(h, 0, 2 + c)
        self._rows = [_DeviceRow(g, r + 1, r + 1, self._emit) for r in range(4)]
        v.addLayout(g)

        dk = QGridLayout(); dk.setHorizontalSpacing(8)
        dk.addWidget(QLabel(T("Docking: quãng vào (m)")), 0, 0)
        self._dist = {}
        for c, s in enumerate(RM.SIDES):
            sp = QDoubleSpinBox(); sp.setRange(0.2, 5.0); sp.setSingleStep(0.1); sp.setDecimals(2)
            sp.setKeyboardTracking(False); sp.valueChanged.connect(self._emit)
            appr = T("tiến vào") if s == "front" else T("lùi vào")
            sp.setToolTip(T("{}: robot {} từ điểm chờ tới vị trí chuyển hàng", RM.SIDE_VI[s], appr))
            self._dist[s] = sp
            dk.addWidget(sp, 0, 1 + c)
        v.addLayout(dk)

        self._hint = QLabel(
            T("Hông trái/phải: robot đỗ song song băng tải trạm, lùi vào. Đầu xe: tiến thẳng vào đầu băng tải. "
            "Đuôi xe: lùi thẳng vào. Trình sửa task băng tải chỉ cho chọn các phía có ở đây."))
        self._hint.setWordWrap(True); self._hint.setObjectName("HintLabel")
        v.addWidget(self._hint)

        io = QHBoxLayout()
        self._b_exp, self._b_imp = QPushButton(T("⇩ Xuất file model")), QPushButton(T("⇧ Nhập file model"))
        self._b_exp.clicked.connect(self.export_requested.emit); self._b_imp.clicked.connect(self.import_requested.emit)
        io.addWidget(self._b_exp); io.addWidget(self._b_imp)
        v.addLayout(io)
        self.set_transfer(RM.DEFAULT_TRANSFER)

    # ------------------------------------------------------------------
    def _emit(self, *_):
        if not self._loading:
            self.changed.emit()

    def _set_count(self, n: int):
        n = max(1, min(4, n))
        if n == self._n:
            return
        if n > self._n:
            for r in self._rows[self._n:n]:
                if not r.name.text():
                    r.set({"name": f"BT{r.did}", "sides": ["left", "right"], "plc": {
                        "left": {"receive": "receive", "send": "send"}, "right": {"receive": "receive", "send": "send"}}})
        self._n = n
        self._show_rows(); self._emit()

    def _show_rows(self):
        for i, r in enumerate(self._rows):
            r.show(i < self._n)
        self._b_add.setEnabled(self._n < 4); self._b_rm.setEnabled(self._n > 1)

    def _apply_preset(self, idx: int):
        key = self._preset.itemData(idx)
        self._preset.setCurrentIndex(0)
        if key in RM.PRESETS:
            self.set_transfer(RM.PRESETS[key][1])
            self.changed.emit()

    def set_transfer(self, t: dict):
        t = RM.normalize_transfer(t)
        self._extra = {d["id"]: {k: d[k] for k in ("flow", "sensors", "speed_pct", "pins")} for d in t["devices"]}     # 5.0
        self._layout_kind = t["layout"]
        self._loading = True
        by_id = {d["id"]: d for d in t["devices"]}
        self._n = max(by_id) if by_id else 1
        for r in self._rows:
            d = by_id.get(r.did)
            if d is not None:
                r.set(d)
            else:
                r.set({"name": f"BT{r.did}", "sides": ["left"], "plc": {"left": {"receive": "receive", "send": "send"}}})
        for s in RM.SIDES:
            self._dist[s].setValue(t["dock"][s]["approach_dist_m"])
        self._show_rows()
        self._loading = False

    def transfer(self) -> dict:
        devs = [{**self._extra.get(r.did, {}), **r.get()} for r in self._rows[: self._n]]
        dock = {s: {"approach": "forward" if s == "front" else "reverse",
                    "approach_dist_m": round(self._dist[s].value(), 3)} for s in RM.SIDES}
        return RM.normalize_transfer(copy.deepcopy({"devices": devs, "dock": dock, "layout": self._layout_kind}))
