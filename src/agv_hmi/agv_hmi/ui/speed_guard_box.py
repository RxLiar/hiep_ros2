"""speed_guard_box.py (4.25) — khung "Tốc độ theo khoảng trống" trong trang Robot & An toàn.

Sửa profile["speed_guard"]: bật/tắt, giảm tốc phanh ĐO ĐƯỢC, thời gian phản ứng, lề, tầm lidar tin cậy.
Hiện ngay trần tốc độ an toàn và bảng "vật cách X m -> tối đa Y m/s".
"""
from __future__ import annotations

from PyQt6.QtCore import pyqtSignal
from PyQt6.QtWidgets import QCheckBox, QDoubleSpinBox, QFormLayout, QGroupBox, QLabel, QVBoxLayout

from agv_hmi.core import robot_profile as RP
from agv_hmi.ui.i18n import T  # 4.26: chuỗi tiếng Việt -> bản dịch theo câu gốc

_FIELDS = (("decel_mps2", T("Giảm tốc phanh đo được (m/s²)"), 0.1, 3.0, 0.05,
            T("Đo thật khi xe CHỞ HÀNG: chạy v, lệnh dừng, đo quãng trượt s -> a = v²/(2·s).\n"
            "Mặc định 0.3 (chưa đo) — trần tốc độ sẽ thấp.")),
           ("reaction_s", T("Thời gian phản ứng (s)"), 0.05, 1.5, 0.05,
            T("Trễ lidar + xử lý + driver trước khi bắt đầu hãm.")),
           ("margin_m", T("Lề còn lại sau khi dừng (m)"), 0.0, 1.0, 0.05, T("Khoảng trống tối thiểu tới vật khi đã dừng.")),
           ("range_m", T("Tầm lidar tin cậy (m)"), 0.5, 10.0, 0.1,
            T("Khoảng cách lidar chắc chắn thấy chân người / càng xe nâng. Ngoài tầm này coi như có thể có vật.")))


class SpeedGuardBox(QGroupBox):
    changed = pyqtSignal()

    def __init__(self, parent=None):
        super().__init__(T("Tốc độ theo khoảng trống (an toàn chủ động)"), parent)
        self._loading = False
        v = QVBoxLayout(self)
        self._on = QCheckBox(T("Bật: xe tự giảm tốc theo khoảng cách tới vật phía trước/sau"))
        self._on.toggled.connect(self._emit)
        v.addWidget(self._on)
        f = QFormLayout()
        self._sp = {}
        for k, label, lo, hi, step, tip in _FIELDS:
            sp = QDoubleSpinBox(); sp.setRange(lo, hi); sp.setSingleStep(step); sp.setDecimals(2)
            sp.setKeyboardTracking(False); sp.setToolTip(tip); sp.valueChanged.connect(self._emit)
            lbl = QLabel(label); lbl.setToolTip(tip)
            f.addRow(lbl, sp)
            self._sp[k] = sp
        v.addLayout(f)
        self._info = QLabel(); self._info.setWordWrap(True)
        v.addWidget(self._info)
        self._table = QLabel(); self._table.setWordWrap(True); self._table.setObjectName("HintLabel")
        v.addWidget(self._table)
        self.set_guard(RP.GUARD_DEFAULT)

    def _emit(self, *_):
        self._refresh()
        if not self._loading:
            self.changed.emit()

    def set_guard(self, g: dict | None):
        g = RP.normalize_guard(g)
        self._loading = True
        self._on.setChecked(g["enabled"])
        for k, sp in self._sp.items():
            sp.setValue(g[k])
        self._loading = False
        self._extra = {"overspeed_tol_mps": g["overspeed_tol_mps"]}
        self._refresh()

    def guard(self) -> dict:
        return RP.normalize_guard({"enabled": self._on.isChecked(), **{k: sp.value() for k, sp in self._sp.items()},
                                   **getattr(self, "_extra", {})})

    def _refresh(self):
        g = self.guard()
        for sp in self._sp.values():
            sp.setEnabled(g["enabled"])
        if not g["enabled"]:
            self._info.setText(T("⚠️ Đang TẮT: chỉ còn vùng STOP/CHẬM tĩnh. Không nên tắt khi chạy > 0,5 m/s ở khu có người."))
            self._info.setStyleSheet("color:#E3B341;")
            self._table.setText("")
            return
        ceil = RP.guard_allowed_speed(g["range_m"], g)
        need_a = 4.0 / (2.0 * max(0.01, g["range_m"] - g["margin_m"] - 2.0 * g["reaction_s"])) \
            if g["range_m"] - g["margin_m"] - 2.0 * g["reaction_s"] > 0 else float("inf")
        self._info.setText(T("Trần tốc độ an toàn: <b>{:.2f} m/s</b> (đường trống, tầm {:.1f} m). ", ceil, g['range_m'])
                           + (T("Để chạy 2,0 m/s cần giảm tốc ≥ {:.2f} m/s² với tầm này.", need_a)
                              if ceil < 2.0 and need_a != float("inf") else ""))
        self._info.setStyleSheet("")
        rows = [f"{d:.1f} m → ≤ {RP.guard_allowed_speed(d, g):.2f} m/s" for d in (0.5, 1.0, 1.5, 2.0, 3.0)
                if d <= g["range_m"] + 1e-6]
        self._table.setText(T("Vật cách mũi/đuôi xe:  ") + "   ·   ".join(rows))
