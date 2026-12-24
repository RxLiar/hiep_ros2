"""accel_settings.py — khung "Gia tốc theo loại hàng" ở trang Cài đặt.

4.26.1: 3 ô gia tốc (Nav2 velocity_smoother + joystick).
4.27.0: HỒ SƠ theo loại hàng. Mỗi hồ sơ: tăng tốc max + hệ số + thời gian tăng dần, giảm tốc max + hệ số + thời gian
tăng dần, gia tốc quay. Kỹ sư sửa / thêm / xoá; kỹ sư và người vận hành đều CHỌN được hồ sơ đang dùng.

Chọn hồ sơ ("Dùng hồ sơ này"):
  - lưu ~/.agv_hmi/motion_profile.json (safety_monitor đọc khi khởi động);
  - phát /motion_profile (latched) -> motion_shaper trong safety_monitor: đường cong tăng / giảm dần cho MỌI lệnh
    (Nav2, joystick, executive). Lớp an toàn vẫn cắt ngay khi có vật cản;
  - gia tốc max -> Nav2 velocity_smoother (SpeedController, như 4.26.1).
"""
from __future__ import annotations

import copy

from PyQt6.QtCore import QPointF, Qt, pyqtSignal
from PyQt6.QtGui import QColor, QPainter, QPainterPath, QPen
from PyQt6.QtWidgets import (QComboBox, QDoubleSpinBox, QGridLayout, QGroupBox, QHBoxLayout, QInputDialog, QLabel,
                             QLineEdit, QMessageBox, QPushButton, QVBoxLayout, QWidget)

from agv_hmi.core import motion_profiles as MP
from agv_hmi.core import speed_config as SC
from agv_hmi.ui.i18n import T
from agv_hmi.ui.v5.theme import qc, qn  # noqa: F401
from agv_hmi.ui.speed_control import SpeedController

_COLORS = {"ok": "#3FB950", "pending": "#E3B341", "partial": "#E3B341", "failed": "#F85149",
           "offline": "#E3B341", "none": "#8B949E"}
_ICON = {"ok": "✅", "pending": "⏳", "partial": "⚠️", "failed": "❌", "offline": "⚠️", "none": "ℹ️"}


class CurvePreview(QWidget):
    """Hai đồ thị v(t): tăng tốc (trái) và hãm (phải, nét đứt = hãm đều với hệ số 0)."""

    def __init__(self):
        super().__init__()
        self.setMinimumHeight(130)
        self._pv = None

    def set_preview(self, pv: dict):
        self._pv = pv
        self.update()

    def paintEvent(self, ev):
        if not self._pv:
            return
        p = QPainter(self)
        p.setRenderHint(QPainter.RenderHint.Antialiasing)
        w, h = self.width(), self.height()
        gap = 16
        half = (w - gap) / 2
        pv = self._pv
        tmax = max(pv["t_up"], pv["t_down"], 0.5)
        self._panel(p, 0, half, h, [(pv["up"], "#58A6FF", False)], pv["vmax"], tmax, T("Tăng tốc"))
        self._panel(p, half + gap, half, h, [(pv["down_hard"], "#8B949E", True), (pv["down"], "#3FB950", False)],
                    pv["vmax"], tmax, T("Giảm tốc"))
        p.end()

    @staticmethod
    def _panel(p, x0, w, h, series, vmax, tmax, title):
        top, bot, left = 16, h - 16, x0 + 6
        p.setPen(QPen(qn(139, 148, 158, 150), 1))
        p.drawLine(QPointF(left, bot), QPointF(x0 + w, bot))
        p.drawLine(QPointF(left, top), QPointF(left, bot))
        p.setPen(qn(139, 148, 158))
        f = p.font()
        f.setPointSizeF(max(7.0, f.pointSizeF() - 1.5))
        p.setFont(f)
        p.drawText(QPointF(left + 4, top - 4), f"{title} · {vmax:.2f} m/s")
        p.drawText(QPointF(x0 + w - 44, bot + 13), f"{tmax:.1f} s")
        for pts, col, dashed in series:
            pen = QPen(qc(col), 2)
            if dashed:
                pen.setStyle(Qt.PenStyle.DashLine)
                pen.setWidthF(1.2)
            p.setPen(pen)
            path = QPainterPath()
            for i, (t, v) in enumerate(pts[::3] + [pts[-1]]):
                pt = QPointF(left + (w - 6) * t / tmax, bot - (bot - top) * (v / vmax if vmax > 0 else 0))
                path.moveTo(pt) if i == 0 else path.lineTo(pt)
            p.drawPath(path)


class AccelSettingsBox(QGroupBox):
    motion_profile_changed = pyqtSignal(str)       # JSON hồ sơ đang dùng -> MainWindow -> /motion_profile

    def __init__(self, role: str = "operator", controller: SpeedController | None = None, path: str | None = None):
        super().__init__()
        self._ctl = controller or SpeedController.instance()
        self._path = path
        self._editable = role == "engineer"
        self._store = MP.load(self._ctl.limits, path)
        self._robot_motion = None
        self._build()
        self._ctl.changed.connect(lambda _c: self._refresh_preview())
        self._ctl.status.connect(self._on_status)
        self.retranslate()
        from agv_hmi.ui.v5.fit import fold
        fold(self._hint)                                                       # 5.0: giải thích gấp vào nút (i)
        self._reload_combo(self._store["active"])
        self._on_status(self._ctl.last_state, self._ctl.last_text)

    # ------------------------------------------------------------------ dựng giao diện
    def _spin(self, lo, hi, step, dec, suffix):
        sp = QDoubleSpinBox()
        sp.setRange(lo, hi)
        sp.setSingleStep(step)
        sp.setDecimals(dec)
        sp.setSuffix(suffix)
        sp.setMinimumWidth(96)
        sp.setEnabled(self._editable)
        sp.valueChanged.connect(self._refresh_preview)
        return sp

    def _build(self):
        lay = QVBoxLayout(self)
        lay.setSpacing(8)
        self._hint = QLabel()
        self._hint.setWordWrap(True)
        self._hint.setObjectName("HintLabel")
        lay.addWidget(self._hint)

        row = QHBoxLayout()
        self._l_prof = QLabel()
        self._combo = QComboBox()
        self._combo.setMinimumWidth(200)
        self._combo.currentIndexChanged.connect(self._on_pick)
        self._use_btn = QPushButton()
        self._use_btn.setObjectName("BtnPrimary")
        self._use_btn.setFixedHeight(32)
        self._use_btn.clicked.connect(self.use_selected)
        row.addWidget(self._l_prof)
        row.addWidget(self._combo, 1)
        row.addWidget(self._use_btn)
        lay.addLayout(row)
        self._active_lbl = QLabel()
        self._active_lbl.setStyleSheet("font-weight:600;")
        lay.addWidget(self._active_lbl)

        g = QGridLayout()
        g.setHorizontalSpacing(10)
        self._l_name = QLabel()
        self._name = QLineEdit()
        self._name.setMaxLength(40)
        self._name.setEnabled(self._editable)
        g.addWidget(self._l_name, 0, 0)
        g.addWidget(self._name, 0, 1, 1, 3)
        self._h_max, self._h_coef, self._h_ramp = QLabel(), QLabel(), QLabel()
        for c, l in ((1, self._h_max), (2, self._h_coef), (3, self._h_ramp)):
            l.setStyleSheet("color:#8B949E;font-size:11px;")
            g.addWidget(l, 1, c)
        self._l_acc, self._l_dec, self._l_ang = QLabel(), QLabel(), QLabel()
        self._sp = {
            "accel_mps2": self._spin(0.05, 3.0, 0.05, 2, " m/s²"),
            "accel_coef": self._spin(0.0, 1.0, 0.05, 2, ""),
            "accel_ramp_s": self._spin(0.1, 5.0, 0.1, 1, " s"),
            "decel_mps2": self._spin(0.05, 3.0, 0.05, 2, " m/s²"),
            "decel_coef": self._spin(0.0, 1.0, 0.05, 2, ""),
            "decel_ramp_s": self._spin(0.1, 5.0, 0.1, 1, " s"),
            "angular_accel_rps2": self._spin(0.1, 6.0, 0.1, 2, " rad/s²"),
        }
        g.addWidget(self._l_acc, 2, 0)
        g.addWidget(self._sp["accel_mps2"], 2, 1)
        g.addWidget(self._sp["accel_coef"], 2, 2)
        g.addWidget(self._sp["accel_ramp_s"], 2, 3)
        g.addWidget(self._l_dec, 3, 0)
        g.addWidget(self._sp["decel_mps2"], 3, 1)
        g.addWidget(self._sp["decel_coef"], 3, 2)
        g.addWidget(self._sp["decel_ramp_s"], 3, 3)
        g.addWidget(self._l_ang, 4, 0)
        g.addWidget(self._sp["angular_accel_rps2"], 4, 1)
        lay.addLayout(g)

        self._curve = CurvePreview()
        lay.addWidget(self._curve)
        self._pv_lbl = QLabel()
        self._pv_lbl.setWordWrap(True)
        self._pv_lbl.setStyleSheet("font-size:12px;")
        lay.addWidget(self._pv_lbl)

        btns = QHBoxLayout()
        self._save_btn, self._add_btn, self._del_btn = QPushButton(), QPushButton(), QPushButton()
        for b in (self._save_btn, self._add_btn, self._del_btn):
            b.setFixedHeight(30)
            b.setVisible(self._editable)
            btns.addWidget(b)
        self._save_btn.setObjectName("BtnPrimary")
        self._save_btn.clicked.connect(self.save_current)
        self._add_btn.clicked.connect(self._add_profile)
        self._del_btn.clicked.connect(self._delete_profile)
        lay.addLayout(btns)

        self._limit_lbl = QLabel()
        self._limit_lbl.setWordWrap(True)
        self._limit_lbl.setStyleSheet("color:#8B949E;font-size:11px;")
        lay.addWidget(self._limit_lbl)
        self._warn_lbl = QLabel()
        self._warn_lbl.setWordWrap(True)
        self._warn_lbl.setStyleSheet("color:#E3B341;font-size:11px;")
        lay.addWidget(self._warn_lbl)
        self._status_lbl = QLabel()
        self._status_lbl.setWordWrap(True)
        lay.addWidget(self._status_lbl)
        self._robot_lbl = QLabel()
        self._robot_lbl.setWordWrap(True)
        self._robot_lbl.setStyleSheet("font-size:11px;")
        lay.addWidget(self._robot_lbl)
        self._ro = QLabel()
        self._ro.setStyleSheet("color:#8B949E;font-size:11px;")
        lay.addWidget(self._ro)

    # ------------------------------------------------------------------ dữ liệu
    def _reload_combo(self, select_id: str):
        self._combo.blockSignals(True)
        self._combo.clear()
        for p in self._store["profiles"]:
            mark = "  ✔" if p["id"] == self._store["active"] else ""
            self._combo.addItem(MP.label(p) + mark, p["id"])
        i = max(0, self._combo.findData(select_id))
        self._combo.setCurrentIndex(i)
        self._combo.blockSignals(False)
        self._on_pick()

    def selected_id(self) -> str:
        return str(self._combo.currentData() or self._store["active"])

    def _on_pick(self, *_):
        p = MP.get(self._store, self.selected_id()) or MP.active(self._store)
        self._name.setText(MP.label(p))
        for k, sp in self._sp.items():
            sp.blockSignals(True)
            if k in MP.LOWER:
                sp.setMaximum(max(MP.LOWER[k], float(self._ctl.limits.get(k, sp.maximum()))))
            sp.setValue(p[k])
            sp.blockSignals(False)
        self._use_btn.setEnabled(p["id"] != self._store["active"])
        self._del_btn.setEnabled(len(self._store["profiles"]) > 1)
        a = MP.active(self._store)
        self._active_lbl.setText(T("Đang dùng: {}", MP.label(a)))
        self._refresh_preview()

    def edited(self) -> dict:
        p = copy.deepcopy(MP.get(self._store, self.selected_id()) or MP.active(self._store))
        n = self._name.text().strip()
        p["name"] = p["name"] if n in ("", MP.label(p)) else n
        for k, sp in self._sp.items():
            p[k] = round(sp.value(), 3)
        return p

    def _refresh_preview(self, *_):
        prof = self.edited()
        vmax = float(self._ctl.cfg["max_linear_mps"])
        pv = MP.preview(prof, vmax)
        self._curve.set_preview(pv)
        self._pv_lbl.setText(
            T("Tăng tốc 0 → {:.2f} m/s: {:.1f} s · {:.2f} m", vmax, pv["t_up"], pv["s_up"]) + "\n" +
            T("Hãm {:.2f} m/s → 0: {:.1f} s · {:.2f} m (trôi thêm {:.0f} cm so với hãm đều)", vmax, pv["t_down"],
              pv["s_down"], pv["s_extra"] * 100))
        lim = self._ctl.limits
        self._limit_lbl.setText(T("Giới hạn ({}): tăng tốc ≤ {:.2f} m/s² · giảm tốc ≤ {:.2f} m/s² · quay ≤ {:.2f} rad/s²",
                                  self._ctl.limits_src, lim.get("accel_mps2", 0.3), lim.get("decel_mps2", 0.3),
                                  lim.get("angular_accel_rps2", 1.0)))
        cfg = dict(self._ctl.cfg, **MP.speed_fields(prof))
        self._warn_lbl.setText("\n".join("⚠️ " + m for m in SC.accel_warnings(cfg, self._guard())))

    # ------------------------------------------------------------------ hành động
    def use_selected(self) -> bool:
        """Kỹ sư hoặc người vận hành: dùng hồ sơ đang chọn cho robot."""
        pid = self.selected_id()
        if MP.get(self._store, pid) is None:
            return False
        self._store["active"] = pid
        MP.save(self._store, self._path)
        self._apply_active()
        self._reload_combo(pid)
        return True

    def _apply_active(self):
        prof = MP.active(self._store)
        self._ctl.apply(MP.speed_fields(prof))                  # Nav2 velocity_smoother (gia tốc max)
        self.motion_profile_changed.emit(MP.robot_payload(prof))  # safety_monitor (đường cong)

    def publish_active(self):
        """Khi khởi động HMI: gửi lại hồ sơ đang dùng (topic latched)."""
        self.motion_profile_changed.emit(MP.robot_payload(MP.active(self._store)))

    def save_current(self) -> list[str]:
        if not self._editable:
            return []
        try:
            q, notes = MP.upsert(self._store, self.edited(), self._ctl.limits)
        except ValueError as exc:
            self._warn_lbl.setText("⚠️ " + str(exc))
            return []
        MP.save(self._store, self._path)
        if q["id"] == self._store["active"]:
            self._apply_active()
        self._reload_combo(q["id"])
        if notes:
            self._warn_lbl.setText((self._warn_lbl.text() + "\n" if self._warn_lbl.text() else "") + "⚠️ " + "; ".join(notes))
        return notes

    def add_profile(self, name: str) -> str | None:
        if not self._editable or not name.strip():
            return None
        p = self.edited()
        p["id"], p["name"] = MP.new_id(self._store, name.strip()), name.strip()
        try:
            MP.upsert(self._store, p, self._ctl.limits)
        except ValueError as exc:
            self._warn_lbl.setText("⚠️ " + str(exc))
            return None
        MP.save(self._store, self._path)
        self._reload_combo(p["id"])
        return p["id"]

    def _add_profile(self):
        name, ok = QInputDialog.getText(self, T("Thêm hồ sơ"), T("Tên loại hàng (bắt đầu từ giá trị đang hiện):"))
        if ok:
            self.add_profile(name)

    def delete_selected(self) -> bool:
        if not self._editable:
            return False
        was_active = self.selected_id() == self._store["active"]
        try:
            MP.remove(self._store, self.selected_id())
        except ValueError as exc:
            self._warn_lbl.setText("⚠️ " + str(exc))
            return False
        MP.save(self._store, self._path)
        if was_active:
            self._apply_active()
        self._reload_combo(self._store["active"])
        return True

    def _delete_profile(self):
        p = MP.get(self._store, self.selected_id())
        if p and QMessageBox.question(self, T("Xoá hồ sơ"), T("Xoá hồ sơ “{}”?", MP.label(p))) == \
                QMessageBox.StandardButton.Yes:
            self.delete_selected()

    # ------------------------------------------------------------------ trạng thái
    def _on_status(self, state: str, text: str):
        self._status_lbl.setText(f"{_ICON.get(state, '')} Nav2: {text}")
        self._status_lbl.setStyleSheet(f"color:{_COLORS.get(state, '#8B949E')};font-size:11px;")

    def feed_robot_motion(self, motion: dict | None):
        """Từ /safety_state["motion"]: hồ sơ safety_monitor đang dùng THẬT."""
        self._robot_motion = motion
        want = MP.active(self._store)["name"]
        if not isinstance(motion, dict):
            self._robot_lbl.setText(T("ℹ️ Robot: chưa nhận trạng thái safety_monitor (bản 4.27 trở lên mới có)."))
            self._robot_lbl.setStyleSheet("color:#8B949E;font-size:11px;")
        elif motion.get("active") and motion.get("profile") == want:
            self._robot_lbl.setText(T("✅ Robot (safety_monitor) đang dùng hồ sơ “{}”.", want))
            self._robot_lbl.setStyleSheet("color:#3FB950;font-size:11px;")
        else:
            self._robot_lbl.setText(T("⏳ Robot đang dùng “{}”, chưa nhận “{}”.", motion.get("profile") or "—", want))
            self._robot_lbl.setStyleSheet("color:#E3B341;font-size:11px;")

    @staticmethod
    def _guard() -> dict | None:
        try:
            from agv_hmi.core import robot_profile as RP
            return RP.normalize_guard((RP.active_profile(RP.load_store()) or {}).get("speed_guard"))
        except Exception:
            return None

    def retranslate(self):
        self.setTitle(T("Gia tốc theo loại hàng"))
        self._hint.setText(T("Mỗi loại hàng một hồ sơ. Hệ số (0–1) làm gia tốc tăng dần trong “thời gian tăng dần”: "
                             "0 = dùng ngay mức max, 1 = bắt đầu từ 0 rồi tăng đều lên max. Giảm tốc giữ mức max tới khi "
                             "dừng hẳn. Áp dụng cho Nav2, joystick và lệnh dừng; lớp an toàn vẫn cắt tốc độ NGAY khi có "
                             "vật cản."))
        self._l_prof.setText(T("Hồ sơ"))
        self._use_btn.setText(T("✔ Dùng hồ sơ này"))
        self._l_name.setText(T("Tên loại hàng"))
        self._h_max.setText(T("Mức max"))
        self._h_coef.setText(T("Hệ số (0–1)"))
        self._h_ramp.setText(T("Thời gian tăng dần"))
        self._l_acc.setText(T("Tăng tốc"))
        self._l_dec.setText(T("Giảm tốc"))
        self._l_ang.setText(T("Gia tốc quay"))
        self._save_btn.setText(T("💾 Lưu hồ sơ"))
        self._add_btn.setText(T("➕ Thêm hồ sơ"))
        self._del_btn.setText(T("🗑 Xoá"))
        self._ro.setText("" if self._editable else T("Người vận hành chỉ chọn được hồ sơ; kỹ sư mới sửa được giá trị."))
        self._ro.setVisible(not self._editable)
        a = MP.active(self._store)
        for i in range(self._combo.count()):
            q = MP.get(self._store, self._combo.itemData(i))
            if q:
                self._combo.setItemText(i, MP.label(q) + ("  ✔" if q["id"] == a["id"] else ""))
        q = MP.get(self._store, self.selected_id())
        if q and MP.label({**q, "name": self._name.text()}) == MP.label(q):          # tên có sẵn, chưa sửa: đổi theo ngôn ngữ
            self._name.setText(MP.label(q))
        self._active_lbl.setText(T("Đang dùng: {}", MP.label(a)))
        self.feed_robot_motion(self._robot_motion)
        self._refresh_preview()
