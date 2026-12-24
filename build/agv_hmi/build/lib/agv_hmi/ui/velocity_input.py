"""
velocity_input.py — Panel tốc độ robot (4.24.2: lưu + áp dụng thật vào Nav2).

Mọi panel (trang Điều hướng, trang Dựng Maps) dùng chung một SpeedController: chỉnh ở đâu cũng cập nhật ở
mọi nơi. Bấm "Áp dụng & lưu":
  - kẹp theo giới hạn agv_config, lưu ~/.agv_hmi/speed_config.json;
  - đặt FollowPath.desired_linear_vel / rotate_to_heading_angular_vel (controller_server, RPP) và
    max_velocity / min_velocity (velocity_smoother) qua dịch vụ set_parameters;
  - chỉ báo ✅ khi Nav2 trả lời đã nhận; tự áp lại khi Nav2 khởi động lại;
  - joystick giới hạn theo tốc độ thẳng / quay tối đa.
Giữ nguyên API cũ: signal max_velocity_changed(linear, angular), get_values(), retranslate().
"""
from PyQt6.QtWidgets import (
    QGroupBox, QVBoxLayout, QGridLayout,
    QLabel, QDoubleSpinBox, QPushButton
)
from PyQt6.QtCore import pyqtSignal
from agv_hmi.ui.i18n import tr
from agv_hmi.core import speed_config as SC
from agv_hmi.ui.speed_control import SpeedController
from agv_hmi.ui.i18n import T  # 4.26: chuỗi tiếng Việt -> bản dịch theo câu gốc

_COLORS = {"ok": "#3FB950", "pending": "#E3B341", "partial": "#E3B341", "failed": "#F85149",
           "offline": "#E3B341", "none": "#8B949E"}
_ICON = {"ok": "✅", "pending": "⏳", "partial": "⚠️", "failed": "❌", "offline": "⚠️", "none": "ℹ️"}


class VelocityInputPanel(QGroupBox):
    max_velocity_changed = pyqtSignal(float, float)  # linear_max, angular_max (cho joystick)

    def __init__(self, controller: SpeedController | None = None):
        super().__init__()
        self._ctl = controller or SpeedController.instance()
        self._lin_val, self._ang_val = self._ctl.cfg["max_linear_mps"], self._ctl.cfg["max_angular_rps"]
        self._build()
        self._ctl.changed.connect(self._on_changed)
        self._ctl.status.connect(self._on_status)
        self._fill(self._ctl.cfg)
        self._on_status(self._ctl.last_state, self._ctl.last_text)

    def _spin(self, lo, hi, suffix):
        sp = QDoubleSpinBox()
        sp.setRange(lo, hi); sp.setSingleStep(0.05); sp.setDecimals(2); sp.setSuffix(suffix)
        sp.setMinimumWidth(96)
        return sp

    def _build(self):
        self.setTitle(tr("vel_title"))
        lay = QVBoxLayout(self)
        lay.setSpacing(8)
        self._info = QLabel(tr("vel_info2"))
        self._info.setWordWrap(True)
        self._info.setObjectName("HintLabel")
        lay.addWidget(self._info)

        g = QGridLayout(); g.setHorizontalSpacing(8)
        self._spins, self._lbls = {}, {}
        rows = (("max_linear_mps", "vel_linear2", " m/s"), ("max_reverse_mps", "vel_reverse", " m/s"),
                ("max_angular_rps", "vel_angular2", " rad/s"), ("rotate_angular_rps", "vel_rotate", " rad/s"))
        for r, (k, key, suf) in enumerate(rows):
            lbl = QLabel(tr(key))
            sp = self._spin(SC.LOWER[k], 3.0, suf)
            g.addWidget(lbl, r, 0); g.addWidget(sp, r, 1)
            self._spins[k], self._lbls[k] = sp, (lbl, key)
        lay.addLayout(g)
        self._spins["max_angular_rps"].valueChanged.connect(
            lambda v: self._spins["rotate_angular_rps"].setMaximum(min(v, self._ctl.limits["max_angular_rps"])))

        self._apply_btn = QPushButton(tr("vel_apply_save").replace("&", "&&"))
        self._apply_btn.setObjectName("BtnPrimary")
        self._apply_btn.setFixedHeight(30)
        self._apply_btn.clicked.connect(self._apply)
        lay.addWidget(self._apply_btn)

        self._limit_lbl = QLabel("")
        self._limit_lbl.setWordWrap(True)
        self._limit_lbl.setStyleSheet("color:#8B949E;font-size:10px;")
        lay.addWidget(self._limit_lbl)
        self._status_lbl = QLabel("")
        self._status_lbl.setWordWrap(True)
        lay.addWidget(self._status_lbl)

    # ------------------------------------------------------------------
    def _fill(self, cfg: dict):
        lim = self._ctl.limits
        for k, sp in self._spins.items():
            hi = lim["max_angular_rps"] if k == "rotate_angular_rps" else lim[k]
            sp.blockSignals(True)
            sp.setMaximum(max(SC.LOWER[k], hi))
            sp.setValue(cfg[k])
            sp.blockSignals(False)
        self._spins["rotate_angular_rps"].setMaximum(min(cfg["max_angular_rps"], lim["max_angular_rps"]))
        txt = (T("Giới hạn ({}): thẳng ≤ {:.2f} m/s · lùi ≤ {:.2f} m/s · quay ≤ {:.2f} rad/s", self._ctl.limits_src, lim['max_linear_mps'], lim['max_reverse_mps'], lim['max_angular_rps']))
        ceil = self._guard_ceiling()                                   # 4.25
        if ceil is not None:
            txt += T("\nTrần an toàn (tốc độ theo khoảng trống): ≤ {:.2f} m/s", ceil)
            if cfg["max_linear_mps"] > ceil + 0.01:
                txt += T(" — đặt {:.2f} thì xe vẫn tự giới hạn ở {:.2f}", cfg['max_linear_mps'], ceil)
        self._limit_lbl.setText(txt)

    def _on_changed(self, cfg: dict):
        self._fill(cfg)
        self._lin_val, self._ang_val = cfg["max_linear_mps"], cfg["max_angular_rps"]
        self.max_velocity_changed.emit(self._lin_val, self._ang_val)

    def _on_status(self, state: str, text: str):
        self._status_lbl.setText(f"{_ICON.get(state, '')} {text}")
        self._status_lbl.setStyleSheet(f"color:{_COLORS.get(state, '#8B949E')};font-size:11px;")

    def _apply(self):
        vals = {k: sp.value() for k, sp in self._spins.items()}
        notes = self._ctl.apply(vals)
        prof = self._safety_profile()
        guard_on = bool(((prof or {}).get("speed_guard") or {}).get("enabled", True))
        warn = "" if guard_on else SC.stop_zone_warning(self._ctl.cfg, prof)      # 4.25: vùng tĩnh chỉ khi tắt guard
        extra = "; ".join(notes + ([T("Lưu ý an toàn: {}", warn)] if warn else []))
        if extra:
            self._limit_lbl.setText(self._limit_lbl.text() + "\n⚠️ " + extra)

    def _guard_ceiling(self):
        try:
            import math
            from agv_hmi.core import robot_profile as RP
            c = RP.guard_ceiling(self._safety_profile() or {})
            return c if math.isfinite(c) else None
        except Exception:
            return None

    @staticmethod
    def _safety_profile():
        try:
            from agv_hmi.core import robot_profile as RP
            return RP.active_profile(RP.load_store())
        except Exception:
            return None

    def get_values(self):
        return self._lin_val, self._ang_val

    def retranslate(self):
        self.setTitle(tr("vel_title"))
        self._info.setText(tr("vel_info2"))
        for lbl, key in self._lbls.values():
            lbl.setText(tr(key))
        self._apply_btn.setText(tr("vel_apply_save").replace("&", "&&"))
