"""charge_settings.py - mục Cài đặt "Tự về sạc" (4.17.0): ngưỡng pin, chính sách nhiệm vụ, tín hiệu tiếp xúc PLC."""
from PyQt6.QtCore import Qt, pyqtSignal
from PyQt6.QtWidgets import (QCheckBox, QComboBox, QFormLayout, QFrame, QGroupBox, QHBoxLayout, QLabel,
                             QPushButton, QSpinBox, QVBoxLayout, QWidget)

from agv_hmi.core import charge_cfg as CC
from agv_hmi.core import prefs
from agv_hmi.ui.i18n import _S, tr
from agv_hmi.ui import charge_i18n  # noqa: F401


class BitRow(QWidget):
    """Hàng ô vuông nhỏ hiển thị từng bit của một mặt nạ PLC (để đối chiếu khi đấu dây)."""

    def __init__(self, width: int):
        super().__init__()
        lay = QHBoxLayout(self)
        lay.setContentsMargins(0, 0, 0, 0)
        lay.setSpacing(2)
        self._cells: list[QLabel] = []
        for i in range(width):
            c = QLabel(str(i))
            c.setAlignment(Qt.AlignmentFlag.AlignCenter)
            c.setFixedSize(24, 22)
            lay.addWidget(c)
            self._cells.append(c)
        lay.addStretch(1)
        self._bits = [False] * width
        self._sel = -1
        self._paint()

    @property
    def width_bits(self) -> int:
        return len(self._cells)

    def set_state(self, bits: list[bool], selected: int):
        self._bits, self._sel = list(bits), selected
        self._paint()

    def _paint(self):
        for i, c in enumerate(self._cells):
            on = i < len(self._bits) and self._bits[i]
            border = "2px solid #F0B72F" if i == self._sel else "1px solid #555"
            c.setStyleSheet(f"background:{'#1A7F37' if on else '#30363D'};color:{'white' if on else '#8B949E'};"
                            f"border:{border};border-radius:3px;font-size:10px;font-weight:600;")


class ChargeSettingsBox(QGroupBox):
    apply_requested = pyqtSignal(dict)

    def __init__(self, role: str = "operator"):
        super().__init__()
        self._role = role
        self._editable = role == "engineer"
        self._status: dict | None = None
        self._plc: tuple[bool, int, int] | None = None     # (online, sensor_mask, pio_in_mask)
        stored = prefs.get("charge_cfg")
        self._cfg, _ = CC.sanitize(stored if isinstance(stored, dict) else {})

        v = QVBoxLayout(self)
        self._c_enable = QCheckBox()
        v.addWidget(self._c_enable)

        form = QFormLayout()
        self._l_low, self._l_emg, self._l_full = QLabel(), QLabel(), QLabel()
        self._s_low, self._s_emg, self._s_full = self._pct_spin(), self._pct_spin(), self._pct_spin()
        form.addRow(self._l_low, self._s_low)
        form.addRow(self._l_emg, self._s_emg)
        form.addRow(self._l_full, self._s_full)
        self._l_mission, self._l_resume = QLabel(), QLabel()
        self._cb_mission, self._cb_resume = QComboBox(), QComboBox()
        for cb in (self._cb_mission, self._cb_resume):
            cb.setSizeAdjustPolicy(QComboBox.SizeAdjustPolicy.AdjustToMinimumContentsLengthWithIcon)
            cb.setMinimumContentsLength(14)
        form.addRow(self._l_mission, self._cb_mission)
        form.addRow(self._l_resume, self._cb_resume)
        v.addLayout(form)

        # tín hiệu tiếp xúc
        self._contact_box = QGroupBox()
        cv = QVBoxLayout(self._contact_box)
        self._hint = QLabel()
        self._hint.setWordWrap(True)
        self._hint.setStyleSheet("color:#8B949E;font-size:11px;")
        cv.addWidget(self._hint)
        cform = QFormLayout()
        self._l_src, self._l_bit = QLabel(), QLabel()
        self._cb_src = QComboBox()
        self._cb_src.setSizeAdjustPolicy(QComboBox.SizeAdjustPolicy.AdjustToMinimumContentsLengthWithIcon)
        self._cb_src.setMinimumContentsLength(14)
        self._s_bit = QSpinBox()
        self._s_bit.setKeyboardTracking(False)
        self._c_high = QCheckBox()
        cform.addRow(self._l_src, self._cb_src)
        cform.addRow(self._l_bit, self._s_bit)
        cform.addRow("", self._c_high)
        cv.addLayout(cform)
        self._l_live, self._live = QLabel(), QLabel()
        live_row = QHBoxLayout()
        live_row.addWidget(self._l_live)
        live_row.addWidget(self._live, 1)
        cv.addLayout(live_row)
        self._t_sensor, self._t_pio = QLabel(), QLabel()
        for t in (self._t_sensor, self._t_pio):
            t.setStyleSheet("color:#8B949E;font-size:11px;")
        self._bits_sensor, self._bits_pio = BitRow(16), BitRow(8)
        cv.addWidget(self._t_sensor)
        cv.addWidget(self._bits_sensor)
        cv.addWidget(self._t_pio)
        cv.addWidget(self._bits_pio)
        v.addWidget(self._contact_box)

        sep = QFrame()
        sep.setFrameShape(QFrame.Shape.HLine)
        sep.setStyleSheet("color:#30363D;")
        v.addWidget(sep)
        self._warn = QLabel()
        self._warn.setWordWrap(True)
        self._warn.setStyleSheet("color:#D29922;font-size:12px;")
        v.addWidget(self._warn)
        self._ro = QLabel()
        self._ro.setStyleSheet("color:#8B949E;font-size:11px;")
        v.addWidget(self._ro)
        self._robot = QLabel()
        self._robot.setWordWrap(True)
        self._robot.setStyleSheet("color:#8B949E;font-size:11px;")
        v.addWidget(self._robot)
        row = QHBoxLayout()
        self._b_apply = QPushButton()
        self._b_apply.setObjectName("BtnPrimary")
        self._b_apply.setFixedHeight(34)
        self._b_apply.setMinimumWidth(180)
        self._b_apply.setCursor(Qt.CursorShape.PointingHandCursor)
        self._b_apply.setStyleSheet(
            "QPushButton{background:#1158C7;color:#FFFFFF;border:none;border-radius:8px;font-weight:600;padding:0 16px;}"
            "QPushButton:hover{background:#388BFD;}QPushButton:pressed{background:#0D44A0;}"
            "QPushButton:disabled{background:#1C2D40;color:#6E7681;}")
        self._b_apply.clicked.connect(self._apply)
        row.addWidget(self._b_apply)
        row.addStretch(1)
        v.addLayout(row)
        self._msg = QLabel()
        self._msg.setStyleSheet("color:#3FB950;font-size:12px;")
        v.addWidget(self._msg)

        self._loading = True
        self._fill_combos()
        self._load(self._cfg)
        self._loading = False
        for w in (self._c_enable, self._c_high):
            w.toggled.connect(self._on_changed)
        for w in (self._s_low, self._s_emg, self._s_full, self._s_bit):
            w.valueChanged.connect(self._on_changed)
        for w in (self._cb_mission, self._cb_resume, self._cb_src):
            w.currentIndexChanged.connect(self._on_changed)
        self._editable_widgets = (self._c_enable, self._s_low, self._s_emg, self._s_full, self._cb_mission,
                                  self._cb_resume, self._cb_src, self._s_bit, self._c_high, self._b_apply)
        for w in self._editable_widgets:
            w.setEnabled(self._editable)
        self.retranslate()

    # ── dựng widget ────────────────────────────────────────────
    @staticmethod
    def _pct_spin() -> QSpinBox:
        s = QSpinBox()
        s.setRange(3, 100)
        s.setSuffix(" %")
        s.setKeyboardTracking(False)
        return s

    def _fill_combos(self):
        self._cb_mission.clear()
        for k in CC.MISSION_POLICIES:
            self._cb_mission.addItem("", k)
        self._cb_resume.clear()
        for k in CC.RESUME_POLICIES:
            self._cb_resume.addItem("", k)
        self._cb_src.clear()
        for k in CC.CONTACT_SOURCES:
            self._cb_src.addItem("", k)

    def _load(self, cfg: dict):
        self._c_enable.setChecked(bool(cfg["enabled"]))
        self._s_low.setValue(int(round(cfg["low_pct"])))
        self._s_emg.setValue(int(round(cfg["emergency_pct"])))
        self._s_full.setValue(int(round(cfg["full_pct"])))
        self._cb_mission.setCurrentIndex(CC.MISSION_POLICIES.index(cfg["mission_policy"]))
        self._cb_resume.setCurrentIndex(CC.RESUME_POLICIES.index(cfg["resume_policy"]))
        self._cb_src.setCurrentIndex(CC.CONTACT_SOURCES.index(cfg["contact_source"]))
        self._update_bit_range()
        self._s_bit.setValue(int(cfg["contact_bit"]))
        self._c_high.setChecked(bool(cfg["contact_active_high"]))

    def _update_bit_range(self):
        pio = self._cb_src.currentData() == "pio_in"
        self._s_bit.setRange(0, 7 if pio else 15)

    # ── cấu hình hiện trên màn hình ────────────────────────────
    def current_config(self) -> dict:
        d = dict(self._cfg)
        d.update({
            "enabled": self._c_enable.isChecked(), "low_pct": float(self._s_low.value()),
            "emergency_pct": float(self._s_emg.value()), "full_pct": float(self._s_full.value()),
            "mission_policy": self._cb_mission.currentData(), "resume_policy": self._cb_resume.currentData(),
            "contact_source": self._cb_src.currentData(), "contact_bit": int(self._s_bit.value()),
            "contact_active_high": self._c_high.isChecked(),
        })
        return CC.sanitize(d)[0]

    def _on_changed(self, *_):
        if self._loading:
            return
        self._update_bit_range()
        self._msg.setText("")
        self._refresh_warn()
        self._refresh_live()

    def _refresh_warn(self):
        raw = {"enabled": self._c_enable.isChecked(), "low_pct": self._s_low.value(),
               "emergency_pct": self._s_emg.value(), "full_pct": self._s_full.value()}
        _, warns = CC.sanitize({**self._cfg, **raw})
        self._warn.setText("\n".join("⚠ " + tr("cs_w_" + w) for w in map(CC.warning_code, warns)))

    # ── dữ liệu sống ───────────────────────────────────────────
    def set_status(self, st):
        self._status = st if isinstance(st, dict) else None
        self._refresh_robot()

    def set_plc(self, online: bool, sensor_mask: int, pio_in_mask: int):
        self._plc = (bool(online), int(sensor_mask), int(pio_in_mask))
        self._refresh_live()

    def _refresh_live(self):
        src, bit = self._cb_src.currentData(), int(self._s_bit.value())
        online, sm, pio = self._plc if self._plc else (False, None, None)
        usable = self._plc is not None and online
        self._bits_sensor.set_state(CC.bits(sm if usable else None, 16), bit if src == "sensor_mask" else -1)
        self._bits_pio.set_state(CC.bits(pio if usable else None, 8), bit if src == "pio_in" else -1)
        if src == "none" or not usable:
            self._live.setText(tr("cs_live_na"))
            self._live.setStyleSheet("color:#8B949E;")
            return
        val = bool(((sm if src == "sensor_mask" else pio) >> bit) & 1)
        contact = val if self._c_high.isChecked() else (not val)
        self._live.setText(("● " + tr("cs_live_on")) if contact else ("○ " + tr("cs_live_off")))
        self._live.setStyleSheet(f"color:{'#3FB950' if contact else '#8B949E'};font-weight:700;")

    def _refresh_robot(self):
        st = self._status
        if not st:
            self._robot.setText(tr("cs_no_robot"))
            return
        c = st.get("cfg") or {}
        try:
            self._robot.setText(tr("cs_robot_cfg", f"{float(c['low_pct']):g}", f"{float(c['emergency_pct']):g}",
                                   f"{float(c['full_pct']):g}", tr("cs_mp_" + str(c["mission_policy"])),
                                   tr("cs_rp_" + str(c["resume_policy"]))))
        except (KeyError, TypeError, ValueError):
            self._robot.setText(tr("cs_no_robot"))
            return
        if st.get("warnings"):
            self._robot.setText(self._robot.text() + "\n⚠ " + "; ".join(
                tr("cs_w_" + CC.warning_code(w)) for w in st["warnings"] if ("cs_w_" + CC.warning_code(w)) in _S))

    # ── áp dụng ────────────────────────────────────────────────
    def _apply(self):
        cfg = self.current_config()
        self._cfg = cfg
        self._loading = True
        self._load(cfg)                      # hiển thị giá trị đã được chuẩn hoá
        self._loading = False
        prefs.set("charge_cfg", cfg)
        prefs.set("charge_cfg_applied", True)
        self._refresh_warn()
        self._msg.setText("✔ " + tr("cs_applied"))
        self.apply_requested.emit(cfg)

    def retranslate(self):
        self.setTitle("🔋 " + tr("cs_title"))
        self._c_enable.setText(tr("cs_enable"))
        self._l_low.setText(tr("cs_low")); self._l_emg.setText(tr("cs_emg")); self._l_full.setText(tr("cs_full"))
        self._l_mission.setText(tr("cs_mission")); self._l_resume.setText(tr("cs_resume"))
        for i, k in enumerate(CC.MISSION_POLICIES):
            self._cb_mission.setItemText(i, tr("cs_mp_" + k))
        for i, k in enumerate(CC.RESUME_POLICIES):
            self._cb_resume.setItemText(i, tr("cs_rp_" + k))
        for i, k in enumerate(CC.CONTACT_SOURCES):
            self._cb_src.setItemText(i, tr("cs_src_" + k))
        self._contact_box.setTitle(tr("cs_contact_title"))
        self._hint.setText(tr("cs_hint_contact"))
        self._l_src.setText(tr("cs_contact_src")); self._l_bit.setText(tr("cs_bit"))
        self._c_high.setText(tr("cs_active_high")); self._l_live.setText(tr("cs_live") + ":")
        self._t_sensor.setText(tr("cs_bits_sensor")); self._t_pio.setText(tr("cs_bits_pio"))
        self._b_apply.setText(tr("cs_apply"))
        self._ro.setText("" if self._editable else tr("cs_readonly"))
        self._ro.setVisible(not self._editable)
        self._refresh_warn(); self._refresh_live(); self._refresh_robot()

