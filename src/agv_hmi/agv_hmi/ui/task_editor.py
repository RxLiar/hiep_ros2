"""
task_editor.py — Editor nhiều task cho 1 waypoint

Mỗi task là 1 dict:
{
  "type": "conveyor" | "wait" | "confirm" | "io" | "buzzer",
  "order": "parallel" | "sequential",
  # conveyor only:
  "conveyor_ids": [1, 2],          # multi-select 1-4
  "conveyor_mode": "receive"|"send",
  "speed": 75,
  "duration": 5.0,
  # wait only:
  "delay": 3,
}

UI: list tasks ở trên, form edit ở dưới.
"""
import copy
from PyQt6.QtWidgets import (
    QWidget, QVBoxLayout, QHBoxLayout, QGroupBox,
    QLabel, QPushButton, QListWidget, QListWidgetItem,
    QComboBox, QDoubleSpinBox, QSpinBox, QCheckBox,
    QFrame, QButtonGroup, QGridLayout
)
from PyQt6.QtCore import Qt, pyqtSignal
from agv_hmi.ui.i18n import tr
from agv_hmi.core import robot_model as RM            # 4.24.1
from agv_hmi.core import robot_profile as RP
from agv_hmi.ui.i18n import T  # 4.26: chuỗi tiếng Việt -> bản dịch theo câu gốc


def _belt_speed(did: int) -> int:
    """5.0: tốc độ băng tải mặc định lấy từ Cài đặt -> Loại xe."""
    try:
        from agv_hmi.core import robot_model as RM, robot_profile as RP
        return RM.belt_speed(RP.active_profile(RP.load_store()), did)
    except Exception:
        return 75


def _btn(t, obj="", h=28, enabled=True):
    b = QPushButton(t)
    if obj: b.setObjectName(obj)
    b.setFixedHeight(h); b.setEnabled(enabled)
    return b


TASK_TYPES = ["conveyor", "wait", "confirm", "io", "buzzer"]
FORK_TASKS = ["fork_pick", "fork_drop", "fork_lift", "fork_lower", "fork_insert", "fork_retract"]
TYPES_BY_ROBOT = {
    "agv": ["conveyor", "wait", "confirm", "io", "buzzer"],
    "forklift": FORK_TASKS + ["wait", "confirm", "buzzer"],
}
# parameter key -> (i18n label key, min, max, step, decimals, default)
FORK_PARAMS = {
    "approach_height_mm": ("fk_approach_h", 0, 8000, 10, 0, 80),
    "lift_height_mm": ("fk_lift_h", 0, 8000, 10, 0, 200),
    "drop_height_mm": ("fk_drop_h", 0, 8000, 10, 0, 900),
    "release_clearance_mm": ("fk_release", 0, 500, 5, 0, 60),
    "travel_height_mm": ("fk_travel_h", 0, 8000, 10, 0, 150),
    "height_mm": ("fk_height", 0, 8000, 10, 0, 200),
    "insert_depth_m": ("fk_insert", 0.05, 3.0, 0.05, 2, 1.0),
    "retract_m": ("fk_retract", 0.05, 4.0, 0.05, 2, 1.3),
}
FORK_TASK_PARAMS = {
    "fork_pick": ["approach_height_mm", "insert_depth_m", "lift_height_mm", "retract_m"],
    "fork_drop": ["drop_height_mm", "insert_depth_m", "release_clearance_mm", "retract_m", "travel_height_mm"],
    "fork_lift": ["height_mm"], "fork_lower": ["height_mm"],
    "fork_insert": ["insert_depth_m"], "fork_retract": ["retract_m"],
}

def _task_label(task: dict) -> str:
    t = task.get("type", "")
    order = "‖" if task.get("order") == "parallel" else "→"
    if t == "conveyor":
        ids   = task.get("conveyor_ids", [])
        mode  = task.get("operation") or task.get("conveyor_mode", "receive")
        mode_str = tr("conv_receive") if mode == "receive" else tr("conv_send")
        side = task.get("side")
        side_str = f" · {RM.SIDE_VI.get(side, side).lower()}" if side else ""        # 4.24.1
        dk = task.get("dock") or {}
        dock = ""
        if dk.get("enabled"):                                     # 4.23
            dock = " · ⇤ docking" + (T(" ✓dạy") if dk.get("target_lateral_m") is not None else "")
            if any(dk.get(k) for k in ("offset_long_m", "offset_lat_m", "offset_yaw_deg")):      # 4.27.0
                dock += T(" · bù {:+.1f}/{:+.1f} cm {:+.1f}°", (dk.get("offset_long_m") or 0) * 100,
                          (dk.get("offset_lat_m") or 0) * 100, dk.get("offset_yaw_deg") or 0)
        return f"{order} 🏭 BT{ids} {mode_str}{side_str} {task.get('speed',75)}% {task.get('duration',5)}s{dock}"
    elif t == "wait":
        return T("{} ⏱ Dừng {}s", order, task.get('delay', 3))
    elif t == "confirm":
        return T("{} ✋ Chờ xác nhận", order)
    elif t == "io":
        return T("{} ⚡ Tín hiệu IO", order)
    elif t == "buzzer":
        return T("{} 🔔 Phát còi", order)
    elif t in FORK_TASKS:
        bits = ", ".join(f"{k.replace('_mm', '').replace('_m', '')}={task[k]}" for k in FORK_TASK_PARAMS[t] if k in task)
        return f"→ 🏗 {tr('task_' + t)}" + (f" ({bits})" if bits else "")
    return f"{order} {t}"


class TaskEditor(QWidget):
    """
    Widget nhúng vào NavigationPage panel phải.
    tasks_changed emit mỗi khi list task thay đổi.
    """
    tasks_changed = pyqtSignal(list)   # list[dict]
    dock_teach_requested = pyqtSignal(dict)   # 4.23: hồ sơ docking hiện tại -> NavigationPage -> /agv/dock/command

    def __init__(self):
        super().__init__()
        self._tasks: list[dict] = []
        self._editing_idx: int = -1
        self._build()

    # ── Build ────────────────────────────────────────────────────────

    def _build(self):
        root = QVBoxLayout(self)
        root.setContentsMargins(0, 0, 0, 0)
        root.setSpacing(6)

        # ── Task list ────────────────────────────────────────────
        list_row = QHBoxLayout()
        self._task_list = QListWidget()
        self._task_list.setFixedHeight(100)
        self._task_list.currentRowChanged.connect(self._on_task_select)

        btn_col = QVBoxLayout()
        btn_col.setSpacing(4)
        self._add_btn = _btn(tr("task_add"), h=26)
        self._del_btn = _btn(tr("task_del"), "BtnDanger", h=26, enabled=False)
        self._up_btn  = _btn("▲", h=26, enabled=False)
        self._dn_btn  = _btn("▼", h=26, enabled=False)
        self._add_btn.clicked.connect(self._add_task)
        self._del_btn.clicked.connect(self._del_task)
        self._up_btn.clicked.connect(lambda: self._move_task(-1))
        self._dn_btn.clicked.connect(lambda: self._move_task(1))
        for b in (self._add_btn, self._del_btn, self._up_btn, self._dn_btn):
            btn_col.addWidget(b)
        btn_col.addStretch()

        list_row.addWidget(self._task_list)
        list_row.addLayout(btn_col)
        root.addLayout(list_row)

        # ── Task form ─────────────────────────────────────────────
        self._form = QGroupBox(T("Công việc"))
        fl = QVBoxLayout(self._form)
        fl.setSpacing(8)

        # Type selector
        type_row = QHBoxLayout()
        type_row.addWidget(QLabel(T("Loại:")))
        self._types = list(TYPES_BY_ROBOT["agv"])
        self._robot_type = "agv"
        self._type_combo = QComboBox()
        self._type_combo.addItems([tr("task_" + t) for t in self._types])
        self._type_combo.currentIndexChanged.connect(self._on_type_change)
        type_row.addWidget(self._type_combo)
        fl.addLayout(type_row)

        # Fork-lift parameters (shown only for fork tasks)
        self._fork_frame = QFrame()
        ff = QVBoxLayout(self._fork_frame); ff.setContentsMargins(0, 0, 0, 0)
        self._fork_rows = {}
        for key, (lbl_key, lo, hi, step, dec, default) in FORK_PARAMS.items():
            row = QWidget(); rl = QHBoxLayout(row); rl.setContentsMargins(0, 0, 0, 0)
            lbl = QLabel(tr(lbl_key)); sp = QDoubleSpinBox()
            sp.setRange(lo, hi); sp.setSingleStep(step); sp.setDecimals(dec); sp.setValue(default)
            rl.addWidget(lbl, 1); rl.addWidget(sp)
            ff.addWidget(row)
            self._fork_rows[key] = (row, lbl, sp, lbl_key)
        self._fork_frame.setVisible(False)
        fl.addWidget(self._fork_frame)

        # Order selector
        order_row = QHBoxLayout()
        order_row.addWidget(QLabel(tr("task_order")))
        self._order_combo = QComboBox()
        self._order_combo.addItems([tr("task_sequential"), tr("task_parallel")])
        order_row.addWidget(self._order_combo)
        fl.addLayout(order_row)

        # ── Conveyor options ─────────────────────────────────────
        self._conv_frame = QFrame()
        cfl = QVBoxLayout(self._conv_frame)
        cfl.setContentsMargins(0, 0, 0, 0)
        cfl.setSpacing(6)

        # Multi-select băng tải (4.24.1: tên + hướng lấy theo cấu hình MODEL XE, trang Cài đặt -> Model xe)
        self._model_lbl = QLabel("")
        self._model_lbl.setObjectName("HintLabel")
        cfl.addWidget(self._model_lbl)
        bt_row = QHBoxLayout()
        bt_row.addWidget(QLabel(T("Băng tải:")))
        self._conv_checks: list[QCheckBox] = []
        for i in range(1, 5):
            cb = QCheckBox(str(i))
            cb.toggled.connect(self._refresh_sides)
            bt_row.addWidget(cb)
            self._conv_checks.append(cb)
        bt_row.addStretch()
        cfl.addLayout(bt_row)
        # 4.27.1: task cũ dùng băng tải mà model hiện tại không có -> báo rõ (trước đây ô bị ẩn, lưu lại thành BT1)
        self._conv_warn = QLabel("")
        self._conv_warn.setWordWrap(True)
        self._conv_warn.setStyleSheet("color:#F85149;font-size:12px;font-weight:600;")
        self._conv_warn.setVisible(False)
        cfl.addWidget(self._conv_warn)

        # Thao tác + phía chuyển hàng thực tế
        mode_row = QHBoxLayout()
        mode_row.addWidget(QLabel(T("Thao tác:")))
        self._conv_mode = QComboBox()
        self._conv_mode.addItems([tr("conv_receive"), tr("conv_send")])
        mode_row.addWidget(self._conv_mode)
        cfl.addLayout(mode_row)
        mode_row = QHBoxLayout()                          # 5.4.2: hai ô chọn chồng hàng, để vừa khung hẹp
        mode_row.addWidget(QLabel(T("phía")))
        self._conv_side = QComboBox()
        self._conv_side.currentIndexChanged.connect(self._on_side_changed)
        mode_row.addWidget(self._conv_side, 1)
        cfl.addLayout(mode_row)

        # Speed
        spd_row = QHBoxLayout()
        spd_row.addWidget(QLabel(tr("conv_speed")))
        self._conv_speed = QSpinBox()
        self._conv_speed.setRange(0, 100)
        self._conv_speed.setValue(_belt_speed(1))
        self._conv_speed.setSuffix(" %")
        self._conv_speed.setFixedWidth(80)
        spd_row.addStretch()
        spd_row.addWidget(self._conv_speed)
        cfl.addLayout(spd_row)

        # Duration
        dur_row = QHBoxLayout()
        dur_row.addWidget(QLabel(tr("conv_duration")))
        self._conv_dur = QDoubleSpinBox()
        self._conv_dur.setRange(0, 999)
        self._conv_dur.setValue(5.0)
        self._conv_dur.setSingleStep(0.5)
        self._conv_dur.setSuffix(" s")
        self._conv_dur.setSpecialValueText("∞")
        self._conv_dur.setFixedWidth(80)
        dur_row.addStretch()
        dur_row.addWidget(self._conv_dur)
        cfl.addLayout(dur_row)

        # 4.23 — docking: robot đỗ SONG SONG băng tải, LÙI vào vị trí trước khi chuyển hàng, xong thì tiến ra
        self._dock_cb = QCheckBox(T("Docking (chính xác 2 cm)"))
        self._dock_cb.setToolTip(T("Điểm này là ĐIỂM CHỜ (trước vị trí nhận hàng ~1 m, cùng hướng băng tải).\n"
                                 "Robot tới điểm chờ -> chờ băng tải sẵn sàng (PIO) -> lùi thẳng vào, tự sửa lệch\n"
                                 "theo mặt băng tải (lidar) -> chuyển hàng -> tiến ra lại điểm chờ."))
        cfl.addWidget(self._dock_cb)
        dk_row = QHBoxLayout()
        self._dock_side = QComboBox()                # 4.24.1: theo "phía" của task (ẩn, giữ để tương thích)
        self._dock_side.addItem(T("Trái robot"), "left")
        self._dock_side.addItem(T("Phải robot"), "right")
        self._dock_side.addItem(T("Đầu xe"), "front")
        self._dock_side.addItem(T("Đuôi xe"), "rear")
        self._dock_side.setVisible(False)
        self._dock_appr_lbl = QLabel(T("lùi"))
        dk_row.addWidget(self._dock_appr_lbl)
        self._dock_dist = QDoubleSpinBox()
        self._dock_dist.setRange(0.2, 3.0)
        self._dock_dist.setSingleStep(0.05)
        self._dock_dist.setDecimals(2)
        self._dock_dist.setValue(1.0)
        self._dock_dist.setSuffix(" m")
        dk_row.addWidget(self._dock_dist)
        cfl.addLayout(dk_row)
        tch_row = QHBoxLayout()
        self._dock_teach_btn = QPushButton(T("📐 Dạy vị trí đang đứng")); self._dock_teach_btn.setToolTip(T("📐 Dạy vị trí (robot đang đứng ĐÚNG chỗ nhận hàng)"))
        self._dock_teach_btn.clicked.connect(self._teach_dock)
        tch_row.addWidget(self._dock_teach_btn, 1)
        cfl.addLayout(tch_row)
        # 4.27.0: bù sai số sau khi dạy (không cần dạy lại) — riêng cho từng tác vụ (nhận hàng / trả hàng)
        off_row = QGridLayout()
        off_row.setHorizontalSpacing(6)
        off_row.setVerticalSpacing(2)
        self._dock_off_lbl = QLabel(T("Bù sai số:"))
        off_row.addWidget(self._dock_off_lbl, 0, 0, 1, 2); off_row.setColumnStretch(0, 1); off_row.setColumnStretch(1, 1)      # 5.4.2: mỗi số một hàng, ba ô ngang hàng làm khung rộng quá bị cắt
        self._dock_off, self._dock_off_names = {}, {}
        for key, lo, hi, step, suf, tip in (
                ("offset_long_m", -10.0, 10.0, 0.5, " cm", T("Dọc: + = đi vào SÂU hơn theo hướng vào; − = dừng sớm hơn.")),
                ("offset_lat_m", -5.0, 5.0, 0.5, " cm", ""),
                ("offset_yaw_deg", -3.0, 3.0, 0.1, "°", T("Góc: + = robot quay TRÁI thêm (ngược chiều kim đồng hồ)."))):
            sp = QDoubleSpinBox()
            sp.setRange(lo, hi)
            sp.setSingleStep(step)
            sp.setDecimals(1)
            sp.setSuffix(suf)
            sp.setToolTip(tip)
            sp.setMinimumWidth(78)
            r = len(self._dock_off) + 1
            name = QLabel("")
            name.setStyleSheet("font-size:11px;color:#8B949E;")
            self._dock_off[key], self._dock_off_names[key] = sp, name
            off_row.addWidget(name, r, 0)
            off_row.addWidget(sp, r, 1)
        cfl.addLayout(off_row)
        self._dock_off_hint = self._dock_off_lbl          # (giữ tên cũ cho _dock_enable_ui)
        self._dock_info = QLabel("")
        self._dock_info.setWordWrap(True)
        self._dock_info.setObjectName("HintLabel")
        cfl.addWidget(self._dock_info)
        self._dock_taught: dict = {}
        self._dock_cb.toggled.connect(self._dock_enable_ui)
        self._dock_enable_ui(False)
        fl.addWidget(self._conv_frame)

        # ── Wait options ──────────────────────────────────────────
        self._wait_frame = QFrame()
        wfl = QHBoxLayout(self._wait_frame)
        wfl.setContentsMargins(0, 0, 0, 0)
        wfl.addWidget(QLabel(T("Dừng (giây):")))
        self._wait_spin = QSpinBox()
        self._wait_spin.setRange(1, 999)
        self._wait_spin.setValue(3)
        self._wait_spin.setSuffix(" s")
        self._wait_spin.setFixedWidth(80)
        wfl.addStretch()
        wfl.addWidget(self._wait_spin)
        fl.addWidget(self._wait_frame)

        # Apply button
        self._apply_btn = _btn(T("✔ Cập nhật task"), "BtnSuccess", h=30)
        self._apply_btn.clicked.connect(self._apply_form)
        fl.addWidget(self._apply_btn)

        root.addWidget(self._form)

        # Init
        self._on_type_change(0)
        self._form.setVisible(False)

    # ── Logic ────────────────────────────────────────────────────────

    def _refresh_list(self):
        self._task_list.clear()
        for t in self._tasks:
            self._task_list.addItem(f"  {_task_label(t)}")
        self.tasks_changed.emit(copy.deepcopy(self._tasks))

    def _add_task(self):
        first = self._types[0]
        task = {
            "type": first,
            "order": "sequential",
            "conveyor_ids": [1],
            "conveyor_mode": "receive",
            "speed": _belt_speed(1),
            "duration": 5.0,
            "delay": 3,
        }
        if first in FORK_TASKS:
            task.update({k: FORK_PARAMS[k][5] for k in FORK_TASK_PARAMS[first]})
        self._tasks.append(task)
        self._refresh_list()
        self._task_list.setCurrentRow(len(self._tasks) - 1)
        self._form.setVisible(True)

    def _del_task(self):
        row = self._task_list.currentRow()
        if 0 <= row < len(self._tasks):
            self._tasks.pop(row)
            self._editing_idx = -1
            self._refresh_list()
            self._form.setVisible(bool(self._tasks))
            self._del_btn.setEnabled(False)
            self._up_btn.setEnabled(False)
            self._dn_btn.setEnabled(False)

    def _move_task(self, direction: int):
        row = self._task_list.currentRow()
        new_row = row + direction
        if 0 <= new_row < len(self._tasks):
            self._tasks[row], self._tasks[new_row] = \
                self._tasks[new_row], self._tasks[row]
            self._refresh_list()
            self._task_list.setCurrentRow(new_row)

    def _on_task_select(self, row: int):
        ok = 0 <= row < len(self._tasks)
        self._del_btn.setEnabled(ok)
        self._up_btn.setEnabled(ok and row > 0)
        self._dn_btn.setEnabled(ok and row < len(self._tasks) - 1)
        if ok:
            self._editing_idx = row
            self._load_form(self._tasks[row])
            self._form.setVisible(True)

    def set_robot_type(self, robot_type: str):
        """Offer the task types of this robot (AGV: conveyor / fork lift: pallet tasks)."""
        robot_type = robot_type if robot_type in TYPES_BY_ROBOT else "agv"
        if robot_type == self._robot_type:
            return
        self._robot_type = robot_type
        self._types = list(TYPES_BY_ROBOT[robot_type])
        self._type_combo.blockSignals(True)
        self._type_combo.clear()
        self._type_combo.addItems([tr("task_" + t) for t in self._types])
        self._type_combo.blockSignals(False)
        self._editing_idx = -1
        self._form.setVisible(False)
        self._refresh_list()

    def _on_type_change(self, idx: int):
        t = self._types[idx] if 0 <= idx < len(self._types) else self._types[0]
        self._conv_frame.setVisible(t == "conveyor")
        if t == "conveyor" and hasattr(self, "_conv_side"):              # 4.24.1: theo model xe đang áp dụng
            self._apply_model(); self._refresh_sides()
        self._wait_frame.setVisible(t == "wait")
        self._fork_frame.setVisible(t in FORK_TASKS)
        if t in FORK_TASKS:
            for key, (row, _l, _sp, _k) in self._fork_rows.items():
                row.setVisible(key in FORK_TASK_PARAMS[t])

    def _load_form(self, task: dict):
        """Fill form từ task dict."""
        types   = self._types
        t_type  = task.get("type", types[0])
        t_idx   = types.index(t_type) if t_type in types else 0
        self._type_combo.blockSignals(True)
        self._type_combo.setCurrentIndex(t_idx)
        self._type_combo.blockSignals(False)
        self._on_type_change(t_idx)

        order = task.get("order", "sequential")
        self._order_combo.setCurrentIndex(
            0 if order == "sequential" else 1)

        if t_type == "conveyor":
            ids = task.get("conveyor_ids", [1])
            self._apply_model()
            for i, cb in enumerate(self._conv_checks):
                cb.setChecked((i + 1) in ids and not cb.isHidden())
            self._show_missing_conveyors(ids)
            mode = task.get("operation") or task.get("conveyor_mode", "receive")
            self._conv_mode.setCurrentIndex(0 if mode == "receive" else 1)
            self._refresh_sides()
            side = task.get("side") or (task.get("dock") or {}).get("side")
            k = self._conv_side.findData(side) if side else -1
            if k >= 0:
                self._conv_side.setCurrentIndex(k)
            self._conv_speed.setValue(int(task.get("speed", 75)))
            self._conv_dur.setValue(float(task.get("duration", 5.0)))
            dk = task.get("dock") or {}
            self._dock_cb.setChecked(bool(dk.get("enabled")))
            self._dock_side.setCurrentIndex(max(0, self._dock_side.findData(dk.get("side", "left"))))
            self._dock_dist.setValue(float(dk.get("approach_dist_m", 1.0)))
            for key, sp in self._dock_off.items():                   # 4.27.0
                v = float(dk.get(key) or 0.0)
                sp.setValue(v * 100.0 if key.endswith("_m") else v)
            self._dock_taught = {k: dk[k] for k in ("target_lateral_m", "target_angle_rad", "target_reflector_x_m",
                                                     "target_center_m") if dk.get(k) is not None}
            self._show_dock_info()
            self._dock_enable_ui(self._dock_cb.isChecked())
        elif t_type == "wait":
            self._wait_spin.setValue(int(task.get("delay", 3)))
        elif t_type in FORK_TASKS:
            for key in FORK_TASK_PARAMS[t_type]:
                self._fork_rows[key][2].setValue(float(task.get(key, FORK_PARAMS[key][5])))

    def _apply_form(self):
        """Lưu form vào task đang edit."""
        if self._editing_idx < 0 or self._editing_idx >= len(self._tasks):
            return
        types = self._types
        t_idx = self._type_combo.currentIndex()
        t_type = types[t_idx] if 0 <= t_idx < len(types) else types[0]
        order = "sequential" if self._order_combo.currentIndex() == 0 else "parallel"
        if t_type in FORK_TASKS:
            order = "sequential"            # fork steps always run one after another

        task: dict = {"type": t_type, "order": order}

        if t_type == "conveyor":
            ids = [i + 1 for i, cb in enumerate(self._conv_checks) if cb.isChecked()]
            if not ids:                     # 4.27.1: không tự đổi thành BT1 nữa — bắt chọn
                self._conv_warn.setText(T("⚠ Chưa chọn băng tải nào — chọn ít nhất 1 băng tải rồi bấm “Cập nhật task”."))
                self._conv_warn.setVisible(True)
                return
            self._conv_warn.setVisible(False)
            mode = "receive" if self._conv_mode.currentIndex() == 0 else "send"
            task.update({
                "conveyor_ids":   ids,
                "conveyor_mode":  mode,
                "speed":          self._conv_speed.value(),
                "duration":       self._conv_dur.value(),
            })
            side = self._conv_side.currentData()
            if side:                                                       # 4.24.1: phía thực tế + chế độ PLC theo model
                task["side"] = side
                task["operation"] = mode
                task = RM.resolve_conveyor_task(self._profile(), task)
            if self._dock_cb.isChecked():                                  # 4.23
                task["dock"] = {"enabled": True, **self._dock_profile(), **self._dock_taught}
        elif t_type == "wait":
            task["delay"] = self._wait_spin.value()
        elif t_type in FORK_TASKS:
            for key in FORK_TASK_PARAMS[t_type]:
                task[key] = round(self._fork_rows[key][2].value(), 3)

        self._tasks[self._editing_idx] = task
        self._refresh_list()
        self._task_list.setCurrentRow(self._editing_idx)

    # ── 4.23 docking ─────────────────────────────────────────────────
    def _dock_profile(self) -> dict:
        side = self._conv_side.currentData() or self._dock_side.currentData() or "left"
        appr = RM.dock_defaults(self._profile(), side)["approach"]
        out = {"side": side, "approach": appr, "approach_dist_m": round(self._dock_dist.value(), 3)}
        for key, sp in self._dock_off.items():                       # 4.27.0: bù sai số (cm -> m)
            v = sp.value() / (100.0 if key.endswith("_m") else 1.0)
            if abs(v) > 1e-9:
                out[key] = round(v, 4)
        return out

    def _dock_offset_hint(self):
        side = self._conv_side.currentData() or self._dock_side.currentData() or "left"
        end = side in ("front", "rear")
        tip = T("Ngang: + = robot lệch sang TRÁI so với tâm băng tải.") if end else \
            T("Ngang: + = robot đứng SÁT băng tải hơn; − = xa ra.")
        self._dock_off["offset_lat_m"].setToolTip(tip)
        self._dock_off_names["offset_long_m"].setText(T("Dọc (+ vào sâu)"))
        self._dock_off_names["offset_lat_m"].setText(T("Ngang (+ sang trái)") if end else T("Ngang (+ sát BT)"))
        self._dock_off_names["offset_yaw_deg"].setText(T("Góc (+ quay trái)"))
        self._dock_off_lbl.setToolTip(T("Dọc / ngang / góc. Hàng lệch bao nhiêu thì nhập bấy nhiêu (đúng dấu), "
                                        "bấm “Cập nhật task”; lần sau robot dừng theo đích đã bù.") + " " + tip)

    # ── 4.24.1 model xe ──────────────────────────────────────────────
    @staticmethod
    def _profile() -> dict:
        try:
            return RP.active_profile(RP.load_store())
        except Exception:
            return {}

    def _show_missing_conveyors(self, ids):
        devs = {d["id"]: d for d in RM.devices(self._profile())}
        missing = [int(x) for x in ids if int(x) not in devs]
        if missing:
            self._conv_warn.setText(T("⚠ Task này dùng băng tải {} nhưng model “{}” chỉ có: {}. Chọn lại băng tải "
                                      "rồi bấm “Cập nhật task”, hoặc thêm băng tải vào model (Cài đặt → Robot & An toàn "
                                      "→ Thiết bị chuyển hàng).", ", ".join(map(str, missing)),
                                      self._profile().get("name", "—"),
                                      ", ".join(d["name"] for d in devs.values()) or "—"))
        self._conv_warn.setVisible(bool(missing))

    def _apply_model(self):
        prof = self._profile()
        devs = {d["id"]: d for d in RM.devices(prof)}
        for i, cb in enumerate(self._conv_checks):
            d = devs.get(i + 1)
            cb.setVisible(d is not None)
            if d is not None:
                cb.setText(d["name"])
                cb.setToolTip(T("Hướng chuyển hàng: ") + ", ".join(RM.SIDE_VI[s] for s in d["sides"]))
            elif cb.isChecked():
                cb.setChecked(False)
        self._model_lbl.setText(T("Model: {} · {} thiết bị chuyển hàng", prof.get('name', '—'), len(devs)))

    def _refresh_sides(self, *_):
        if not hasattr(self, "_conv_side"):
            return
        ids = [i + 1 for i, cb in enumerate(self._conv_checks) if cb.isChecked()] or [1]
        cur = self._conv_side.currentData()
        sides = RM.allowed_sides(self._profile(), ids)
        self._conv_side.blockSignals(True)
        self._conv_side.clear()
        for s in sides:
            self._conv_side.addItem(RM.SIDE_VI[s], s)
        if not sides:
            self._conv_side.addItem(T("(các băng tải chọn không cùng hướng)"), None)
        k = self._conv_side.findData(cur)
        self._conv_side.setCurrentIndex(k if k >= 0 else 0)
        self._conv_side.blockSignals(False)
        self._on_side_changed()

    def _on_side_changed(self, *_):
        side = self._conv_side.currentData() if hasattr(self, "_conv_side") else None
        if not side:
            return
        k = self._dock_side.findData(side)
        if k >= 0:
            self._dock_side.setCurrentIndex(k)
        dd = RM.dock_defaults(self._profile(), side)
        self._dock_appr_lbl.setText(T("lùi") if dd["approach"] == "reverse" else T("tiến"))
        if not self._dock_taught:
            self._dock_dist.setValue(float(dd["approach_dist_m"]))
        if hasattr(self, "_dock_off"):
            self._dock_offset_hint()

    def _dock_enable_ui(self, on: bool):
        for w in (self._dock_side, self._dock_dist, self._dock_teach_btn, self._dock_info,
                  *self._dock_off.values(), self._dock_off_lbl, self._dock_off_hint):
            w.setEnabled(bool(on))
        self._dock_offset_hint()

    def hide_docking(self, on: bool = True):
        """5.5: điểm đã có cài đặt nhận hàng riêng thì ẩn phần docking cũ của việc băng tải (không xoá dữ liệu)."""
        for w in (self._dock_cb, self._dock_appr_lbl, self._dock_dist, self._dock_teach_btn, self._dock_info, self._dock_off_lbl,
                  *self._dock_off.values(), *self._dock_off_names.values()):
            w.setVisible(not on)

    def _teach_dock(self):
        self._dock_info.setText(T("Đang đo mặt băng tải…"))
        self.dock_teach_requested.emit(self._dock_profile())

    def _show_dock_info(self):
        t = self._dock_taught
        if t.get("target_lateral_m") is None:
            self._dock_info.setText(T("Chưa dạy: robot sẽ giữ khoảng cách đo được lúc bắt đầu lùi (chỉ chính xác "
                                    "nếu điểm chờ đã thẳng hàng). Nên dạy một lần cho mỗi băng tải."))
            return
        import math as _m
        txt = T("Đã dạy: cách mặt băng tải {:.1f} cm, góc {:.2f}°", t['target_lateral_m'] * 100, _m.degrees(t.get('target_angle_rad', 0)))
        if t.get("target_reflector_x_m") is not None:
            txt += T(", phản quang x = {:.3f} m", t['target_reflector_x_m'])
        self._dock_info.setText(txt + T(". Bấm “Cập nhật task” để lưu."))

    def apply_dock_teach(self, status: dict):
        """Kết quả lệnh teach từ conveyor_dock_node (/agv/dock/status)."""
        r = status.get("result") or {}
        if status.get("state") == "TAUGHT" and r.get("ok"):
            self._dock_taught = {k: r[k] for k in ("target_lateral_m", "target_angle_rad", "target_reflector_x_m",
                                                   "target_center_m") if r.get(k) is not None}
            self._show_dock_info()
        else:
            self._dock_info.setText(T("Dạy thất bại: {}", r.get('detail') or status.get('detail') or 'không đo được'))

    # ── Public API ───────────────────────────────────────────────────

    def load_tasks(self, tasks: list[dict]):
        """Load tasks từ waypoint đã lưu."""
        self._tasks = copy.deepcopy(tasks)
        self._editing_idx = -1
        self._refresh_list()
        self._form.setVisible(False)

    def get_tasks(self) -> list[dict]:
        return copy.deepcopy(self._tasks)

    def clear(self):
        self._tasks.clear()
        self._task_list.clear()
        self._editing_idx = -1
        self._form.setVisible(False)