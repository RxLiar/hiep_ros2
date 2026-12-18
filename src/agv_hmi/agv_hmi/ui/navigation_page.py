"""
navigation_page.py — Màn hình Navigation (4.13: waypoint có tên, đường đi trực quan, panel chia tab)

Engineer:  click map thêm waypoint, đặt tên / lấy từ Station, sắp thứ tự, đặt multi-task, lưu lộ trình
Operator:  load lộ trình sẵn (read-only), xem đường đi, chạy mission

Layout:
  [ErrorHeader]
  [MapWidget + Joystick overlay]  |  [Panel phải 392px]

Panel phải:
  Tab "Lộ trình": MAP · danh sách waypoint (tên, toạ độ, khoảng cách, task) · chi tiết điểm · lưu lộ trình
  Tab "Robot":    loại robot · NAV2 · pose · vận tốc · pose estimate
  Ghim cuối:      điều khiển mission Start / Stop / Pause / Resume (luôn thấy ở mọi tab)

Tương thích ngược: mỗi waypoint vẫn là {label, x, y, tasks}; chỉ THÊM khoá tuỳ chọn
``name`` và ``station_id``. ``label`` ("1","2",...,"E") giữ nguyên ý nghĩa nên MainWindow,
RoutesPage và routes.json cũ không bị ảnh hưởng.
"""
import os
import copy
import math
import json

from PyQt6.QtWidgets import (
    QWidget, QVBoxLayout, QHBoxLayout, QSplitter,
    QGroupBox, QLabel, QPushButton, QScrollArea,
    QListWidget, QListWidgetItem, QLineEdit,
    QFileDialog, QMessageBox, QFrame, QComboBox,
    QStackedWidget, QButtonGroup, QCheckBox
)
from PyQt6.QtCore import Qt, pyqtSignal, QTimer

from agv_hmi.ui.collapsible import CollapsiblePanel, make_groups_collapsible
from agv_hmi.ui.map_widget import MapWidget, MODE_GOAL, MODE_POSE
from agv_hmi.ui.error_header import ErrorHeader
from agv_hmi.ui.joystick_widget import JoystickWidget
from agv_hmi.ui.velocity_input import VelocityInputPanel
from agv_hmi.ui.task_editor import TaskEditor
from agv_hmi.ui.i18n import tr
from agv_hmi.ui import nav_i18n  # noqa: F401  (đăng ký chuỗi navp_*)
from agv_hmi.core import stations as ST
import agv_hmi.ui.route_manager as RM

NEAR_WP_M = 0.30     # click gần điểm có sẵn hơn ngưỡng này (m) => chọn điểm thay vì thêm mới

_TAB_QSS = """
QPushButton#NavTab {
    background: transparent; border: none; border-bottom: 2px solid transparent;
    border-radius: 0; padding: 8px 4px; font-weight: 600; color: #8B949E;
}
QPushButton#NavTab:hover   { color: #C9D1D9; }
QPushButton#NavTab:checked { color: #58A6FF; border-bottom: 2px solid #58A6FF; }
"""


def _mono(t):
    w = QLabel(t); w.setObjectName("MonoVal"); return w

def _lbl(t, obj="StatusLabel"):
    w = QLabel(t); w.setObjectName(obj); return w

def _btn(t, obj="", h=32, enabled=True):
    b = QPushButton(t)
    if obj: b.setObjectName(obj)
    b.setFixedHeight(h); b.setEnabled(enabled)
    return b


class NavigationPage(QWidget):
    # ── Signals ──────────────────────────────────────────────────────
    velocity_signal      = pyqtSignal(float, float)          # joystick → /cmd_vel
    pose_estimate_signal = pyqtSignal(float, float, float)   # → /initialpose
    run_mission_signal   = pyqtSignal(list)                  # waypoints → MainWindow
    stop_signal          = pyqtSignal()
    pause_signal         = pyqtSignal()   # FIX: thêm signal pause
    resume_signal        = pyqtSignal()   # FIX: thêm signal resume
    save_route_signal    = pyqtSignal(str, str, list, str)   # name, map_path, wps, route_id
    nav_launch_toggle_signal = pyqtSignal(bool)               # True=start, False=stop
    robot_type_changed   = pyqtSignal(str)                    # "agv" | "forklift"

    def __init__(self, role: str = "operator"):
        super().__init__()
        self._role = role
        self._waypoints: list[dict] = []   # [{label,x,y,tasks:[...]}, ...]
        self._selected_wp_idx  = -1
        self._selected_map_path = ""
        self._editing_route_id = ""

        self._build()

    # ── Build ────────────────────────────────────────────────────────

    def _build(self):
        root = QVBoxLayout(self)
        root.setContentsMargins(0, 0, 0, 0)
        root.setSpacing(0)

        # Error header
        self.error_header = ErrorHeader()
        root.addWidget(self.error_header)

        # Body
        body = QHBoxLayout()
        body.setContentsMargins(0, 0, 0, 0)
        body.setSpacing(0)
        body.addWidget(self._build_map_area(), 1)
        panel = self._build_panel()
        make_groups_collapsible(panel, "nav")
        self._panel = CollapsiblePanel(panel, 392, "right", "nav.panel")
        body.addWidget(self._panel)
        root.addLayout(body, 1)

    def _build_map_area(self):
        container = QWidget()
        container.setMinimumWidth(400)

        self.map_widget = MapWidget()
        self.map_widget.pose_estimate_set.connect(self.pose_estimate_signal)

        if self._role == "engineer":
            self.map_widget.goal_selected.connect(self._on_map_click)

        lay = QVBoxLayout(container)
        lay.setContentsMargins(0, 0, 0, 0)
        lay.addWidget(self.map_widget)

        # Joystick overlay trên MapWidget
        self._joystick = JoystickWidget(self.map_widget)
        self._joystick.velocity_signal.connect(self.velocity_signal)
        self._joystick.show()
        self._joystick.raise_()

        return container

    # ── Panel phải ───────────────────────────────────────────────────

    @staticmethod
    def _tab_page():
        sa = QScrollArea()
        sa.setWidgetResizable(True)
        sa.setFrameShape(QFrame.Shape.NoFrame)
        sa.setHorizontalScrollBarPolicy(Qt.ScrollBarPolicy.ScrollBarAlwaysOff)
        inner = QWidget()
        lay = QVBoxLayout(inner)
        lay.setContentsMargins(12, 10, 12, 10)
        lay.setSpacing(10)
        sa.setWidget(inner)
        return sa, lay

    def _build_panel(self):
        panel = QWidget()
        panel.setObjectName("Panel")
        panel.setFixedWidth(392)
        root = QVBoxLayout(panel)
        root.setContentsMargins(0, 0, 0, 0)
        root.setSpacing(0)

        # Tab bar (nút tự vẽ để hợp theme sáng/tối)
        bar = QWidget()
        bar.setStyleSheet(_TAB_QSS)
        bl = QHBoxLayout(bar)
        bl.setContentsMargins(12, 2, 12, 0)
        bl.setSpacing(4)
        self._tab_btns = []
        self._tab_group = QButtonGroup(self)
        self._tab_group.setExclusive(True)
        for i in range(2):
            b = QPushButton()
            b.setObjectName("NavTab")
            b.setCheckable(True)
            b.setCursor(Qt.CursorShape.PointingHandCursor)
            self._tab_group.addButton(b, i)
            self._tab_btns.append(b)
            bl.addWidget(b, 1)
        root.addWidget(bar)

        self._stack = QStackedWidget()
        route_sa, route_lay = self._tab_page()
        robot_sa, robot_lay = self._tab_page()
        self._stack.addWidget(route_sa)      # Route tab trước => nhóm đầu tiên luôn nằm trên tab hiện
        self._stack.addWidget(robot_sa)
        self._tab_group.idClicked.connect(self._stack.setCurrentIndex)
        self._tab_btns[0].setChecked(True)
        root.addWidget(self._stack, 1)

        self._build_route_tab(route_lay)
        self._build_robot_tab(robot_lay)
        root.addWidget(self._build_mission_box())
        self._retranslate_panel()
        return panel

    def _build_route_tab(self, lay):
        # ── MAP ────────────────────────────────────────────────────
        self._map_box = QGroupBox(tr("navp_map_group"))
        ml = QVBoxLayout(self._map_box)
        self._map_lbl = _lbl(tr("route_map_none"))
        self._map_lbl.setWordWrap(True)
        lb = _btn(tr("route_select_map"), "BtnPrimary", h=30)
        lb.clicked.connect(self._load_map)
        self._select_map_btn = lb
        ml.addWidget(self._map_lbl)
        ml.addWidget(lb)
        lay.addWidget(self._map_box)

        # ── WAYPOINTS ──────────────────────────────────────────────
        self._wp_box = QGroupBox(tr("navp_wp_group"))
        wl = QVBoxLayout(self._wp_box)
        wl.setSpacing(6)

        self._summary_lbl = _lbl("")
        self._summary_lbl.setWordWrap(True)
        wl.addWidget(self._summary_lbl)

        self._wp_hint = _lbl("")
        self._wp_hint.setWordWrap(True)
        wl.addWidget(self._wp_hint)

        self._wp_list = QListWidget()
        self._wp_list.setMinimumHeight(170)
        self._wp_list.setSpacing(2)
        self._wp_list.currentRowChanged.connect(self._on_wp_select)
        wl.addWidget(self._wp_list)

        self._path_chk = QCheckBox()
        self._path_chk.setChecked(True)
        self._path_chk.toggled.connect(self.map_widget.set_route_overlay)
        self.map_widget.set_route_overlay(True)
        wl.addWidget(self._path_chk)

        if self._role == "engineer":
            row = QHBoxLayout()
            self._up_btn = _btn("▲", h=28, enabled=False)
            self._down_btn = _btn("▼", h=28, enabled=False)
            self._del_wp_btn = _btn("🗑", "BtnDanger", h=28, enabled=False)
            self._add_end_btn = _btn(tr("route_wp_add_end"), h=28)
            self._clr_btn = _btn(tr("route_wp_clear"), h=28)
            self._up_btn.clicked.connect(lambda: self._move_wp(-1))
            self._down_btn.clicked.connect(lambda: self._move_wp(+1))
            self._del_wp_btn.clicked.connect(self._del_wp)
            self._add_end_btn.clicked.connect(self._add_end)
            self._clr_btn.clicked.connect(self._clear_wps)
            for b in (self._up_btn, self._down_btn, self._del_wp_btn):
                row.addWidget(b, 1)
            wl.addLayout(row)
            row2 = QHBoxLayout()
            row2.addWidget(self._add_end_btn, 1)
            row2.addWidget(self._clr_btn, 1)
            wl.addLayout(row2)
        lay.addWidget(self._wp_box)

        # ── Chi tiết điểm (Engineer) ───────────────────────────────
        if self._role == "engineer":
            self._task_box = QGroupBox(tr("navp_detail_group"))
            tbl = QVBoxLayout(self._task_box)
            tbl.setSpacing(6)
            self._wp_info_lbl = _lbl(tr("navp_pick_wp"))
            self._wp_info_lbl.setWordWrap(True)
            tbl.addWidget(self._wp_info_lbl)

            self._name_title = _lbl(tr("navp_name"))
            self._name_edit = QLineEdit()
            self._name_edit.setPlaceholderText(tr("navp_name_ph"))
            self._name_edit.setMaxLength(40)
            self._name_edit.textEdited.connect(self._on_name_edited)
            tbl.addWidget(self._name_title)
            tbl.addWidget(self._name_edit)

            self._st_title = _lbl(tr("navp_station"))
            st_row = QHBoxLayout()
            self._station_combo = QComboBox()
            self._station_apply_btn = _btn(tr("navp_station_apply"), "BtnPrimary", h=28)
            self._station_apply_btn.clicked.connect(self._apply_station)
            st_row.addWidget(self._station_combo, 1)
            st_row.addWidget(self._station_apply_btn)
            tbl.addWidget(self._st_title)
            tbl.addLayout(st_row)

            self._task_editor = TaskEditor()
            self._task_editor.tasks_changed.connect(self._on_tasks_changed)
            tbl.addWidget(self._task_editor)
            self._task_box.setVisible(False)
            lay.addWidget(self._task_box)

            # Lưu lộ trình
            save_box = QGroupBox("LƯU LỘ TRÌNH")
            sl = QVBoxLayout(save_box)
            sl.setSpacing(6)
            sl.addWidget(QLabel(tr("route_name")))
            self._route_name = QLineEdit()
            self._route_name.setPlaceholderText(tr("route_name_ph"))
            self._save_route_btn = _btn(tr("route_save"), "BtnSuccess", h=32)
            self._save_route_btn.clicked.connect(self._save_route)
            sl.addWidget(self._route_name)
            sl.addWidget(self._save_route_btn)
            lay.addWidget(save_box)

        lay.addStretch()
        self._update_summary()

    def _build_robot_tab(self, lay):
        # ── Robot type: decides which task types the waypoints offer ──
        self._rt_box = QGroupBox(tr("rt_label"))
        rt_lay = QVBoxLayout(self._rt_box)
        self._rt_combo = QComboBox()
        self._rt_combo.addItem(tr("rt_agv"), "agv")
        self._rt_combo.addItem(tr("rt_forklift"), "forklift")
        self._rt_combo.currentIndexChanged.connect(self._on_robot_type_changed)
        rt_lay.addWidget(self._rt_combo)
        lay.addWidget(self._rt_box)

        # ── NAV launch control ───────────────────────────────────
        nav_box = QGroupBox("NAV2")
        nav_lay = QVBoxLayout(nav_box)
        self._nav_toggle_btn = _btn("▶ Bật NAV", "BtnSuccess", h=34)
        self._nav_toggle_btn.setCheckable(True)
        self._nav_toggle_btn.toggled.connect(self._on_nav_toggle)
        self._nav_launch_lbl = _lbl("navigation.launch.py chưa chạy")
        self._nav_launch_lbl.setWordWrap(True)
        nav_lay.addWidget(self._nav_toggle_btn)
        nav_lay.addWidget(self._nav_launch_lbl)
        lay.addWidget(nav_box)

        # ── Pose ──────────────────────────────────────────────────
        pose_box = QGroupBox(tr("pose_robot"))
        pl = QVBoxLayout(pose_box)
        self._x_lbl   = _mono("X:    0.000 m")
        self._y_lbl   = _mono("Y:    0.000 m")
        self._yaw_lbl = _mono("Yaw:  0.0 °")
        for l in (self._x_lbl, self._y_lbl, self._yaw_lbl):
            pl.addWidget(l)
        lay.addWidget(pose_box)

        # ── Velocity input ─────────────────────────────────────────
        self._vel_panel = VelocityInputPanel()
        self._vel_panel.max_velocity_changed.connect(
            lambda l, a: self._joystick.set_max_velocity(l, a))
        lay.addWidget(self._vel_panel)

        # ── Pose Estimate ──────────────────────────────────────────
        pe_box = QGroupBox(tr("nav_pose_estimate"))
        pel = QVBoxLayout(pe_box)
        hint = _lbl(tr("nav_pose_hint"))
        hint.setWordWrap(True)
        self._pose_btn = _btn(tr("nav_pose_enable"), h=30)
        self._pose_btn.setCheckable(True)
        self._pose_btn.toggled.connect(self._toggle_pose_mode)
        pel.addWidget(hint)
        pel.addWidget(self._pose_btn)
        lay.addWidget(pe_box)
        lay.addStretch()

    def _build_mission_box(self):
        """Điều khiển mission — ghim ở cuối panel, thấy được ở mọi tab."""
        ctrl_box = QGroupBox(tr("nav_title"))
        cl = QVBoxLayout(ctrl_box)
        cl.setSpacing(6)

        btn_row1 = QHBoxLayout()
        self._start_btn = _btn(tr("nav_start"), "BtnSuccess", h=36, enabled=False)
        self._stop_btn  = _btn(tr("nav_stop"),  "BtnDanger",  h=36)
        self._start_btn.clicked.connect(self._on_start)
        self._stop_btn.clicked.connect(self.stop_signal)
        btn_row1.addWidget(self._start_btn)
        btn_row1.addWidget(self._stop_btn)

        btn_row2 = QHBoxLayout()
        self._pause_btn  = _btn(tr("nav_pause"),  "BtnPrimary", h=32, enabled=False)
        self._resume_btn = _btn(tr("nav_resume"), "BtnPrimary", h=32, enabled=False)
        self._pause_btn.clicked.connect(self._on_pause)
        self._resume_btn.clicked.connect(self._on_resume)
        btn_row2.addWidget(self._pause_btn)
        btn_row2.addWidget(self._resume_btn)

        self._status_lbl = _lbl(tr("nav_waiting"))
        self._status_lbl.setWordWrap(True)

        cl.addLayout(btn_row1)
        cl.addLayout(btn_row2)
        cl.addWidget(self._status_lbl)
        wrap = QWidget()
        wl = QVBoxLayout(wrap)
        wl.setContentsMargins(12, 4, 12, 10)
        wl.addWidget(ctrl_box)
        return wrap

    def _retranslate_panel(self):
        self._tab_btns[0].setText(tr("navp_tab_route"))
        self._tab_btns[1].setText(tr("navp_tab_robot"))
        self._map_box.setTitle(tr("navp_map_group"))
        self._wp_box.setTitle(tr("navp_wp_group"))
        self._path_chk.setText(tr("navp_show_path"))
        self._wp_hint.setText(tr("navp_hint_engineer") if self._role == "engineer"
                              else tr("navp_hint_operator"))
        if self._role == "engineer":
            self._task_box.setTitle(tr("navp_detail_group"))
            self._name_title.setText(tr("navp_name"))
            self._name_edit.setPlaceholderText(tr("navp_name_ph"))
            self._st_title.setText(tr("navp_station"))
            self._station_apply_btn.setText(tr("navp_station_apply"))
            self._up_btn.setToolTip(tr("navp_up"))
            self._down_btn.setToolTip(tr("navp_down"))
            self._del_wp_btn.setToolTip(tr("navp_del"))
            if not (0 <= self._selected_wp_idx < len(self._waypoints)):
                self._wp_info_lbl.setText(tr("navp_pick_wp"))
        self._update_summary()

    def _on_nav_toggle(self, checked: bool):
        self.nav_launch_toggle_signal.emit(checked)

    def set_nav_launch_running(self, running: bool, text: str = ""):
        self._nav_toggle_btn.blockSignals(True)
        self._nav_toggle_btn.setChecked(running)
        self._nav_toggle_btn.setText("⬛ Tắt NAV" if running else "▶ Bật NAV")
        self._nav_toggle_btn.setObjectName("BtnDanger" if running else "BtnSuccess")
        self._nav_toggle_btn.style().unpolish(self._nav_toggle_btn)
        self._nav_toggle_btn.style().polish(self._nav_toggle_btn)
        self._nav_toggle_btn.blockSignals(False)
        self._nav_launch_lbl.setText(
            text or ("navigation.launch.py đang chạy" if running
                     else "navigation.launch.py chưa chạy"))

    # ── Joystick overlay ─────────────────────────────────────────────

    def resizeEvent(self, ev):
        super().resizeEvent(ev)
        self._reposition_joystick()

    def showEvent(self, ev):
        super().showEvent(ev)
        self._reposition_joystick()

    def _reposition_joystick(self):
        if hasattr(self, '_joystick') and self._joystick.parent():
            ph = self.map_widget.height()
            self._joystick.move(16, max(16, ph - self._joystick.height() - 16))
            self._joystick.raise_()
            self._joystick.show()

    # ── Public API ───────────────────────────────────────────────────

    def update_pose(self, x: float, y: float, yaw: float):
        self._x_lbl.setText(f"X:    {x:.3f} m")
        self._y_lbl.setText(f"Y:    {y:.3f} m")
        self._yaw_lbl.setText(f"Yaw:  {math.degrees(yaw):.1f} °")

    def update_pose_on_map(self, x: float, y: float, yaw: float):
        self.map_widget.update_pose(x, y, yaw)

    def update_map(self, msg):
        if not self._selected_map_path:
            self.map_widget.update_map(msg)

    def update_scan(self, world_pts):
        self.map_widget.update_scan(world_pts)

    def set_status(self, text: str):
        self._status_lbl.setText(text)

    def set_start_enabled(self, v: bool):
        self._start_btn.setEnabled(v)

    def set_mission_running(self, running: bool):
        self._start_btn.setEnabled(not running and bool(self._waypoints))
        self._pause_btn.setEnabled(running)
        self._resume_btn.setEnabled(False)

    def set_mission_paused(self, paused: bool):
        self._pause_btn.setEnabled(not paused)
        self._resume_btn.setEnabled(paused)

    def _normalize_map_path(self, path: str) -> str:
        path = os.path.expanduser(str(path or "").strip())
        if not path:
            return ""
        if os.path.exists(path):
            return path
        root, ext = os.path.splitext(path)
        if ext.lower() == ".pgm" and os.path.exists(root + ".yaml"):
            return root + ".yaml"
        if not ext and os.path.exists(path + ".yaml"):
            return path + ".yaml"
        return path

    def _has_valid_map(self) -> bool:
        return bool(self._selected_map_path and os.path.exists(self._selected_map_path))

    def load_map_path(self, path: str) -> bool:
        mp = self._normalize_map_path(path)
        if not mp or not os.path.exists(mp):
            self._selected_map_path = ""
            self._map_lbl.setText(tr("route_map_none"))
            self.set_status(f"Map không tồn tại: {path}")
            return False
        try:
            self.map_widget.load_map_file(mp)
        except Exception as e:
            self.set_status(f"Không load được map: {e}")
            return False
        self._selected_map_path = mp
        self._map_lbl.setText(os.path.basename(mp))
        return True

    # ── Robot type (AGV / fork lift) ─────────────────────────────────

    def robot_type(self) -> str:
        return str(self._rt_combo.currentData() or "agv")

    def set_robot_type(self, robot_type: str):
        i = self._rt_combo.findData(robot_type if robot_type in ("agv", "forklift") else "agv")
        self._rt_combo.setCurrentIndex(max(0, i))

    def _on_robot_type_changed(self, _idx: int):
        rt = self.robot_type()
        if hasattr(self, "_task_editor"):
            self._task_editor.set_robot_type(rt)
        self.robot_type_changed.emit(rt)

    def retranslate_robot_type(self):
        self._rt_box.setTitle(tr("rt_label"))
        self._rt_combo.setItemText(0, tr("rt_agv"))
        self._rt_combo.setItemText(1, tr("rt_forklift"))

    def load_route_readonly(self, route: dict):
        """Operator: load lộ trình để xem + chạy."""
        self.set_robot_type(str(route.get("robot_type", "agv")))
        self._editing_route_id = ""
        self._waypoints = copy.deepcopy(route.get("waypoints", []))
        map_ok = self.load_map_path(route.get("map_path", ""))
        self._refresh_wp_list()
        self._start_btn.setEnabled(bool(self._waypoints) and map_ok)

    def load_route_for_edit(self, route: dict):
        """Engineer: load route vào Navigation để chỉnh sửa và lưu đè."""
        self.set_robot_type(str(route.get("robot_type", "agv")))
        self._editing_route_id = str(route.get("id", ""))
        self._waypoints = copy.deepcopy(route.get("waypoints", []))
        map_ok = self.load_map_path(route.get("map_path", ""))
        self._refresh_wp_list()
        if hasattr(self, "_route_name"):
            self._route_name.setText(str(route.get("name", "")))
        self._start_btn.setEnabled(bool(self._waypoints) and map_ok)
        self.set_status(f"Đang chỉnh sửa lộ trình: {route.get('name', '-')}")

    # ── Waypoint logic ───────────────────────────────────────────────

    @staticmethod
    def _is_end(wp: dict) -> bool:
        return wp.get("label") == "E"

    def _wp_title(self, wp: dict) -> str:
        """Tên hiển thị: name nếu có, ngược lại 'Điểm n' / 'Điểm kết thúc'."""
        name = str(wp.get("name", "") or "").strip()
        if name:
            return name
        if self._is_end(wp):
            return tr("navp_end_name")
        return tr("navp_default_name", wp.get("label", "?"))

    def _prev_distance(self, idx: int):
        """Khoảng cách thẳng từ điểm trước (bỏ qua E); None nếu là điểm đầu / điểm E."""
        wp = self._waypoints[idx]
        if self._is_end(wp) or idx == 0:
            return None
        prev = self._waypoints[idx - 1]
        return math.hypot(wp["x"] - prev["x"], wp["y"] - prev["y"])

    def _route_length(self) -> float:
        pts = [w for w in self._waypoints if not self._is_end(w)]
        return sum(math.hypot(b["x"] - a["x"], b["y"] - a["y"]) for a, b in zip(pts, pts[1:]))

    def _update_summary(self):
        n = sum(1 for w in self._waypoints if not self._is_end(w))
        if n == 0:
            self._summary_lbl.setText(tr("navp_summary_empty"))
        else:
            self._summary_lbl.setText(tr("navp_summary", n, self._route_length()))

    def _wp_at(self, wx: float, wy: float) -> int:
        """Chỉ số waypoint gần (wx,wy) trong NEAR_WP_M, -1 nếu không có."""
        best, best_d = -1, NEAR_WP_M
        for i, w in enumerate(self._waypoints):
            d = math.hypot(w["x"] - wx, w["y"] - wy)
            if d < best_d:
                best, best_d = i, d
        return best

    def _on_map_click(self, wx: float, wy: float):
        """Engineer: click trái map → chọn điểm có sẵn, hoặc thêm waypoint mới."""
        hit = self._wp_at(wx, wy)
        if hit >= 0:
            self._wp_list.setCurrentRow(hit)
            return
        if any(self._is_end(w) for w in self._waypoints):
            self._wp_hint.setText(tr("navp_end_exists"))
            return
        self._wp_hint.setText(tr("navp_hint_engineer"))
        idx = len(self._waypoints)
        wp = {
            "label": str(idx + 1),
            "name": "",
            "x": wx, "y": wy,
            "tasks": []
        }
        self._waypoints.append(wp)
        self._refresh_wp_list()
        self._wp_list.setCurrentRow(idx)
        self._start_btn.setEnabled(True)

    def _add_end(self):
        if not self._waypoints or any(self._is_end(w) for w in self._waypoints):
            return
        last = self._waypoints[-1]
        self._waypoints.append({
            "label": "E", "name": "", "x": last["x"], "y": last["y"], "tasks": []})
        self._refresh_wp_list()

    def _del_wp(self):
        row = self._wp_list.currentRow()
        if 0 <= row < len(self._waypoints):
            self._waypoints.pop(row)
            self._relabel()
            self._refresh_wp_list()
            self._task_box.setVisible(False)
            self._start_btn.setEnabled(bool(self._waypoints))

    def _move_wp(self, delta: int):
        """Đổi thứ tự điểm (▲/▼). Điểm kết thúc E luôn nằm cuối."""
        row = self._wp_list.currentRow()
        new = row + delta
        n = len(self._waypoints)
        if not (0 <= row < n and 0 <= new < n):
            return
        if self._is_end(self._waypoints[row]) or self._is_end(self._waypoints[new]):
            return
        self._waypoints[row], self._waypoints[new] = self._waypoints[new], self._waypoints[row]
        self._relabel()
        self._refresh_wp_list(keep=new)

    def _clear_wps(self):
        self._waypoints.clear()
        self._selected_wp_idx = -1
        self.map_widget.clear_waypoints()
        self._wp_list.blockSignals(True)
        self._wp_list.clear()
        self._wp_list.blockSignals(False)
        self._start_btn.setEnabled(False)
        self._update_summary()
        self._update_wp_buttons(-1)
        if self._role == "engineer":
            self._task_box.setVisible(False)
            self._task_editor.clear()

    def _relabel(self):
        """Re-index labels 1,2,3,... sau khi xoá / đổi thứ tự (E giữ nguyên)."""
        n = 1
        for wp in self._waypoints:
            if wp["label"] != "E":
                wp["label"] = str(n)
                n += 1

    def _update_wp_buttons(self, row: int):
        if self._role != "engineer":
            return
        ok = 0 <= row < len(self._waypoints)
        self._del_wp_btn.setEnabled(ok)
        movable = ok and not self._is_end(self._waypoints[row])
        self._up_btn.setEnabled(movable and row > 0)
        self._down_btn.setEnabled(
            movable and row + 1 < len(self._waypoints)
            and not self._is_end(self._waypoints[row + 1]))

    def _on_wp_select(self, row: int):
        self._selected_wp_idx = row
        ok = 0 <= row < len(self._waypoints)
        self.map_widget.set_selected_waypoint(row if ok else -1)
        self._update_wp_buttons(row)
        if self._role == "engineer" and ok:
            wp = self._waypoints[row]
            self._wp_info_lbl.setText(
                f"[{wp['label']}]  ({wp['x']:.2f}, {wp['y']:.2f}) m")
            self._name_edit.blockSignals(True)
            self._name_edit.setText(str(wp.get("name", "") or ""))
            self._name_edit.blockSignals(False)
            self._reload_stations()
            self._task_editor.load_tasks(wp.get("tasks", []))
            self._task_box.setVisible(True)

    def _on_tasks_changed(self, tasks: list[dict]):
        """TaskEditor emit → lưu vào waypoint đang chọn."""
        i = self._selected_wp_idx
        if 0 <= i < len(self._waypoints):
            self._waypoints[i]["tasks"] = tasks
            # làm mới danh sách sau khi signal hiện tại kết thúc (tránh sửa list giữa lúc đổi dòng)
            QTimer.singleShot(0, lambda i=i: self._refresh_wp_list(keep=i)
                              if i == self._selected_wp_idx and i < len(self._waypoints) else None)

    # ── Tên điểm / Station ──────────────────────────────────────────

    def _on_name_edited(self, text: str):
        i = self._selected_wp_idx
        if 0 <= i < len(self._waypoints):
            wp = self._waypoints[i]
            wp["name"] = text.strip()
            wp.pop("station_id", None)           # sửa tay => không còn gắn station
            self._refresh_wp_list(keep=i)

    def _station_matches_map(self, st: dict) -> bool:
        smap = os.path.splitext(os.path.basename(str(st.get("map", "") or "")))[0]
        cur = os.path.splitext(os.path.basename(self._selected_map_path or ""))[0]
        return not smap or not cur or smap == cur

    def _reload_stations(self):
        self._station_combo.clear()
        items = [s for s in ST.load() if self._station_matches_map(s)]
        if not items:
            self._station_combo.addItem(tr("navp_station_empty"), None)
            self._station_apply_btn.setEnabled(False)
            return
        self._station_combo.addItem(tr("navp_station_none"), None)
        for s in items:
            kind = s.get("kind", "normal")
            icon = {"charge": "⚡ ", "home": "🏠 "}.get(kind, "")
            self._station_combo.addItem(f"{icon}{s.get('name', 'Station')}", s)
        self._station_apply_btn.setEnabled(True)

    def _apply_station(self):
        st = self._station_combo.currentData()
        i = self._selected_wp_idx
        if not st or not (0 <= i < len(self._waypoints)):
            return
        wp = self._waypoints[i]
        wp["name"] = str(st.get("name", "") or "")
        wp["station_id"] = st.get("id", "")
        wp["x"], wp["y"] = float(st["x"]), float(st["y"])
        self._name_edit.blockSignals(True)
        self._name_edit.setText(wp["name"])
        self._name_edit.blockSignals(False)
        self._wp_info_lbl.setText(f"[{wp['label']}]  ({wp['x']:.2f}, {wp['y']:.2f}) m")
        self._refresh_wp_list(keep=i)
        self._wp_hint.setText(tr("navp_station_applied", wp["name"]))

    # ── Danh sách / map ─────────────────────────────────────────────

    def _refresh_wp_list(self, keep=None):
        """Vẽ lại danh sách + map. keep=None: bỏ chọn; keep=i: giữ chọn dòng i (không bắn lại signal)."""
        self._wp_list.blockSignals(True)
        self._wp_list.clear()
        pts = []
        for i, wp in enumerate(self._waypoints):
            n_tasks = len(wp.get("tasks", []))
            lines = [f"[{wp['label']}]  {self._wp_title(wp)}"]
            sub = f"({wp['x']:.2f}, {wp['y']:.2f})"
            d = self._prev_distance(i)
            if d is not None:
                sub += "  ·  " + tr("navp_seg", d)
            if n_tasks:
                sub += "  ·  " + tr("navp_tasks", n_tasks)
            lines.append("      " + sub)
            self._wp_list.addItem("\n".join(lines))
            pts.append((wp["x"], wp["y"], wp["label"], str(wp.get("name", "") or "")))
        if keep is not None and 0 <= keep < len(self._waypoints):
            self._wp_list.setCurrentRow(keep)
            self._selected_wp_idx = keep
        else:
            self._wp_list.setCurrentRow(-1)
            self._selected_wp_idx = -1
            if self._role == "engineer":
                self._task_box.setVisible(False)
        self._wp_list.blockSignals(False)
        self.map_widget.set_waypoints(pts)
        sel = self._selected_wp_idx
        self.map_widget.set_selected_waypoint(sel if 0 <= sel < len(pts) else -1)
        self._update_wp_buttons(sel)
        self._update_summary()

    def highlight_waypoint(self, idx: int):
        """API công khai: tô sáng một waypoint trên map (ví dụ điểm đang chạy của mission)."""
        self.map_widget.set_selected_waypoint(idx)

    # ── Map / Pose ───────────────────────────────────────────────────

    def _load_map(self):
        path, _ = QFileDialog.getOpenFileName(
            self, tr("route_select_map"),
            os.path.expanduser("~/maps"), "Map (*.yaml)")
        if not path:
            return
        self.load_map_path(path)

    def _toggle_pose_mode(self, checked: bool):
        if checked:
            self.map_widget.set_mode(MODE_POSE)
            self._pose_btn.setText(tr("nav_pose_active"))
        else:
            self.map_widget.set_mode(MODE_GOAL)
            self.map_widget.clear_pose_estimate()
            self._pose_btn.setText(tr("nav_pose_enable"))

    # ── Route save ───────────────────────────────────────────────────

    def _save_route(self):
        name = self._route_name.text().strip()
        if not name:
            QMessageBox.warning(self, "Lỗi", "Vui lòng nhập tên lộ trình.")
            return
        if not self._waypoints:
            QMessageBox.warning(self, "Lỗi", "Chưa có waypoint nào.")
            return
        mp = self._normalize_map_path(self._selected_map_path)
        if not mp or not os.path.exists(mp):
            QMessageBox.warning(self, "Lỗi", "Route phải có map .yaml hợp lệ trước khi lưu.")
            return
        self._selected_map_path = mp
        self.save_route_signal.emit(
            name, self._selected_map_path,
            copy.deepcopy(self._waypoints), self._editing_route_id)
        self._route_name.clear()
        self._editing_route_id = ""

    # ── Mission buttons ──────────────────────────────────────────────

    def _on_start(self):
        if not self._waypoints:
            return
        if not self._has_valid_map():
            QMessageBox.warning(self, "Lỗi", "Chưa có map hợp lệ, không thể chạy mission.")
            return
        self.run_mission_signal.emit(copy.deepcopy(self._waypoints))

    def _on_pause(self):
        """FIX: emit signal lên MainWindow để thực sự pause mission."""
        self._pause_btn.setEnabled(False)
        self._resume_btn.setEnabled(True)
        self.pause_signal.emit()

    def _on_resume(self):
        """FIX: emit signal lên MainWindow để thực sự resume mission."""
        self._pause_btn.setEnabled(True)
        self._resume_btn.setEnabled(False)
        self.resume_signal.emit()

    def retranslate(self):
        self._retranslate_panel()
        self.retranslate_robot_type()
        self.error_header.retranslate()
        self._vel_panel.retranslate()
        self._pose_btn.setText(tr("nav_pose_enable"))
        self._nav_toggle_btn.setText(
            "⬛ Tắt NAV" if self._nav_toggle_btn.isChecked() else "▶ Bật NAV")
        self._start_btn.setText(tr("nav_start"))
        self._stop_btn.setText(tr("nav_stop"))
        self._pause_btn.setText(tr("nav_pause"))
        self._resume_btn.setText(tr("nav_resume"))