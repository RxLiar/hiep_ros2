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
import time

from PyQt6.QtWidgets import (
    QWidget, QVBoxLayout, QHBoxLayout, QSplitter, QSpinBox,
    QGroupBox, QLabel, QPushButton, QScrollArea,
    QListWidget, QListWidgetItem, QLineEdit,
    QFileDialog, QMessageBox, QFrame, QComboBox, QDoubleSpinBox,
    QStackedWidget, QButtonGroup, QCheckBox
)
from PyQt6.QtCore import Qt, pyqtSignal, QTimer

from agv_hmi.ui.collapsible import CollapsiblePanel, PanelFit, make_groups_collapsible
from agv_hmi.ui.map_widget import MapWidget, MODE_GOAL, MODE_POSE, off_live
from agv_hmi.ui.error_header import ErrorHeader
from agv_hmi.ui.joystick_widget import JoystickWidget
from agv_hmi.ui.velocity_input import VelocityInputPanel
from agv_hmi.ui.task_editor import TaskEditor
from agv_hmi.ui.i18n import tr
from agv_hmi.ui import nav_i18n  # noqa: F401  (đăng ký chuỗi navp_*)
from agv_hmi.core import stations as ST
from agv_hmi.core import order_builder as OB
from agv_hmi.core import prefs
from agv_hmi.core import waypoint_model as WM
from agv_hmi.ui import route_style as RS
from agv_hmi.ui import exec_i18n  # noqa: F401  (đăng ký chuỗi bn_*/aut_*)
import agv_hmi.ui.route_manager as RM
from agv_hmi.core import acs_graph as AG
from agv_hmi.ui.acs_route_panel import AcsRoutePanel
from agv_hmi.ui.v5.fit import fit, fold
from agv_hmi.ui.i18n import T  # 4.26: chuỗi tiếng Việt -> bản dịch theo câu gốc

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
    standalone_sync_signal = pyqtSignal(str)   # JSON chương trình tự chủ ("" = xoá) -> executive
    standalone_ctl_signal = pyqtSignal(str)    # JSON {"cmd": start|stop}
    pause_signal         = pyqtSignal()   # FIX: thêm signal pause
    resume_signal        = pyqtSignal()   # FIX: thêm signal resume
    save_route_signal    = pyqtSignal(str, str, list, str)   # name, map_path, wps, route_id
    dock_teach_signal    = pyqtSignal(str)                   # 4.23: JSON lệnh "teach" -> /agv/dock/command
    leave_rack           = pyqtSignal(dict)                  # 5.5.1: hồ sơ điểm nhận hàng mà xe đang nằm trong giá
    dock_needed          = pyqtSignal()                      # 5.5: màn hình cài đặt nhận hàng cần chương trình vào giá
    nav_launch_toggle_signal = pyqtSignal(bool)               # True=start, False=stop
    robot_type_changed   = pyqtSignal(str)                    # "agv" | "forklift"
    share_saved          = pyqtSignal(str, str, list, str)    # 5.5.4: lưu rồi gửi lên ACS
    acs_propose_signal   = pyqtSignal(dict)                   # 4.19: đề xuất route -> MainWindow -> cầu MQTT -> ACS

    def __init__(self, role: str = "operator"):
        super().__init__()
        self._role = role
        self._waypoints: list[dict] = []   # [{label,x,y,tasks:[...]}, ...]
        self._selected_wp_idx  = -1
        self._selected_map_path = ""
        self._editing_route_id = ""
        self._click_mode = "add"           # 4.15: "add" (thêm / đi lại nút) | "select"
        self._new_type = WM.DEFAULT_TYPE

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
        self._body_w = QWidget(); body = QHBoxLayout(self._body_w)              # 5.5: ẩn cả khối khi mở màn hình cài đặt nhận hàng
        body.setContentsMargins(0, 0, 0, 0)
        body.setSpacing(0)
        body.addWidget(self._build_map_area(), 1)
        panel = self._build_panel()
        make_groups_collapsible(panel, "nav")
        self._panel = CollapsiblePanel(panel, 392, "right", "nav.panel")
        self._panel.DRAG_MIN = 340; self._panel_fit = PanelFit(self, self._panel, right_min=340)      # 5.4.2
        body.addWidget(self._panel)
        root.addWidget(self._body_w, 1)
        self.station = None                                                     # 5.5: StationPage, dựng khi mở lần đầu
        self.profile_fn = lambda: None                                          # MainWindow gắn: cấu hình xe đang dùng
        self.dock_problem_fn = lambda: ""
        self._pose_now = None; self._mission_on = False
        fit(self._panel); fold(self._wp_hint); fold(self._aut_hint)             # 5.0
        self._rt_box.hide(); self._vel_panel.hide()                             # loại xe, tốc độ: Cài đặt -> Điều khiển & di chuyển

    def _build_map_area(self):
        container = QWidget()
        container.setMinimumWidth(300)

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

        if self._role == "engineer":
            mrow = QHBoxLayout()
            self._mode_btns = {}
            grp = QButtonGroup(self)
            grp.setExclusive(True)
            for key in ("add", "select"):
                b = QPushButton()
                b.setCheckable(True)
                b.setFixedHeight(28)
                grp.addButton(b)
                b.clicked.connect(lambda _=False, k=key: self._set_click_mode(k))
                self._mode_btns[key] = b
                mrow.addWidget(b, 1)
            self._mode_group = grp
            self._mode_btns["add"].setChecked(True)
            wl.addLayout(mrow)
            trow = QVBoxLayout(); trow.setSpacing(2)            # 5.4.2: nhãn nằm trên, tên loại điểm không bị cụt
            self._newtype_title = _lbl(tr("navp_type_new"))
            self._newtype_combo = QComboBox()
            self._newtype_combo.currentIndexChanged.connect(self._on_newtype_changed)
            trow.addWidget(self._newtype_title)
            trow.addWidget(self._newtype_combo)
            wl.addLayout(trow)
            self._fill_type_combo(self._newtype_combo, with_end=False)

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
        self._legend = RS.make_legend(tr, columns=2)
        wl.addWidget(self._legend)

        if self._role == "engineer":
            row = QHBoxLayout()
            self._revisit_btn = _btn(tr("navp_revisit_btn"), h=28, enabled=False)
            self._revisit_btn.clicked.connect(self._revisit_selected)
            wl.addWidget(self._revisit_btn)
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

            self._type_title = _lbl(tr("navp_type"))
            self._type_combo = QComboBox()
            self._fill_type_combo(self._type_combo, with_end=True)
            self._type_combo.activated.connect(self._on_type_activated)
            self._visits_lbl = _lbl("")
            self._visits_lbl.setWordWrap(True)
            self._junction_note = _lbl(tr("navp_junction_note"))
            self._junction_note.setWordWrap(True)
            tbl.addWidget(self._type_title)
            tbl.addWidget(self._type_combo)
            tbl.addWidget(self._visits_lbl)
            tbl.addWidget(self._junction_note)

            # 4.23: hướng robot tại điểm + dừng/đi qua
            self._hd_title = _lbl(tr("navp_heading"))
            hd_row = QHBoxLayout()
            self._hd_mode = QComboBox()
            self._hd_mode.addItem(tr("navp_heading_auto"), "auto")
            self._hd_mode.addItem(tr("navp_heading_fixed"), "fixed")
            self._hd_mode.activated.connect(self._on_heading_changed)
            self._hd_spin = QDoubleSpinBox()
            self._hd_spin.setRange(-180.0, 180.0)
            self._hd_spin.setSingleStep(5.0)
            self._hd_spin.setDecimals(1)
            self._hd_spin.setSuffix(" °")
            self._hd_spin.setWrapping(True)
            self._hd_spin.valueChanged.connect(self._on_heading_changed)
            self._hd_robot_btn = _btn(tr("navp_heading_robot"), "", h=28)
            self._hd_robot_btn.clicked.connect(self._heading_from_robot)
            hd_row.addWidget(self._hd_spin, 1)
            hd_row.addWidget(self._hd_robot_btn)
            self._hd_note = _lbl(tr("navp_heading_note"))
            self._hd_note.setWordWrap(True)
            self._hd_note.setObjectName("HintLabel")
            self._stop_title = _lbl(tr("navp_stop"))
            self._stop_combo = QComboBox()
            self._stop_combo.addItem(tr("navp_stop_auto"), None)
            self._stop_combo.addItem(tr("navp_stop_yes"), True)
            self._stop_combo.addItem(tr("navp_stop_no"), False)
            self._stop_combo.activated.connect(self._on_stop_changed)
            tbl.addWidget(self._hd_title)
            tbl.addWidget(self._hd_mode)
            tbl.addLayout(hd_row)
            tbl.addWidget(self._hd_note)
            tbl.addWidget(self._stop_title)
            tbl.addWidget(self._stop_combo)

            self._st_title = _lbl(tr("navp_station"))
            st_row = QHBoxLayout()
            self._station_combo = QComboBox()
            # item dài (vd. thông báo "chưa có station…") không được kéo rộng panel 392px
            self._station_combo.setSizeAdjustPolicy(
                QComboBox.SizeAdjustPolicy.AdjustToMinimumContentsLengthWithIcon)
            self._station_combo.setMinimumContentsLength(10)
            self._station_apply_btn = _btn(tr("navp_station_apply"), "BtnPrimary", h=28)
            self._station_apply_btn.clicked.connect(self._apply_station)
            st_row.addWidget(self._station_combo, 1)
            st_row.addWidget(self._station_apply_btn)
            tbl.addWidget(self._st_title)
            tbl.addLayout(st_row)

            self._task_editor = TaskEditor()
            self._task_editor.tasks_changed.connect(self._on_tasks_changed)
            self._task_editor.dock_teach_requested.connect(self._request_dock_teach)     # 4.23
            self._stn_btn = _btn(T("Cài đặt nhận hàng"), "BtnPrimary", h=36)                # 5.5
            self._stn_btn.clicked.connect(lambda: self.open_station())
            self._stn_lbl = _lbl(""); self._stn_lbl.setWordWrap(True)
            tbl.addWidget(self._stn_btn); tbl.addWidget(self._stn_lbl)
            tbl.addWidget(self._task_editor)
            self._task_box.setVisible(False)
            lay.addWidget(self._task_box)

            # Lưu lộ trình
            save_box = QGroupBox(T("LƯU LỘ TRÌNH"))
            sl = QVBoxLayout(save_box)
            sl.setSpacing(6)
            sl.addWidget(QLabel(tr("route_name")))
            self._route_name = QLineEdit()
            self._route_name.setPlaceholderText(tr("route_name_ph"))
            self._save_route_btn = _btn(tr("route_save"), "BtnSuccess", h=32)
            self._save_route_btn.clicked.connect(self._save_route)
            sl.addWidget(self._route_name)
            sl.addWidget(self._save_route_btn)
            self._share_btn = _btn(T("Lưu và gửi lên ACS"), "BtnPrimary", h=32)                # 5.5.4
            self._share_btn.clicked.connect(lambda: self._save_route(self.share_saved)); sl.addWidget(self._share_btn)
            self._share_btn.setVisible(self._role == "engineer")
            lay.addWidget(save_box)

        # 4.19: đồ thị chung ACS (xem cho mọi vai trò; đề xuất + bắt điểm cho Kỹ sư)
        self._acs_panel = AcsRoutePanel(self._role, self)
        self._acs_panel.propose_clicked.connect(self._acs_propose)
        self._acs_panel.overlay_changed.connect(lambda _on: self._acs_apply_overlay())
        lay.addWidget(self._acs_panel)

        lay.addStretch()
        self._update_summary()

    # ── 4.19: đồ thị chung ACS ───────────────────────────────────────
    def _acs_refresh_map(self):
        if not hasattr(self, "_acs_panel"):
            return
        self._acs_panel.set_map(AG.map_id_for_yaml(self._selected_map_path))
        self._acs_apply_overlay()

    def _acs_apply_overlay(self):
        g = self._acs_panel.graph if self._acs_panel.overlay_on() else {"nodes": [], "edges": []}
        self.map_widget.set_acs_overlay(g["nodes"], g["edges"])

    def on_acs_graph(self, summary: dict):
        """Cầu MQTT báo đồ thị ACS mới (đã lưu cache)."""
        if hasattr(self, "_acs_panel"):
            self._acs_panel.on_graph_summary(summary)
            self._acs_apply_overlay()

    def on_acs_ack(self, ack: dict):
        """Kết quả ACS: gắn mã nút ACS cho các điểm (lưu lộ trình để giữ lại)."""
        if not hasattr(self, "_acs_panel"):
            return
        self._acs_panel.on_ack(ack)
        if AG.apply_ack_mapping(self._waypoints, ack):
            self._refresh_wp_list(keep=self._selected_wp_idx if self._selected_wp_idx >= 0 else None)

    def _acs_propose(self):
        stations = [st for st in ST.load() if self._station_matches_map(st)]
        name = self._route_name.text().strip() if hasattr(self, "_route_name") else ""
        try:
            prop = AG.build_proposal(self._acs_panel.map_id, self._waypoints, route_name=name,
                                     route_id=self._editing_route_id, stations=stations,
                                     base_version=self._acs_panel.graph.get("version", 0))
        except ValueError as exc:
            self._acs_panel.show_error(str(exc))
            return
        self.acs_propose_signal.emit(prop)
        self._acs_panel.show_sent()

    def _acs_snap(self, wx: float, wy: float):
        """(x, y, nút ACS|None): bắt điểm mới vào nút ACS gần nhất nếu bật."""
        if not hasattr(self, "_acs_panel") or not self._acs_panel.snap_on():
            return wx, wy, None
        return AG.snap_point(self._acs_panel.graph["nodes"], wx, wy)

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
        self._nav_toggle_btn = _btn(T("▶ Bật NAV"), "BtnSuccess", h=34)
        self._nav_toggle_btn.setCheckable(True)
        self._nav_toggle_btn.toggled.connect(self._on_nav_toggle)
        self._nav_launch_lbl = _lbl(T("navigation.launch.py chưa chạy"))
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
        self._pose_box = pe_box                                            # 4.26: mở nhanh từ bảng người vận hành
        pel.addWidget(hint)
        pel.addWidget(self._pose_btn)
        lay.addWidget(pe_box)
        self._build_autonomy_group(lay)
        lay.addStretch()

    # ── Tự chủ khi mất ACS (4.13) ────────────────────────────────────

    def _build_autonomy_group(self, lay):
        self._aut_box = QGroupBox(tr("aut_group"))
        al = QVBoxLayout(self._aut_box)
        al.setSpacing(6)
        self._aut_status = _lbl(tr("aut_status_none"))
        self._aut_status.setWordWrap(True)
        self._aut_hint = _lbl(tr("aut_hint"))
        self._aut_hint.setWordWrap(True)
        al.addWidget(self._aut_status)
        al.addWidget(self._aut_hint)
        eng = self._role == "engineer"
        self._aut_route = QComboBox()
        self._aut_loop = QCheckBox(tr("aut_loop"))
        self._aut_loop.setChecked(True)
        self._aut_speed = QSpinBox()
        self._aut_speed.setRange(10, 100)
        self._aut_speed.setValue(60)
        self._aut_interval = QSpinBox()
        self._aut_interval.setRange(0, 3600)
        self._aut_interval.setValue(5)
        self._aut_route_title = _lbl(tr("aut_route"))
        self._aut_speed_title = _lbl(tr("aut_speed"))
        self._aut_interval_title = _lbl(tr("aut_interval"))
        self._aut_sync_btn = _btn(tr("aut_sync"), "BtnPrimary", h=30)
        self._aut_test_btn = _btn(tr("aut_test"), h=28)
        self._aut_stop_btn = _btn(tr("aut_stop"), "BtnDanger", h=28)
        self._aut_clear_btn = _btn(tr("aut_clear"), h=28)
        self._aut_sync_btn.clicked.connect(self._aut_sync)
        self._aut_test_btn.clicked.connect(lambda: self.standalone_ctl_signal.emit(json.dumps({"cmd": "start"})))
        self._aut_stop_btn.clicked.connect(lambda: self.standalone_ctl_signal.emit(json.dumps({"cmd": "stop"})))
        self._aut_clear_btn.clicked.connect(lambda: self.standalone_sync_signal.emit(""))
        self._aut_msg = _lbl("")
        self._aut_msg.setWordWrap(True)
        for w in (self._aut_route_title, self._aut_route, self._aut_loop, self._aut_speed_title, self._aut_speed,
                  self._aut_interval_title, self._aut_interval):
            al.addWidget(w)
        row = QHBoxLayout()
        row.addWidget(self._aut_sync_btn, 2)
        row.addWidget(self._aut_clear_btn, 1)
        al.addLayout(row)
        row2 = QHBoxLayout()
        row2.addWidget(self._aut_test_btn, 1)
        row2.addWidget(self._aut_stop_btn, 1)
        al.addLayout(row2)
        al.addWidget(self._aut_msg)
        if not eng:                                   # Operator chỉ xem trạng thái
            for w in (self._aut_route_title, self._aut_route, self._aut_loop, self._aut_speed_title, self._aut_speed,
                      self._aut_interval_title, self._aut_interval, self._aut_sync_btn, self._aut_test_btn,
                      self._aut_clear_btn, self._aut_hint):
                w.setVisible(False)
        self._exec_alive = False
        self._reload_aut_routes()
        self._tab_group.idClicked.connect(lambda i: self._reload_aut_routes() if i == 1 else None)
        lay.addWidget(self._aut_box)

    def _reload_aut_routes(self):
        cur = self._aut_route.currentData()
        self._aut_route.blockSignals(True)
        self._aut_route.clear()
        self._aut_route.addItem(tr("aut_none"), None)
        try:
            routes = RM.load_all()
        except Exception:
            routes = []
        for r in routes:
            if r.get("waypoints"):
                self._aut_route.addItem(str(r.get("name", r.get("id", "?"))), r.get("id"))
        i = self._aut_route.findData(cur)
        self._aut_route.setCurrentIndex(i if i >= 0 else 0)
        self._aut_route.blockSignals(False)

    def _aut_sync(self):
        rid = self._aut_route.currentData()
        if not rid:
            self._aut_msg.setText(tr("aut_pick_route"))
            return
        if not self._exec_alive:
            self._aut_msg.setText(tr("aut_no_exec"))
            return
        route = RM.get_route(rid)
        if not route:
            return
        prog = OB.program_from_route(route, repeat=self._aut_loop.isChecked(),
                                     speed_pct=float(self._aut_speed.value()),
                                     interval_s=float(self._aut_interval.value()))
        self.standalone_sync_signal.emit(json.dumps(prog, ensure_ascii=False))
        self._aut_msg.setText(tr("aut_synced", prog["name"]))

    def set_exec_alive(self, alive: bool):
        self._exec_alive = bool(alive)
        for b in (self._aut_sync_btn, self._aut_test_btn, self._aut_stop_btn, self._aut_clear_btn):
            b.setEnabled(self._exec_alive)

    def set_autonomy_status(self, st: dict | None):
        if not st or not st.get("has_program"):
            self._aut_status.setText(tr("aut_status_none"))
            return
        self._aut_status.setText(tr("aut_status", st.get("failover", "?"), st.get("acs", "?"),
                                    st.get("program", ""), st.get("cycles", 0)))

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
        self._leave_btn = _btn(T("Ra khỏi giá"), "BtnPrimary", h=36); self._leave_btn.hide()        # 5.5.1: chỉ hiện khi xe đang nằm trong giá
        self._leave_btn.clicked.connect(self._on_leave)
        self._leave_t, self._leave_st, self._leaving = 0.0, None, False
        cl.addWidget(self._leave_btn)
        cl.addWidget(self._status_lbl)
        wrap = QWidget()
        wl = QVBoxLayout(wrap)
        wl.setContentsMargins(12, 4, 12, 10)
        wl.addWidget(ctrl_box)
        return wrap

    def _retranslate_panel(self):
        if hasattr(self, "_acs_panel"):
            self._acs_panel.retranslate()
        self._tab_btns[0].setText(tr("navp_tab_route"))
        self._tab_btns[1].setText(tr("navp_tab_robot"))
        self._map_box.setTitle(tr("navp_map_group"))
        self._wp_box.setTitle(tr("navp_wp_group"))
        self._path_chk.setText(tr("navp_show_path"))
        self._wp_hint.setText(self._hint_text())
        self._legend.retranslate()
        if self._role == "engineer":
            self._mode_btns["add"].setText(tr("navp_mode_add"))
            self._mode_btns["select"].setText(tr("navp_mode_select"))
            self._newtype_title.setText(tr("navp_type_new"))
            self._type_title.setText(tr("navp_type"))
            self._revisit_btn.setText(tr("navp_revisit_btn"))
            self._revisit_btn.setToolTip(tr("navp_revisit_tip"))
            self._junction_note.setText(tr("navp_junction_note"))
            self._fill_type_combo(self._newtype_combo, with_end=False)
            self._fill_type_combo(self._type_combo, with_end=True)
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
        if hasattr(self, "_aut_box"):
            self._aut_box.setTitle(tr("aut_group"))
            self._aut_hint.setText(tr("aut_hint"))
            self._aut_loop.setText(tr("aut_loop"))
            self._aut_route_title.setText(tr("aut_route"))
            self._aut_speed_title.setText(tr("aut_speed"))
            self._aut_interval_title.setText(tr("aut_interval"))
            for b, k in ((self._aut_sync_btn, "aut_sync"), (self._aut_test_btn, "aut_test"),
                         (self._aut_stop_btn, "aut_stop"), (self._aut_clear_btn, "aut_clear")):
                b.setText(tr(k))

    def _on_nav_toggle(self, checked: bool):
        self.nav_launch_toggle_signal.emit(checked)

    def set_nav_launch_running(self, running: bool, text: str = ""):
        self._nav_toggle_btn.blockSignals(True)
        self._nav_toggle_btn.setChecked(running)
        self._nav_toggle_btn.setText(T("⬛ Tắt NAV") if running else T("▶ Bật NAV"))
        self._nav_toggle_btn.setObjectName("BtnDanger" if running else "BtnSuccess")
        self._nav_toggle_btn.style().unpolish(self._nav_toggle_btn)
        self._nav_toggle_btn.style().polish(self._nav_toggle_btn)
        self._nav_toggle_btn.blockSignals(False)
        self._nav_launch_lbl.setText(
            text or (T("navigation.launch.py đang chạy") if running
                     else T("navigation.launch.py chưa chạy")))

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

    def set_map_pose(self, x: float, y: float, yaw: float):
        """5.5: vị trí xe TRÊN BẢN ĐỒ. update_pose ở trên nhận odom, chỉ để hiện số; trước đây nút "Theo robot" lấy nhầm góc odom."""
        self._robot_yaw = float(yaw)
        self._pose_now = None if off_live(self.map_widget.map_path) else (float(x), float(y), float(yaw))      # 5.5.5: xe ở bản đồ khác bản đồ đang xem
        if self.station is not None:
            self.station.robot_pose = self._pose_now
        if time.monotonic() - self._leave_t > 1.0:       # 5.5.1
            self._leave_t = time.monotonic(); self._leave_check()

    def _leave_check(self):
        if not self._leaving:
            self._leave_st = None if self._mission_on else WM.SM.standing_in(self._waypoints, self._pose_now)
        self._leave_btn.setText(T("Dừng ra khỏi giá") if self._leaving else T("Ra khỏi giá"))
        self._leave_btn.setVisible(self._leave_st is not None)
        if self.station is not None and self.station.is_open():
            self.station.set_leaving(self._leaving)

    def _on_leave(self):
        if self._leave_st is not None:
            self.leave_rack.emit(self._leave_st)

    def set_leaving(self, on: bool):
        self._leaving = bool(on); self._leave_check()

    def update_pose_on_map(self, x: float, y: float, yaw: float):
        self.set_map_pose(x, y, yaw)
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
        self._mission_on = bool(running)
        if self.station is not None:                     # 5.5: chạy thử xong, hoặc xe đang chạy lộ trình khác
            self.station.on_mission_running(running)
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
            self.set_status(T("Map không tồn tại: {}", path))
            return False
        try:
            self.map_widget.load_map_file(mp)
        except Exception as e:
            self.set_status(T("Không load được map: {}", e))
            return False
        self._selected_map_path = mp
        self._map_lbl.setText(os.path.basename(mp))
        self._acs_refresh_map()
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
        self._waypoints = WM.normalize(copy.deepcopy(route.get("waypoints", [])))
        map_ok = self.load_map_path(route.get("map_path", ""))
        self._refresh_wp_list()
        self._start_btn.setEnabled(bool(self._waypoints) and map_ok)

    def load_route_for_edit(self, route: dict):
        """Engineer: load route vào Navigation để chỉnh sửa và lưu đè."""
        self.set_robot_type(str(route.get("robot_type", "agv")))
        self._editing_route_id = str(route.get("id", ""))
        self._waypoints = WM.normalize(copy.deepcopy(route.get("waypoints", [])))
        map_ok = self.load_map_path(route.get("map_path", ""))
        self._refresh_wp_list()
        if hasattr(self, "_route_name"):
            self._route_name.setText(str(route.get("name", "")))
        self._start_btn.setEnabled(bool(self._waypoints) and map_ok)
        self.set_status(T("Đang chỉnh sửa lộ trình: {}", route.get('name', '-')))

    # ── Waypoint logic ───────────────────────────────────────────────

    @staticmethod
    def _is_end(wp: dict) -> bool:
        return WM.is_end(wp)

    def _wp_title(self, idx: int) -> str:
        """Tên hiển thị: name nếu có, ngược lại 'Điểm n' / 'Nút giao n' / 'Điểm kết thúc'."""
        wp = self._waypoints[idx]
        name = str(wp.get("name", "") or "").strip()
        if name:
            return name
        if self._is_end(wp):
            return tr("navp_end_name")
        lab = WM.node_title_label(self._waypoints, idx)
        if WM.type_of(wp) == WM.JUNCTION:
            return tr("navp_default_junction", lab)
        return tr("navp_default_name", lab)

    def _prev_distance(self, idx: int):
        """Khoảng cách thẳng từ điểm trước (bỏ qua E); None nếu là điểm đầu / điểm E."""
        wp = self._waypoints[idx]
        if self._is_end(wp) or idx == 0:
            return None
        prev = self._waypoints[idx - 1]
        return math.hypot(wp["x"] - prev["x"], wp["y"] - prev["y"])

    def _route_length(self) -> float:
        return WM.route_length(self._waypoints)

    def _update_summary(self):
        s = WM.summary(self._waypoints)
        if s["visits"] == 0:
            self._summary_lbl.setText(tr("navp_summary_empty"))
        elif s["revisits"] or s["junctions"]:
            self._summary_lbl.setText(tr("navp_summary2", s["visits"], s["nodes"],
                                         s["junctions"], self._route_length()))
        else:
            self._summary_lbl.setText(tr("navp_summary", s["visits"], self._route_length()))

    # ── Loại điểm / chế độ click (4.15) ──────────────────────────────

    def _type_name(self, t: str) -> str:
        return tr("navp_type_" + t)

    def _fill_type_combo(self, combo, with_end: bool):
        combo.blockSignals(True)
        cur = combo.currentData()
        combo.clear()
        types = WM.ALL_TYPES if with_end else WM.PICKABLE
        for t in types:
            combo.addItem(RS.type_icon(t), self._type_name(t), t)
        i = combo.findData(cur) if cur else combo.findData(WM.DEFAULT_TYPE)
        combo.setCurrentIndex(max(0, i))
        combo.blockSignals(False)

    def _on_newtype_changed(self, _i: int):
        self._new_type = self._newtype_combo.currentData() or WM.DEFAULT_TYPE

    def _hint_text(self) -> str:
        if self._role != "engineer":
            return tr("navp_hint_operator")
        return tr("navp_hint_add" if self._click_mode == "add" else "navp_hint_select")

    def _set_click_mode(self, mode: str):
        self._click_mode = mode if mode in ("add", "select") else "add"
        self._wp_hint.setText(self._hint_text())

    def _on_type_activated(self, _i: int):
        """Người dùng đổi loại của nút đang chọn (áp cho mọi lượt ghé của nút)."""
        i = self._selected_wp_idx
        if not (0 <= i < len(self._waypoints)) or self._is_end(self._waypoints[i]):
            return
        t = self._type_combo.currentData()
        if t == WM.JUNCTION:
            n = WM.tasks_that_would_be_lost(self._waypoints, i)
            if n and QMessageBox.question(
                    self, tr("navp_type"), tr("navp_lose_tasks", n)) != QMessageBox.StandardButton.Yes:
                self._on_wp_select(i)          # trả combo về loại cũ
                return
        WM.set_node_type(self._waypoints, i, t)
        self._refresh_wp_list(keep=i)
        self._on_wp_select(i)

    def _revisit_selected(self):
        """Nút «Đi lại điểm này»: thêm một lượt ghé lại nút đang chọn (trước E)."""
        i = self._selected_wp_idx
        if not (0 <= i < len(self._waypoints)) or self._is_end(self._waypoints[i]):
            return
        pos = WM.insert_pos(self._waypoints)
        if pos > 0 and self._waypoints[pos - 1].get("node") == self._waypoints[i].get("node"):
            self._wp_hint.setText(tr("navp_same_node"))
            return
        self._waypoints.insert(pos, WM.make_visit(self._waypoints[i], ""))
        WM.relabel(self._waypoints)
        self._refresh_wp_list(keep=pos)
        self._on_wp_select(pos)
        self._wp_hint.setText(tr("navp_revisited", self._wp_title(pos)))
        self._start_btn.setEnabled(True)

    def _wp_at(self, wx: float, wy: float) -> int:
        """Chỉ số waypoint gần (wx,wy) trong NEAR_WP_M, -1 nếu không có."""
        best, best_d = -1, NEAR_WP_M
        for i, w in enumerate(self._waypoints):
            d = math.hypot(w["x"] - wx, w["y"] - wy)
            if d < best_d:
                best, best_d = i, d
        return best

    def _on_map_click(self, wx: float, wy: float):
        """Engineer: click trái map.

        Chế độ «Thêm / đi lại» (mặc định): click chỗ trống → nút mới (loại đang chọn);
        click vào nút có sẵn → thêm một LƯỢT GHÉ LẠI nút đó (A→B→A không cần tạo điểm mới).
        Chế độ «Chọn»: click vào điểm chỉ để chọn (hành vi 4.13).
        """
        if self._click_mode == "select":
            hit = self._wp_at(wx, wy)
            if hit >= 0:
                self._wp_list.setCurrentRow(hit)
            return
        wx, wy, acs_node = self._acs_snap(wx, wy)
        act, pos = WM.append_click(self._waypoints, wx, wy, self._new_type, NEAR_WP_M)
        if act == "new" and acs_node is not None:          # 4.19: điểm mới trùng nút ACS => mang mã + tên nút
            wp = self._waypoints[pos]
            wp["acs_node"] = str(acs_node.get("id", ""))
            if acs_node.get("label") and not wp.get("name"):
                wp["name"] = str(acs_node["label"])[:40]
            t = AG.ACS_TO_HMI.get(str(acs_node.get("type", "")))
            if t and t != WM.JUNCTION:                        # loại nút ACS là chuẩn (trạm sạc, cửa thang…)
                WM.set_node_type(self._waypoints, pos, t)
        if act == "same":
            self._wp_hint.setText(tr("navp_same_node"))
            self._wp_list.setCurrentRow(pos)
            return
        self._refresh_wp_list(keep=pos)
        self._on_wp_select(pos)
        self._wp_hint.setText(tr("navp_revisited", self._wp_title(pos)) if act == "revisit"
                              else self._hint_text())
        self._start_btn.setEnabled(True)
        if act == "new" and WM.type_of(self._waypoints[pos]) == WM.WORK and prefs.get("station_auto_open") is not False:
            QTimer.singleShot(0, lambda: self.open_station(pos))        # 5.5

    # ── 5.5: màn hình cài đặt điểm nhận hàng ─────────────────────────
    def open_station(self, idx: int | None = None):
        i = self._selected_wp_idx if idx is None else idx
        if self._role != "engineer" or not (0 <= i < len(self._waypoints)) or not WM.allows_tasks(self._waypoints[i]):
            return
        from agv_hmi.ui.station_page import StationPage
        if self.station is None:
            s = self.station = StationPage(self); self.layout().addWidget(s, 1); s.hide()
            s.dock_cmd.connect(self.dock_teach_signal); s.need_dock.connect(self.dock_needed); s.saved.connect(self._station_saved); s.closed.connect(self._station_closed)
            s.leave_rack.connect(self.leave_rack); s.trial_start.connect(self._station_trial); s.trial_stop.connect(self.stop_signal); s.dock_problem = lambda: self.dock_problem_fn()
        self._stn_node = self._waypoints[i].get("node"); self._stn_idx = i
        self.station.robot_pose, self.station.busy = self._pose_now, self._mission_on
        self._body_w.hide(); self.station.show()
        self.station.open_for(self._waypoints[i], WM.yaw_of(self._waypoints, i), self._wp_title(i), self.profile_fn() or {}, self._selected_map_path)

    def _station_closed(self):
        self.station.hide(); self._body_w.show(); self._reposition_joystick()

    def _station_trial(self, wps: list):
        if not self._has_valid_map():
            QMessageBox.warning(self, T("Lỗi"), T("Chưa có map hợp lệ, không thể chạy mission."))
            self.station._end_trial(); return
        self.run_mission_signal.emit(wps)

    def _station_saved(self, wp: dict):
        i = self._stn_idx
        if not (0 <= i < len(self._waypoints)) or self._waypoints[i].get("node") != self._stn_node:
            return
        cur = self._waypoints[i]; cur.update({k: v for k, v in wp.items() if k not in ("label", "node", "type")})
        if "station_id" not in wp:
            cur.pop("station_id", None)
        WM.sync_node(self._waypoints, i)
        self._refresh_wp_list(keep=i); self._on_wp_select(i)
        self._wp_hint.setText(T("Đã ghi vào điểm. Bấm Lưu lộ trình để giữ lại sau khi tắt máy."))

    def _station_note(self, wp: dict):
        """Dòng tóm tắt dưới nút, và ẩn docking cũ khi điểm dùng cài đặt mới."""
        st = wp.get("station"); on = WM.SM.of(wp) is not None
        self._stn_btn.setVisible(WM.allows_tasks(wp)); self._stn_lbl.setVisible(isinstance(st, dict))
        self._task_editor.hide_docking(on)
        if isinstance(st, dict):
            n = len((st.get("landmark") or {}).get("points") or [])
            self._stn_lbl.setText(T("Vào giá theo {} tấm phản quang, xe dừng ở điểm chờ trước.", n) if on else T("Cài đặt nhận hàng chưa xong hoặc đang tắt. Xe tới điểm theo cách cũ."))

    def _add_end(self):
        if not self._waypoints or any(self._is_end(w) for w in self._waypoints):
            return
        last = self._waypoints[-1]
        self._waypoints.append({
            "label": "E", "name": "", "x": last["x"], "y": last["y"], "tasks": [],
            "type": WM.END, "node": WM.next_node_id(self._waypoints)})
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
        WM.relabel(self._waypoints)

    def _update_wp_buttons(self, row: int):
        if self._role != "engineer":
            return
        ok = 0 <= row < len(self._waypoints)
        self._del_wp_btn.setEnabled(ok)
        self._revisit_btn.setEnabled(ok and not self._is_end(self._waypoints[row]))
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
            t = WM.type_of(wp)
            self._type_combo.blockSignals(True)
            self._type_combo.setCurrentIndex(max(0, self._type_combo.findData(t)))
            self._type_combo.blockSignals(False)
            self._type_combo.setEnabled(t != WM.END)
            vs = WM.visits_of(self._waypoints, wp.get("node"))
            if len(vs) > 1:
                self._visits_lbl.setText(tr("navp_visits", len(vs),
                                            ", ".join(f"[{self._waypoints[k]['label']}]" for k in vs)))
            else:
                self._visits_lbl.setText("")
            self._visits_lbl.setVisible(len(vs) > 1)
            self._junction_note.setVisible(t == WM.JUNCTION)
            self._load_heading_ui(row)                                                  # 4.23
            self._reload_stations()
            self._task_editor.load_tasks(wp.get("tasks", []))
            self._task_editor.setVisible(WM.allows_tasks(t))
            self._station_note(wp)                                                      # 5.5
            self._task_box.setVisible(True)

    # ── 4.23: hướng robot tại điểm / dừng-đi qua / dạy docking ─────────────
    def _load_heading_ui(self, row: int):
        wp = self._waypoints[row]
        h = WM.heading_deg(wp)
        for w in (self._hd_mode, self._hd_spin, self._stop_combo):
            w.blockSignals(True)
        self._hd_mode.setCurrentIndex(0 if h is None else 1)
        self._hd_spin.setValue(h if h is not None else round(math.degrees(WM.yaw_of(self._waypoints, row)), 1))
        self._hd_spin.setEnabled(h is not None)
        self._stop_combo.setCurrentIndex({None: 0, True: 1, False: 2}.get(wp.get("stop"), 0))
        for w in (self._hd_mode, self._hd_spin, self._stop_combo):
            w.blockSignals(False)

    def _on_heading_changed(self, *_):
        i = self._selected_wp_idx
        if not (0 <= i < len(self._waypoints)):
            return
        if self._hd_mode.currentData() == "fixed":
            self._waypoints[i]["heading"] = round(self._hd_spin.value(), 1)
            self._hd_spin.setEnabled(True)
        else:
            self._waypoints[i].pop("heading", None)
            self._hd_spin.setEnabled(False)
            self._hd_spin.blockSignals(True)
            self._hd_spin.setValue(round(math.degrees(WM.yaw_of(self._waypoints, i)), 1))
            self._hd_spin.blockSignals(False)
        self._refresh_wp_list(keep=i)

    def _heading_from_robot(self):
        i = self._selected_wp_idx
        if 0 <= i < len(self._waypoints):
            self._hd_mode.setCurrentIndex(1)
            self._hd_spin.setValue(round(math.degrees(getattr(self, "_robot_yaw", 0.0)), 1))
            self._on_heading_changed()

    def _on_stop_changed(self, *_):
        i = self._selected_wp_idx
        if 0 <= i < len(self._waypoints):
            v = self._stop_combo.currentData()
            if v is None:
                self._waypoints[i].pop("stop", None)
            else:
                self._waypoints[i]["stop"] = bool(v)
            self._load_heading_ui(i)
            self._refresh_wp_list(keep=i)

    def _request_dock_teach(self, profile: dict):
        self._dock_teach_id = f"teach-{int(time.time() * 1000)}"
        self.dock_teach_signal.emit(json.dumps({"id": self._dock_teach_id, "cmd": "teach", "profile": profile}))

    def on_dock_status(self, payload: str):
        """4.23: /agv/dock/status. Kết quả "teach" -> điền vào task băng tải đang sửa."""
        try:
            d = json.loads(payload)
        except ValueError:
            return
        if self.station is not None and self.station.is_open():                   # 5.5
            self.station.on_dock_status(d)
        if self._role == "engineer" and d.get("id") == getattr(self, "_dock_teach_id", None) \
                and d.get("state") in ("TAUGHT", "FAILED"):
            self._task_editor.apply_dock_teach(d)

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
            WM.sync_node(self._waypoints, i)     # mọi lượt ghé cùng nút cùng tên
            self._refresh_wp_list(keep=i)

    def _station_matches_map(self, st: dict) -> bool:
        return ST.on_map(st, self._selected_map_path or "")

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
            ic = RS.type_icon(kind) if kind in ("charge", "home") else RS.type_icon(WM.WORK)
            self._station_combo.addItem(ic, f"{s.get('name', 'Station')}", s)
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
        kind = st.get("kind", "normal")
        if kind in ("charge", "home") and WM.type_of(wp) == WM.WORK:
            wp["type"] = kind
        WM.sync_node(self._waypoints, i)         # nút di chuyển => mọi lượt ghé cùng nút theo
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
            t = WM.type_of(wp)
            lines = [f"[{wp['label']}]  {self._wp_title(i)}"]
            sub = f"({wp['x']:.2f}, {wp['y']:.2f})"
            d = self._prev_distance(i)
            if d is not None:
                sub += "  ·  " + tr("navp_seg", d)
            if n_tasks:
                sub += "  ·  " + tr("navp_tasks", n_tasks)
            if t != WM.END and WM.is_revisit(self._waypoints, i):
                f0 = WM.first_visit(self._waypoints, wp.get("node"))
                sub += "  ·  " + tr("navp_revisit_tag", self._waypoints[f0]["label"])
            lines.append("      " + sub)
            self._wp_list.addItem(QListWidgetItem(RS.type_icon(t, 22), "\n".join(lines)))
            pts.append((wp["x"], wp["y"], wp["label"], str(wp.get("name", "") or ""),
                        t, str(wp.get("node", ""))))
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
        # 4.23: mũi tên hướng robot tại từng điểm (liền = cố định, nét đứt = tự động; vòng tròn = dừng)
        self.map_widget.set_waypoint_headings([
            (float(w["x"]), float(w["y"]), WM.yaw_of(self._waypoints, k), WM.heading_deg(w) is not None,
             WM.stops_at(self._waypoints, k), WM.dock_task(w) is not None and not WM.SM.of(w))
            for k, w in enumerate(self._waypoints)])
        self.map_widget.set_station_paths([p for p in (WM.SM.map_shape(w) for w in self._waypoints) if p])       # 5.5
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

    def _save_route(self, out=None):
        name = self._route_name.text().strip()
        if not name:
            QMessageBox.warning(self, T("Lỗi"), T("Vui lòng nhập tên lộ trình."))
            return
        if not self._waypoints:
            QMessageBox.warning(self, T("Lỗi"), T("Chưa có waypoint nào."))
            return
        mp = self._normalize_map_path(self._selected_map_path)
        if not mp or not os.path.exists(mp):
            QMessageBox.warning(self, T("Lỗi"), T("Route phải có map .yaml hợp lệ trước khi lưu."))
            return
        self._selected_map_path = mp
        (out if hasattr(out, "emit") else self.save_route_signal).emit(
            name, self._selected_map_path,
            copy.deepcopy(self._waypoints), self._editing_route_id)
        self._route_name.clear()
        self._editing_route_id = ""

    # ── Mission buttons ──────────────────────────────────────────────

    def _on_start(self):
        if not self._waypoints:
            return
        if not self._has_valid_map():
            QMessageBox.warning(self, T("Lỗi"), T("Chưa có map hợp lệ, không thể chạy mission."))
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
        if hasattr(self, "_stn_btn"):
            self._stn_btn.setText(T("Cài đặt nhận hàng"))
        if self.station is not None:
            self.station.retranslate()
        self.retranslate_robot_type()
        self.error_header.retranslate()
        self._vel_panel.retranslate()
        self._pose_btn.setText(tr("nav_pose_enable"))
        self._nav_toggle_btn.setText(
            T("⬛ Tắt NAV") if self._nav_toggle_btn.isChecked() else T("▶ Bật NAV"))
        if hasattr(self, "_share_btn"):
            self._share_btn.setText(T("Lưu và gửi lên ACS"))
        self._start_btn.setText(tr("nav_start"))
        self._stop_btn.setText(tr("nav_stop"))
        self._pause_btn.setText(tr("nav_pause"))
        self._resume_btn.setText(tr("nav_resume"))

    # 4.26: bảng người vận hành bấm "Đặt vị trí" -> mở tab Robot và bật chế độ đặt vị trí trên map
    def open_pose_estimate(self):
        try:
            for i in range(self._stack.count()):
                if self._stack.widget(i).isAncestorOf(self._pose_box):
                    self._stack.setCurrentIndex(i)
                    b = self._tab_group.button(i)
                    if b is not None:
                        b.setChecked(True)
            self._pose_btn.setChecked(True)
        except Exception as exc:
            print(f"[Nav] open_pose_estimate: {exc}")
