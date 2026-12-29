"""
main_window.py — AMR Pacific Autonomous Robot v4.3.4

Giữ nguyên hoàn toàn v4.2.6 (threading fix qua _nav_result_signal /
_nav_feedback_signal, wire velocity/pose_estimate từ RoutesPage,
_ensure_nav_running / _toggle_nav_launch / _run_route_from_list),
chỉ thêm/sửa:

  [D] Stuck-handling: khi 1 waypoint (chỉ áp dụng cho mission chạy từ
      Routes screen — mission_source == "routes") thất bại giữa lộ
      trình, KHÔNG còn reset toàn bộ về waypoint đầu như trước. Thay
      vào đó mission chuyển sang trạng thái "stuck", giữ nguyên
      _mission_wps/_mission_idx/_active_record/_cargo_count, và
      RoutesPage hiện banner với 3 lựa chọn:
        - Thử lại/Tiếp tục: gửi lại đúng goal của WP đang dở (Nav2 tự
          replan từ vị trí hiện tại — kể cả sau khi operator lái tay
          bằng joystick để thoát chỗ kẹt).
        - Bỏ qua điểm này: đánh dấu WP hiện tại là DONE (không chạy
          task), nhảy sang WP kế tiếp.
        - Huỷ toàn bộ: y hệt Stop hiện tại — đóng log "failed", cargo
          đã chở tính đến lúc đó vẫn được lưu.
      Mission chạy từ Navigation screen (Engineer test nhanh waypoint)
      KHÔNG bị ảnh hưởng — vẫn giữ hành vi cũ (fail = reset).

  [E] Auto / Manual mode (chỉ áp dụng cho Routes screen):
        - Auto: hành vi cũ + Lặp lại + Stuck-handling ở trên, chạy
          liên tục không cần can thiệp.
        - Manual: mỗi waypoint tách thành 2 bước bấm riêng biệt —
          "Đến WP" rồi "Xác nhận/Thực hiện Task" — nút Start đổi nhãn
          động theo bước sắp tới. Dùng chung cơ chế Stuck-handling khi
          bước "Đến WP" lỗi, và dùng chung cơ chế Lặp lại khi hết 1
          lượt (quay lại WP1, tiếp tục dừng-chờ-bấm).

  [FIX-1] _cleanup_leaving_page(): rời Navigation/Routes KHÔNG còn tự
      _stop_nav_launch() nữa — chỉ dừng mission đang chạy (an toàn: robot
      không nên tự di chuyển khi operator không theo dõi màn hình điều
      khiển). Nav2 (map_server/amcl/bt_navigator...) chỉ tắt khi: bấm nút
      "Tắt NAV", đóng app, hoặc đổi map (xử lý sẵn trong
      _ensure_nav_running). Trước đây chỉ cần lướt sang xem Conveyor/
      Settings là Nav2 bị kill/restart — gây trễ và khó chịu khi vận hành.

  [FIX-2] Bộ đếm retry Nav2 (_start_nav_retry / _on_nav_retry_tick):
      trước đây "elapsed = 60 - attempts" bị hiểu nhầm là giây trong khi
      thực chất là số tick (mỗi tick 500ms) — hiển thị sai kiểu "1/30s"
      rồi nhảy tới "60/30s". Đã sửa tính đúng theo giây thực tế, và khi
      hết thời gian sẽ báo rõ "Không bắt đầu được mission" thay vì lẫn
      với "mission failed".

  [NEW] switch_user_signal + _on_switch_user_clicked(): cho phép quay về
      màn hình Login để đổi người vận hành (operator/engineer) mà không
      cần khởi động lại toàn bộ ROS node — xem thêm agv_hmi/main.py
      (class Session quản lý vòng đời MainWindow qua ROS node dùng chung).
"""
import os
import copy
import json
import math

from agv_hmi.ui.process_manager import ManagedLaunch
from agv_hmi.core.alarm_manager import AlarmManager
from agv_hmi.core.health_model import HealthModel
from agv_hmi.core import audit_log, prefs
from agv_hmi.ui.alarm_center import AlarmCenterPage
from agv_hmi.ui.diagnostics_page import DiagnosticsPage
from agv_hmi.ui.preflight import PreflightDialog
from agv_hmi.ui.toast import ToastManager
from agv_hmi.core import battery_view
from agv_hmi.ui.battery_panel import BatteryDialog
from agv_hmi.ui.reports_page import ReportsPage
from agv_hmi.ui.stations_page import StationsPage
from agv_hmi.ui.schedule_page import SchedulePage
from agv_hmi.ui.dashboard import DashboardWidget
from agv_hmi.ui.safety_page import SafetyPage
from agv_hmi.ui.safety_override import OVERRIDE
from agv_hmi.core import nav_groups as NG
from agv_hmi.ui.joystick_widget import JoystickWidget
from agv_hmi.ui.forklift_page import ForkliftPage
from agv_hmi.core import robot_profile as RP
from agv_hmi.core import waypoint_model as WM
from agv_hmi.core import order_builder as OB
from agv_hmi.core import authority_policy as AP
from agv_hmi.core import charge_cfg as CC
from agv_hmi.core import stations as ST
from agv_hmi.core import map_match as MM
from agv_hmi.core.exec_mirror import ExecMirror
from agv_hmi.core import exec_follow as EF
from agv_hmi.ui.authority_banner import AuthorityBanner
from agv_hmi.ui.charge_banner import ChargeBanner
import time as _time
import uuid as _uuid
from agv_hmi.ui.map_widget import MapWidget
from agv_hmi.ui.i18n import T  # 4.26: chuỗi tiếng Việt -> bản dịch theo câu gốc
_json = json
from agv_hmi.version import APP_VERSION

from PyQt6.QtWidgets import (
    QMainWindow, QWidget, QVBoxLayout, QHBoxLayout,
    QStackedWidget, QLabel, QPushButton, QMessageBox, QApplication
)
from PyQt6.QtCore import Qt, pyqtSignal, QTimer, QVariantAnimation, QEvent
from PyQt6.QtGui import QKeySequence, QShortcut

from agv_hmi.ui.i18n import tr, set_lang, get_lang, LANGUAGES
from agv_hmi.ui import i18n_keya
from agv_hmi.ui import anim
from agv_hmi.ui.anim import AnimatedStack
from agv_hmi.ui.collapsible import CollapsiblePanel, collapse_panels
from agv_hmi.ui.acs_command import AcsCommands
from agv_hmi.ui.acs_share import AcsShare                                   # 5.5.4
from agv_hmi.ui.v5 import theme as TH
from agv_hmi.ui.v5.chrome import Sidebar, SubTabBar, TitleBar
from agv_hmi.ui.v5.resize import EdgeResizer
from agv_hmi.core import status_line as SL
from agv_hmi.core import accounts as ACC
from agv_hmi.core.mes_feed import MesFeed
from agv_hmi.core import robot_model as RMD
from agv_hmi.ui.home_page import HomePage
from agv_hmi.ui.mapping_page import MappingPage
from agv_hmi.ui.navigation_page import NavigationPage
from agv_hmi.ui.routes_page import (
    RoutesPage, WP_PENDING, WP_MOVING, WP_TASK, WP_DONE, WP_STUCK,
)
from agv_hmi.ui.conveyor_panel import ConveyorPage
from agv_hmi.ui.map_library_page import MapLibraryPage
from agv_hmi.core.battery_proc import BatteryProgram
from agv_hmi.core.dock_proc import DockProgram                             # 5.5
from agv_hmi.ui.station_run import StationRun, dock_help                              # 5.5
from agv_hmi.core import acs_proc as ACSP                                   # 5.5.3
from agv_hmi.core.acs_proc import AcsProgram
from agv_hmi.core.gamepad_proc import GamepadProgram
from agv_hmi.core.gamepad_view import GamepadView
from agv_hmi.ui.settings_page import SettingsPage
from agv_hmi.ui.fleet_page import FleetPage
import agv_hmi.ui.route_manager as RM
from agv_hmi.core import nav_runtime as NR
from agv_hmi.fleet.map_registry import HmiFleetMapRegistry

NAV_CMD = ['ros2', 'launch', 'mec_mobile_navigation', 'navigation.launch.py']
NAV_KILL_PATTERNS = [
    # map_server phải được dọn khi đổi map, nếu không Nav2/RViz
    # có thể vẫn giữ map cũ.
    'map_server',
    'amcl',
    'bt_navigator',
    'controller_server',
    'planner_server',
    'behavior_server',
    'waypoint_follower',
    'lifecycle_manager',
]


def _wp_disp(wp: dict, default: str = "?") -> str:
    """Tên hiển thị của waypoint trong thông báo mission: tên nếu có, không thì số thứ tự như trước."""
    name = str((wp or {}).get("name", "") or "").strip()
    return name or str((wp or {}).get("label", default))


# ── MainWindow ────────────────────────────────────────────────────────

class MainWindow(QMainWindow):
    velocity_signal      = pyqtSignal(float, float)
    mode_request_signal  = pyqtSignal(str)            # 5.1.2: AUTO | MANUAL -> mode_manager
    pose_estimate_signal = pyqtSignal(float, float, float)
    motor_enable_signal  = pyqtSignal(bool)   # -> RosInterface.set_motor_enable
    soft_estop_signal    = pyqtSignal()       # -> RosInterface.soft_estop
    light_mask_signal    = pyqtSignal(int)    # -> RosInterface.publish_light_mask
    plc_stop_all_signal  = pyqtSignal()       # 4.29 -> RosInterface.publish_plc_stop_all
    plc_test_signal      = pyqtSignal(dict)   # 4.29 -> RosInterface.publish_conveyor_cmd (thử đầu ra)
    safety_config_signal = pyqtSignal(str)    # -> RosInterface.publish_safety_config
    robot_model_signal = pyqtSignal(str)      # 4.26 -> RosInterface.publish_robot_model (factsheet cho ACS)
    motion_profile_signal = pyqtSignal(str)   # 4.27 -> RosInterface.publish_motion_profile (/motion_profile, latched)
    incident_signal = pyqtSignal(str)         # 4.26 -> RosInterface.publish_incident
    gamepad_config_signal = pyqtSignal(dict); gamepad_hold_signal = pyqtSignal(str)      # 5.2
    safety_override_signal = pyqtSignal(bool)  # -> RosInterface.publish_safety_override (Engineer teleop, 5 Hz)
    fleet_robot_id_signal = pyqtSignal(str)    # -> RosInterface.set_fleet_robot_id (Fleet control panel)
    forklift_cmd_signal  = pyqtSignal(str)    # -> RosInterface.publish_forklift_command
    exec_order_signal    = pyqtSignal(str)    # -> RosInterface.publish_hmi_order (order JSON cho agv_executive)
    exec_action_signal   = pyqtSignal(str, str)  # (action_type, params JSON) -> publish_hmi_action_json
    standalone_program_signal = pyqtSignal(str)  # chương trình tự chủ JSON -> executive
    standalone_ctl_signal = pyqtSignal(str)   # {"cmd": start|stop|isolate|handback} -> executive
    charge_config_signal = pyqtSignal(str)    # 4.17: cấu hình tự về sạc JSON -> executive (/agv/charge/config)
    charge_stations_signal = pyqtSignal(str)  # 4.17: danh sách trạm sạc JSON -> executive (/agv/charge/stations)
    charge_ctl_signal = pyqtSignal(str)       # 4.17: {"cmd": cancel|reset|release} -> executive
    acs_proposal_signal = pyqtSignal(str)     # 4.19: đề xuất route JSON -> cầu MQTT -> ACS
    dock_cmd_signal = pyqtSignal(str)         # 4.23: lệnh docking (dạy vị trí) -> /agv/dock/command

    # [NEW] Đổi người vận hành: quay về màn hình Login, ROS node vẫn sống.
    switch_user_signal   = pyqtSignal()

    # FIX threading: marshal NavClient callback (chạy trong rclpy
    # spin thread) về Qt main thread an toàn qua QueuedConnection.
    _nav_result_signal   = pyqtSignal(bool, int)
    _nav_feedback_signal = pyqtSignal(int, float, int)

    def __init__(self, role: str = "operator", theme_mgr=None, level: str | None = None, user: str = ""):
        super().__init__()
        from agv_hmi.ui.i18n import get_lang as _gl
        self._shown_lang = _gl()
        self._role      = role                       # operator | engineer (mã cũ chỉ biết hai mức này)
        self._level     = level or role              # 5.0: operator | engineer | expert
        self._theme_mgr = theme_mgr

        # [FIX] Phân biệt "đóng cửa sổ để đổi người vận hành" (Session sẽ
        # mở lại Login, KHÔNG thoát app) với "đóng cửa sổ thật" (bấm nút X
        # titlebar, Alt+F4...) — trường hợp sau PHẢI gọi app.quit(), nếu
        # không process sẽ chạy ngầm mãi mãi dù cửa sổ đã biến mất (đây
        # chính là nguyên nhân app không exit được / Ctrl+C không có tác
        # dụng, vì QApplication.exec() không bao giờ return).
        self._switching_user = False

        # Cleanup có thể được gọi từ closeEvent() và aboutToQuit.
        # Guard này bảo đảm Mapping/Nav2 chỉ bị stop đúng một lần.
        self._shutdown_done = False

        # 4.5.0: alarms / health / safety state
        self.alarms = AlarmManager()
        self.health = HealthModel()
        from agv_hmi.ui.ops_425 import Ops425                     # 4.25: định vị, nhớ vị trí, preflight mở rộng
        self._ops425 = Ops425(self)
        self._nav_dirty = False          # 4.26.1: SLAM đã chạy khi Nav2 bật -> lần sau phải khởi động lại Nav2
        try:                                                     # 4.26: đổi tốc độ -> gửi lại factsheet cho ACS
            from agv_hmi.ui.speed_control import SpeedController
            SpeedController.instance().changed.connect(lambda _c: self.publish_robot_model())
        except Exception:
            pass
        audit_log.set_user(user or role, self._level); self._user_name = user or role
        self._scan_seen = False
        self._scan_low_ticks = 0
        self._loc_bad_ticks = 0
        self._estop_active = False
        self._usual: dict = {}
        self._sview: dict = {}
        self._bumpers: dict[str, bool] = {}
        self._ros_state = "offline"
        self._joy_active = False
        self._pad_seen, self._pad_fix = False, ""; self.gamepad_prog = GamepadProgram(); self.battery_prog = BatteryProgram(); self.dock_prog = DockProgram(); self.acs_prog = AcsProgram(); self.modes_alive_fn = lambda: False; self._acs_reason = ""; self.gamepad = GamepadView(); self._pad_was = (False, False, "")         # 5.2: nối, đang lái, lý do
        self._last_tower_mask = None
        self._skip_preflight_once = False
        self._queue_run_active = False
        self._housekeeping_ticks = 0
        self._fork_wait = None        # task waiting for the forklift node: dict
        self._fork_seen_status = 0.0

        self.setWindowTitle(tr("app_name"))
        self.setMinimumSize(900, 560)
        sz = prefs.get("ui_window")
        self.resize(*(int(v) for v in sz)) if isinstance(sz, (list, tuple)) and len(sz) == 2 else self.resize(1280, 800)
        self.setWindowFlags(Qt.WindowType.FramelessWindowHint)

        self.nav_client       = None
        self.map_saver        = None
        self._conveyor_cmd_cb = None
        self._fleet_map_context_cb = None
        self._fleet_ctx_payload = None
        self._fleet_map_registry = HmiFleetMapRegistry()

        self._mission_wps:     list[dict] = []
        self._mission_idx:     int  = 0
        self._mission_running: bool = False
        self._mission_paused:  bool = False
        self._cancel_reason:   str | None = None
        self._mission_token:   int = 0
        self._mission_timers:  list[QTimer] = []
        self._confirm_continue = None

        # Pha hiện tại của mission. Pause chỉ hợp lệ khi robot đang
        # di chuyển; không huỷ timer task để tránh chạy task lần thứ hai.
        self._mission_phase = "idle"

        self._nav_retry_timer:    QTimer | None = None
        self._nav_retry_attempts: int = 0
        # [FIX-2] Lưu tổng số attempt để tính đúng số giây đã trôi qua,
        # thay vì lấy trực tiếp số tick làm số giây.
        self._nav_retry_total:    int = 60
        self._nav_retry_wps:      list[dict] = []
        self._nav_retry_token:    int = 0

        # [D][E] Nguồn khởi tạo mission: "routes" (RoutesPage) hoặc
        # "navigation" (NavigationPage - Engineer test nhanh waypoint).
        # Stuck-handling và Auto/Manual CHỈ áp dụng khi mission_source
        # == "routes", để không ảnh hưởng luồng test waypoint hiện có
        # của Engineer trên Navigation screen.
        self._mission_source:  str = "routes"

        # 4.13: bộ điều phối agv_executive — mission chạy qua executive khi nó sống, quyền LOCAL và robot ở AUTO
        self._exec_run = False                 # mission hiện tại đang do executive chạy
        self._exec_order: dict | None = None
        self._exec_mirror: ExecMirror | None = None
        self._exec_parked = False                 # 5.1: chuyến đang gác để xe đi sạc
        self._park_idle_t = 0.0
        self._exec_pending: str | None = None  # order_id chưa nhận được ack / state
        self._exec_step = 0
        self._exec_seen = 0.0                  # lần cuối nhận /agv/mission/state
        self._charge_status: dict | None = None   # 4.17: /agv/charge/status mới nhất
        self._charge_seen = 0.0
        self._charge_stations_sent = None
        self._exec_ms: dict = {}
        self._exec_mode: str | None = None
        self._tele = {"on": False, "t0": 0.0, "ask": 0.0, "say": {}}     # 5.1.2: lái tay
        self._auto_wait = None                                         # (việc làm khi đã về AUTO, hạn chót, việc làm khi hỏng)
        self._mode_why = ""
        self._exec_authority: str | None = None
        self._acs_state: str | None = None
        self._acs_seen = 0.0; self._acs_shown = None
        self._standalone: dict = {}

        # [D] Stuck-handling state
        self._mission_stuck: bool = False
        self._stuck_wp_idx:  int = -1

        # [E] Auto/Manual: False = Auto (mặc định), True = Manual.
        # Đồng bộ với toggle trên RoutesPage qua mode_changed signal.
        self._manual_mode: bool = False
        self._goal_seq = 0          # 4.27.2: goal mới thay goal cũ (điểm đi qua) -> bỏ kết quả / feedback của goal cũ
        self._robot_speed = 0.0
        # Hành động đang chờ operator bấm "bước kế" trong Manual mode:
        # ("task", idx) = đang chờ chạy Task tại WP idx (hoặc xác nhận
        #                  nếu WP không có task).
        # ("move", idx) = task của WP idx đã xong; khi bấm sẽ đánh dấu
        #                  WP idx DONE rồi chuyển sang WP kế tiếp.
        # ("move_after_skip", idx) = WP lỗi đã được bỏ qua và mission_idx
        #                  đã trỏ tới WP kế; khi bấm chỉ gửi goal WP kế.
        self._manual_pending_action: tuple[str, int] | None = None

        self._last_x   = 0.0
        self._last_y   = 0.0
        self._last_yaw = 0.0
        self._odom_x   = 0.0
        self._odom_y   = 0.0
        self._odom_yaw = 0.0

        self._current_page_idx = None
        self._nav_launcher     = ManagedLaunch(
            "Navigation", NAV_CMD, kill_patterns=NAV_KILL_PATTERNS,
            log_path=os.path.expanduser("~/.agv_hmi/logs/navigation.log"))          # 5.0: Nav2 không lên thì còn chỗ xem lý do

        # 4.7.0: sidebar / focus mode state
        self._focus_mode = False
        self._focus_collapsed: list = []

        self._build()
        self._wire()
        self._init_ui_extras()

        # FIX threading: connect signal nội bộ — Qt tự dùng
        # QueuedConnection khi emit từ thread khác main thread.
        self._nav_result_signal.connect(self._on_wp_result)
        self._nav_feedback_signal.connect(self._on_feedback)

        self._sidebar.switch(Sidebar.IDX_HOME)
        self.apply_touch_mode(bool(prefs.get("operator_kiosk")))
        self._soft_stop = False
        self._call_t = QTimer(self); self._call_t.setInterval(12000); self._call_t.timeout.connect(self._call_horn); self._call_left = 0
        self._mes = MesFeed(); self._mes.configure(prefs.get("mes")); self._settings.set_live(mes=self._mes)
        self._st_timer = QTimer(self); self._st_timer.setInterval(300); self._st_timer.timeout.connect(self._refresh_status); self._st_timer.start()
        self._refresh_home_routes(); self._refresh_status()

        self._housekeeping_timer = QTimer(self)
        self._housekeeping_timer.timeout.connect(self._housekeeping)
        self._housekeeping_timer.start(1000)
        QTimer.singleShot(2500, self.publish_saved_safety_config)
        QTimer.singleShot(3000, self._charge_startup_publish)
        audit_log.audit("app_start")
        from agv_hmi.ui import mission_logger
        n = mission_logger.prune(int(prefs.get("log_keep_days") or 0))
        if n:
            audit_log.audit("prune_trip_log", str(n))

    # ── Build ────────────────────────────────────────────────────────

    def _build(self):
        central = QWidget(); central.setObjectName("V5Bg"); central.setAttribute(Qt.WidgetAttribute.WA_StyledBackground, True)
        self.setCentralWidget(central)
        root = QVBoxLayout(central)
        root.setContentsMargins(0, 0, 0, 0); root.setSpacing(0)

        self._titlebar = TitleBar(self, self._level)
        root.addWidget(self._titlebar)

        self._estop_banner = QLabel(tr("estop_banner"))
        self._estop_banner.setAlignment(Qt.AlignmentFlag.AlignCenter)
        self._estop_banner.setStyleSheet(
            "background:#B62324;color:white;font-size:15px;font-weight:800;padding:8px;")
        self._estop_banner.setVisible(False)
        self._estop_banner.setMaximumHeight(0)                 # 5.0: thanh trạng thái đỏ đã báo, giữ nhãn cho mã cũ
        root.addWidget(self._estop_banner)

        # 4.13: quyền điều phối / tự chủ khi mất ACS
        self._auth_banner = AuthorityBanner()
        self._auth_banner.take_local.connect(self._banner_take_local)
        self._auth_banner.isolate.connect(self._banner_isolate)
        self._auth_banner.handback.connect(self._banner_handback)
        self._auth_banner.set_auto.connect(self._banner_set_auto)
        self._auth_banner.give_acs.connect(lambda: self.control.give())           # 5.5.6
        root.addWidget(self._auth_banner)

        # 4.17: tự về sạc khi pin yếu
        self._charge_banner = ChargeBanner()
        self._charge_banner.cancel_requested.connect(lambda: self.charge_ctl_signal.emit(json.dumps({"cmd": "cancel"})))
        self._charge_banner.reset_requested.connect(lambda: self.charge_ctl_signal.emit(json.dumps({"cmd": "reset"})))
        root.addWidget(self._charge_banner)

        # 4.9.0: progress of a running mission while another page is open
        self._mission_bar = QWidget()
        self._mission_bar.setObjectName("MissionBar")
        self._mission_bar.setAttribute(Qt.WidgetAttribute.WA_StyledBackground, True)
        mb = QHBoxLayout(self._mission_bar)
        mb.setContentsMargins(14, 6, 14, 6); mb.setSpacing(8)
        self._mission_bar_lbl = QLabel()
        self._mission_bar_lbl.setStyleSheet("font-weight:700;font-size:15px;")
        self._mission_bar_ok = QPushButton(); self._mission_bar_view = QPushButton(); self._mission_bar_stop = QPushButton()
        self._mission_bar_stop.setObjectName("BtnDanger")
        for b in (self._mission_bar_ok, self._mission_bar_view, self._mission_bar_stop):
            b.setFixedHeight(40)
        self._mission_bar_ok.clicked.connect(self._confirm_task_continue)
        self._mission_bar_view.clicked.connect(self._mission_bar_goto)
        self._mission_bar_stop.clicked.connect(self._mission_bar_stop_clicked)
        mb.addWidget(self._mission_bar_lbl, 1)
        for b in (self._mission_bar_ok, self._mission_bar_view, self._mission_bar_stop):
            mb.addWidget(b)
        self._mission_bar.setVisible(False)
        root.addWidget(self._mission_bar)
        self._mission_bar_state = ""

        body = QWidget()
        body_lay = QHBoxLayout(body)
        body_lay.setContentsMargins(0, 0, 0, 0); body_lay.setSpacing(0)

        self._sidebar = Sidebar(role=self._role)
        body_lay.addWidget(self._sidebar)

        self._pages    = AnimatedStack()
        self._home     = HomePage()
        self._mapping  = MappingPage()
        self._nav      = NavigationPage(role=self._role)
        self._nav.acs_propose_signal.connect(
            lambda d: self.acs_proposal_signal.emit(json.dumps(d, ensure_ascii=False)))   # 4.19
        self._nav.dock_teach_signal.connect(self.dock_cmd_signal.emit)                      # 4.23
        self._stn_run = StationRun(self.dock_cmd_signal.emit, lambda: self.dock_prog.problem, parent=self)      # 5.5
        self._nav.dock_needed.connect(self.dock_prog.want); self._nav.dock_problem_fn = lambda: self.dock_prog.problem
        self._nav.profile_fn = lambda: self._safety.active_profile()
        self._nav.leave_rack.connect(self._leave_rack)                                      # 5.5.1
        self._routes   = RoutesPage(role=self._role)
        self._conveyor = ConveyorPage()
        self._maplib   = MapLibraryPage()
        self._fleet    = FleetPage()
        self._safety   = SafetyPage()
        self._forklift = ForkliftPage()
        self._settings = SettingsPage(role=self._role, theme_mgr=self._theme_mgr, level=self._level,
                                      embeds={"safety": self._safety, "forklift": self._forklift, "fleet": self._fleet.control})
        self._alarm_page = AlarmCenterPage(self.alarms)
        self._diag     = DiagnosticsPage(self.health)
        self._reports  = ReportsPage(role=self._role)
        self._stations = StationsPage()
        self._schedule = SchedulePage()

        for p in (self._home, self._mapping, self._nav, self._routes,
                  self._conveyor, self._maplib, self._settings, self._fleet,
                  self._alarm_page, self._diag, self._reports,
                  self._stations, self._schedule, QWidget(), QWidget()):         # 13, 14 nằm trong Cài đặt
            self._pages.addWidget(p)

        content = QWidget()
        content_lay = QVBoxLayout(content)
        content_lay.setContentsMargins(0, 0, 0, 0); content_lay.setSpacing(0)
        self._subtabs = SubTabBar()
        content_lay.addWidget(self._subtabs)
        content_lay.addWidget(self._pages, 1)
        body_lay.addWidget(content, 1)
        root.addWidget(body)
        self._last_sub: dict[int, int] = {}        # main tab -> sub-page used last

        self._toasts = ToastManager(central)

        self._dashboard = DashboardWidget()
        self._reports.add_dashboard(self._dashboard)                   # 5.0: số liệu trong ngày nằm ở Chuyến đã chạy
        # bảng người vận hành (4.26) nay là cột phải của Trang chủ
        self._op_panel = self._home.side
        self._op_panel.action_requested.connect(self._operator_action)
        self._op_panel.set_pose_requested.connect(self._operator_set_pose)
        self._op_panel.incident_requested.connect(self._operator_report)
        self._op_panel.run_route.connect(self._run_from_home)
        self._op_panel.all_routes.connect(lambda: self._sidebar.switch(Sidebar.IDX_ROUTES))
        self._op_panel.cancel_mission.connect(self._cancel_from_home)
        self._op_panel.go_charge.connect(lambda: self._stations._goto_charge())
        self._op_panel.stuck_action.connect(self._stuck_from_home)
        self._op_panel.motor_on.connect(lambda: self.motor_enable_signal.emit(True))
        self._op_panel.call_stop.connect(self._call_stop)
        self._home.conveyor_clicked.connect(lambda: self._sidebar.switch(Sidebar.IDX_CONVEYOR))
        self._grips = EdgeResizer(self)
        self._apply_belts(self._safety.active_profile())
        self._apply_robot_profile(self._safety.active_profile())
        self._nav.set_robot_type(self._safety.active_profile().get("robot_type", "agv"))

    # ── Wire ─────────────────────────────────────────────────────────

    def _wire(self):
        self._titlebar.minimize_clicked.connect(self.showMinimized)
        self._titlebar.maximize_clicked.connect(self._toggle_maximize)
        self._titlebar.close_clicked.connect(self._ask_close)
        if hasattr(self._titlebar, "language_changed"):
            self._titlebar.language_changed.connect(
                lambda _: self._retranslate_all())

        self._titlebar.fullscreen_clicked.connect(lambda: self.set_fullscreen(not self.isFullScreen()))
        self._titlebar.switch_user_clicked.connect(self._on_switch_user_clicked)
        self._titlebar.motor_clicked.connect(self._motor_dialog)
        self._titlebar.estop_clicked.connect(self._on_soft_estop)
        self._titlebar.safety_chip_clicked.connect(
            lambda: self._sidebar.switch(Sidebar.IDX_SAFETY if self._role == "engineer" else Sidebar.IDX_HOME))
        self._titlebar.nav_chip_clicked.connect(lambda: self._sidebar.switch(Sidebar.IDX_NAV))
        self._titlebar.fleet_chip_clicked.connect(lambda: self._sidebar.switch(Sidebar.IDX_FLEET))
        self._battery_dlg = None                                                             # 4.30
        self._titlebar.battery_clicked.connect(self._open_battery)
        self._titlebar.plc_chip_clicked.connect(self._open_plc)                              # 4.29
        tab = self._diag.plc_tab
        tab.set_context(self._plc_test_context)
        tab.stop_all.connect(self.plc_stop_all_signal)
        tab.conveyor_cmd.connect(self._on_plc_test_cmd)
        tab.light_test.connect(self._on_plc_light_test)
        self._plc_timer = QTimer(self); self._plc_timer.timeout.connect(self._plc_watch); self._plc_timer.timeout.connect(self._battery_watch); self._plc_timer.start(500)
        self._titlebar.mission_chip_clicked.connect(
            lambda: self._mission_bar_goto() if self._mission_running else self._sidebar.switch(Sidebar.IDX_ROUTES))
        self._titlebar.alarms_clicked.connect(
            lambda: self._sidebar.switch(Sidebar.IDX_ALARMS))
        self._safety.profile_applied.connect(self._on_profile_applied)

        # 4.8.0: Engineer can switch the safety zones off while teleoperating (joystick / gamepad).
        # The switch is only a request that is re-sent every 200 ms; the ROS node drops it after <= 2 s.
        OVERRIDE.set(False)
        for pg in (self._mapping, self._nav, self._routes):
            js = getattr(pg, "_joystick", None)
            if js is not None:
                js.set_engineer(self._role == "engineer")
        # 4.11.0: Fleet control (start fleet / connect this robot from the HMI)
        self._fleet.control.set_engineer(self._role == "engineer")
        self._fleet.control.robot_id_changed.connect(self.fleet_robot_id_signal.emit)
        self._fleet.control.status_changed.connect(self._titlebar.set_fleet_chip)
        QTimer.singleShot(3000, self._fleet.control.auto_start)
        self._settings.accel_box.motion_profile_changed.connect(self._on_motion_profile)     # 4.27
        self._override_timer = QTimer(self)
        self._override_timer.setInterval(200)
        self._override_timer.timeout.connect(self._refresh_override)
        OVERRIDE.changed.connect(self._on_override_changed)
        self._forklift.command_requested.connect(self.forklift_cmd_signal)
        self._forklift.params_save_requested.connect(self._safety.apply_external)
        self._stations.set_pose_requested.connect(self.pose_estimate_signal)
        self._stations.goto_requested.connect(self._goto_station)
        self._stations.map_fn = self._active_map_path
        self._stations.changed.connect(lambda: self._publish_charge_stations(force=True))
        self._settings.charge_now.connect(self._stations._goto_charge)
        self._schedule.run_queue_requested.connect(lambda: self._try_run_queue(manual=True))
        self._settings.gamepad_changed.connect(self.gamepad_config_signal)       # 5.2
        self._settings.busy_fn = lambda: bool(self._mission_running or (self._exec_alive() and (self._exec_ms or {}).get("state") in (1, 3)))
        self._settings.acs_wanted.connect(lambda: (self.acs_prog.want(), self._acs_watch()))      # 5.5.3
        from agv_hmi.ui.live_map import LiveMap
        self.live_map = LiveMap(self); self.live_map.changed.connect(self._on_live_map)      # 5.5.5: đi thang máy thì bản đồ đổi mà HMI không ra lệnh
        from agv_hmi.ui.control_desk import ControlDesk
        self.control = ControlDesk(self); self._settings.jobs_toggled.connect(lambda on: (self.control.set_on(on), self._acs_watch(), self._settings.show_jobs_on()))      # 5.5.6
        self.acs_share = sh = AcsShare(self); sh.route_out.connect(self.acs_proposal_signal.emit)          # 5.5.4: gửi bản đồ + lộ trình lên ACS
        self.acs_commands = AcsCommands(self, self._user_name)                                        # 5.5.4: lệnh từ ACS
        self._routes.acs_tag_fn, self._maplib.acs_tag_fn = sh.route_tag, sh.map_tag
        self._routes.share_signal.connect(sh.share_route); self._maplib.share_clicked.connect(sh.share_map); self._nav.share_saved.connect(self._save_and_share)
        sh.changed.connect(self._routes.refresh_acs); sh.changed.connect(self._maplib.refresh_acs)
        self._settings.touch_mode_changed.connect(self.apply_touch_mode)
        self._settings.fullscreen_changed.connect(self.set_fullscreen)
        self._settings.toast.connect(lambda t, k: self._toasts.show_toast(t, k))
        self._settings.open_page.connect(self._open_from_settings)
        self._settings.mes_changed.connect(lambda m: self._mes.configure(m))
        self._fleet.control.status_changed.connect(lambda lv, tx: self._settings.set_live(fleet=(lv, tx)))
        self._settings.charge_box.apply_requested.connect(self._on_charge_apply)
        self.alarms.changed.connect(self._on_alarms_changed)
        self.alarms.raised.connect(self._on_alarm_raised)
        self.alarms.raised.connect(self._diag.on_alarm)

        self._sidebar.page_changed.connect(self._switch_page)
        self._sidebar.main_clicked.connect(self._on_main_clicked)
        self._subtabs.page_requested.connect(self._sidebar.switch)
        self._sidebar.retranslate_requested.connect(self._retranslate_all)
        self._sidebar.toggle_requested.connect(self.toggle_sidebar)
        self._titlebar.menu_clicked.connect(self.toggle_sidebar)
        self._titlebar.focus_clicked.connect(self.toggle_focus_mode)

        self._home.connection_toggle.connect(self._on_connection_toggle)
        self._home.motor_enable_requested.connect(self.motor_enable_signal)
        # [NEW] Nút đổi người vận hành trên Home
        self._home.switch_user_requested.connect(self._on_switch_user_clicked)

        self._mapping.velocity_signal.connect(self._teleop)
        self._mapping.save_map_requested.connect(self._do_save_map)
        self._mapping.nav_running_fn = self._nav_launcher.is_running              # 4.26.1
        self._mapping.mapping_started.connect(self._on_slam_started)
        self._mapping.mapping_stopped.connect(self._on_slam_stopped)

        self._nav.velocity_signal.connect(self._teleop)
        self._nav.pose_estimate_signal.connect(self.pose_estimate_signal)
        self._nav.run_mission_signal.connect(self._run_navigation_mission)
        self._nav.stop_signal.connect(self._stop_mission)
        self._nav.standalone_sync_signal.connect(self.standalone_program_signal)
        self._nav.standalone_ctl_signal.connect(self.standalone_ctl_signal)
        self._nav.pause_signal.connect(self._pause_mission)
        self._nav.resume_signal.connect(self._resume_mission)
        self._nav.save_route_signal.connect(self._save_route)
        self._nav.nav_launch_toggle_signal.connect(self._toggle_nav_launch)

        self._routes.run_route_signal.connect(self._run_route_from_list)
        self._routes.pause_signal.connect(self._pause_mission)
        self._routes.resume_signal.connect(self._resume_mission)
        self._routes.stop_signal.connect(self._stop_mission)

        # [+] Joystick và Pose Estimate từ RoutesPage v2.3
        self._routes.velocity_signal.connect(self._teleop)
        self._routes.pose_estimate_signal.connect(self.pose_estimate_signal)

        if hasattr(self._routes, "confirm_signal"):
            self._routes.confirm_signal.connect(self._confirm_task_continue)
        if hasattr(self._routes, "edit_route_signal"):
            self._routes.edit_route_signal.connect(self._edit_route)

        # [E] Auto/Manual mode + bước tiếp theo trong Manual
        self._routes.mode_changed.connect(self._on_mode_changed)
        self._routes.manual_continue_signal.connect(self._on_manual_continue)
        self._routes.wp_progress_signal.connect(self._on_wp_progress)

        # [D] Stuck-handling: Thử lại / Bỏ qua / Huỷ
        self._routes.retry_wp_signal.connect(self._on_retry_wp)
        self._routes.skip_wp_signal.connect(self._on_skip_wp)
        self._routes.cancel_stuck_signal.connect(self._on_cancel_stuck)

        self._conveyor.conveyor_cmd.connect(self._on_conveyor_cmd)
        self._maplib.map_selected.connect(self._load_map_to_nav)

        # Ngôn ngữ đổi trong Settings: apply ngay cho toàn bộ MainWindow.
        self._settings.language_changed.connect(
            lambda _code: self._retranslate_all())

    # ── Page switch ───────────────────────────────────────────────────

    def _on_main_clicked(self, main_idx: int):
        """A main tab was pressed: another group -> its last sub-page; the same group -> its overview page."""
        self._sidebar.switch(NG.target_for_main_click(
            main_idx, self._current_page_idx, self._last_sub, self._role))

    def _switch_page(self, idx: int):
        old_idx = self._current_page_idx
        if (idx == Sidebar.IDX_MAPPING and old_idx is not None and old_idx != idx
                and self._mission_running):
            ans = QMessageBox.question(
                self, tr("mb_mapping_title"), tr("mb_mapping_warn"),
                QMessageBox.StandardButton.Yes | QMessageBox.StandardButton.No,
                QMessageBox.StandardButton.No)
            if ans != QMessageBox.StandardButton.Yes:
                self._sidebar.switch(old_idx)          # stay where we were (the mission keeps running)
                return
            self._stop_mission()
        if old_idx is not None and old_idx != idx:
            self._cleanup_leaving_page(old_idx, idx)

        self._current_page_idx = idx
        if idx in NG.IN_SETTINGS:                                       # 5.0
            self._settings.open("safe" if idx == Sidebar.IDX_SAFETY else "ctl.fork")
        self._pages.setCurrentIndex(Sidebar.IDX_SETTINGS if idx in NG.IN_SETTINGS else idx)
        main = NG.group_main(idx)
        self._last_sub[main] = idx
        self._subtabs.set_group(NG.subpages(main, self._role), idx)
        if self._focus_mode:
            self._focus_collapsed += collapse_panels(
                self._pages.currentWidget(), True, animate=False)
        self._update_mission_bar()
        if idx == Sidebar.IDX_HOME: self._refresh_home_routes()
        if idx == Sidebar.IDX_ROUTES: self._routes.refresh()
        if idx == Sidebar.IDX_MAPLIB: self._maplib.refresh()
        if idx == Sidebar.IDX_FLEET:
            try:
                self._fleet.refresh_registered_maps()
            except Exception:
                pass

    def _cleanup_leaving_page(self, old_idx: int, new_idx: int):
        """Cleanup resources when changing pages.

        4.9.0: a running mission is a BACKGROUND task. Leaving Navigation / Routes / Fleet for any other
        page no longer stops it (the state machine lives in MainWindow, not in the page). A banner under
        the title bar shows its progress on the other pages. The only page that would break a mission is
        Mapping (SLAM and Nav2 fight over /map and the map->odom transform): _switch_page asks first.
        """
        if old_idx == Sidebar.IDX_MAPPING and NG.group_main(new_idx) != Sidebar.IDX_MAPPING:
            # leaving the Mapping tab stops SLAM; the Map library sub-tab belongs to it and keeps it running
            try:
                self._mapping.cleanup()
            except Exception:
                pass

    # ── Nav2 launch control ────────────────────────────────────────────

    def _toggle_nav_launch(self, start: bool):
        """
        Bật/tắt NAV2 từ nút trên Navigation screen.

        Nếu Navigation đã chọn map hợp lệ:
            start navigation.launch.py với map:=<map đang chọn>

        Nếu chưa chọn map:
            start navigation.launch.py KHÔNG truyền map:=...
            => navigation.launch.py tự dùng default my_map.yaml.
        """
        if start:
            map_path = getattr(self._nav, "_selected_map_path", "") or ""
            ok, msg = self._ensure_nav_running(map_path)
            try:
                self._nav.set_nav_launch_running(ok, msg)
            except Exception:
                pass
            self._sidebar.set_ros_status(msg, ok=ok)
        else:
            self._stop_nav_launch()

    def _ensure_nav_running(self, map_path: str = "") -> tuple[bool, str]:
        """
        Đảm bảo navigation.launch.py đang chạy với đúng map.

        map_path rỗng:
            chạy navigation.launch.py không truyền map:=...
            => launch file dùng default my_map.yaml.

        map_path có giá trị:
            chạy navigation.launch.py map:=<map_path>.

        Nếu Nav2 đang chạy với cùng extra_args thì giữ nguyên.
        Nếu Nav2 đang chạy với extra_args khác thì stop() rồi start() lại.
        """
        raw_map_path = str(map_path or "").strip()
        extra_args: list[str] = []
        display_map = T("map mặc định")

        if raw_map_path:
            mp = self._normalize_map_path(raw_map_path)
            if not mp or not os.path.exists(mp):
                return False, T("Map không tồn tại: {}", mp)
            extra_args = [f"map:={mp}"]
            display_map = os.path.basename(mp)

        cnt = getattr(self, "safety_count_fn", None)             # 5.1: đếm trước khi tắt Nav2 cũ
        own = self._nav_launcher.is_running() and "safety:=false" not in (getattr(self._nav_launcher, "current_extra_args", None) or [])
        safety = NR.safety_args(cnt(), own) if cnt is not None else []

        if self._nav_launcher.is_running() and getattr(self, "_nav_dirty", False) \
                and not self._mapping._launcher.is_running():
            # 4.26.1: SLAM đã chạy cùng Nav2 -> AMCL/costmap đang giữ map SLAM: khởi động lại cho sạch
            self._sidebar.set_ros_status(T("SLAM đã chạy trong lúc NAV bật — đang khởi động lại Nav2 để nạp lại map..."),
                                         ok=True)
            self._nav_launcher.stop()
            self._ops425.reset_session()
        if self._nav_launcher.is_running():
            current_args = getattr(self._nav_launcher, "current_extra_args", [])
            if NR.same_map(current_args, extra_args):
                return True, T("Nav2 đang chạy đúng {}", display_map)

            self._sidebar.set_ros_status(
                T("Map thay đổi — đang khởi động lại Nav2..."), ok=True)
            self._nav_launcher.stop()

        fn = getattr(self, "nav_runtime_fn", None)               # 4.32: giờ thật / giờ mô phỏng, có bộ phân xử lệnh hay không
        if fn is not None:
            extra_args = extra_args + list(fn())
            if self.modes_alive_fn() and not NR.mux_params_file(1):      # 5.5.3: hai nơi cùng phát /cmd_vel, xe nhích rồi đứng
                self._toasts.show_toast(T("Chưa sinh cấu hình cho mode_manager, xe sẽ chạy giật hoặc đứng yên. Chạy: ros2 run agv_config agv_config generate {}, rồi mở lại Nav2.", ACSP.robot_id()), "error", 12000)
        extra_args = extra_args + safety
        try:
            ok, msg = self._nav_launcher.start(extra_args=extra_args)
        except TypeError as e:
            # Báo lỗi rõ khi runtime vẫn đang import process_manager.py cũ.
            return False, (
                T("process_manager.py đang là bản cũ, ManagedLaunch.start() chưa hỗ trợ extra_args: {}", e)
            )

        if ok:
            msg = T("Nav2 đã chạy với {}", display_map)
            self._nav_dirty = False
        return ok, msg

    def _run_navigation_mission(self, wps: list[dict], map_path: str | None = None):
        """
        Chạy waypoint từ Navigation screen.
        Trước khi gửi goal, đảm bảo Nav2/RViz dùng đúng map đang chọn
        trong Navigation. Nếu chưa chọn map thì dùng map mặc định.

        [D][E] mission_source = "navigation" — Stuck-handling và
        Auto/Manual KHÔNG áp dụng cho luồng này, giữ nguyên hành vi cũ.
        """
        self._mission_source = "navigation"
        if self.control.hold(lambda: self._run_navigation_mission(wps, map_path), lambda: self._nav.set_mission_running(False)):
            return
        if not self._robot_type_ok(wps):
            return
        if not self._preflight():
            return
        if map_path is None:
            map_path = getattr(self._nav, "_selected_map_path", "") or ""
        ok, msg = self._ensure_nav_running(map_path)
        try:
            self._nav.set_nav_launch_running(ok, msg)
        except Exception:
            pass
        self._sidebar.set_ros_status(msg, ok=ok)

        if not ok:
            try:
                self._nav.set_status(msg)
            except Exception:
                pass
            return

        token = self._new_mission_token()
        self._cancel_mission_timers()
        self._clear_route_confirm()
        self._cancel_reason = None
        self._stop_nav_retry()

        try:
            self._nav.set_status(T("Đang chờ Nav2 action server sẵn sàng..."))
        except Exception:
            pass

        self._start_nav_retry(wps, token, max_attempts=60)

    def _on_slam_stopped(self):
        self._sidebar.set_ros_status(T("SLAM đã dừng"), ok=False)
        self._ops425.mapping_active = False

    def _on_slam_started(self):
        """4.26.1: SLAM phát /map + map->odom mới: AMCL và costmap của Nav2 đang chạy sẽ chuyển sang map SLAM.
        Đánh dấu để lần chạy route sau KHỞI ĐỘNG LẠI Nav2 (nạp lại đúng map, AMCL xin vị trí lại)."""
        self._sidebar.set_ros_status(T("SLAM đang chạy..."), ok=True)
        if self._nav_launcher.is_running():
            self._nav_dirty = True
        self._ops425.mapping_active = True

    def _stop_nav_launch(self):
        if getattr(self._mapping, "shares_nav_nodes", False) and self._mapping._launcher.is_running():
            # Mapping đang dùng ekf / laser_merger (và safety_monitor) của navigation.launch.py
            msg = T("Mapping đang dùng ekf, lidar gộp và lớp an toàn của NAV: dừng Mapping trước rồi mới tắt NAV.")
            self._toasts.show_toast(msg, "warn", 7000)
            try:
                self._nav.set_nav_launch_running(True, msg)
            except Exception:
                pass
            return
        ok, msg = self._nav_launcher.stop()
        try:
            self._nav.set_nav_launch_running(False, msg)
        except Exception:
            pass
        self._sidebar.set_ros_status(msg, ok=False)
        self.velocity_signal.emit(0.0, 0.0)

    def shutdown_processes(self):
        """Dừng mission, Mapping và Nav2 đúng một lần."""
        if self._shutdown_done:
            return
        self._shutdown_done = True

        try:
            self.gamepad_prog.stop()                                     # 5.2.1
        except Exception as e:
            print(f"[Shutdown] Gamepad stop failed: {e}")

        try:
            self.control.jobs.stop()                                     # 5.5.6: trước Nav2, để xe dừng có thứ tự
            self.battery_prog.stop()                                     # 5.4.1
            self.dock_prog.stop()                                        # 5.5
            self.acs_prog.stop()                                         # 5.5.3
        except Exception as e:
            print(f"[Shutdown] Battery stop failed: {e}")

        try:
            self._stop_mission()
        except Exception as e:
            print(f"[Shutdown] Stop mission failed: {e}")

        try:
            self._mapping.cleanup()
        except Exception as e:
            print(f"[Shutdown] Mapping cleanup failed: {e}")

        try:
            self._diag.shutdown()
        except Exception as e:
            print(f"[Shutdown] Diagnostics cleanup failed: {e}")

        try:
            self._stop_nav_launch()
        except Exception as e:
            print(f"[Shutdown] Nav2 cleanup failed: {e}")

    # ── ROS → UI ─────────────────────────────────────────────────────

    def on_mapping_pose_update(self, x: float, y: float, yaw: float):
        self._mapping.update_pose(x, y, yaw)
        self._nav.set_map_pose(x, y, yaw)                          # 5.5: TF map -> xe, mới hơn /amcl_pose
        self._mapping.update_pose_on_map(x, y, yaw)

    def on_pose_update(self, x: float, y: float, yaw: float):
        self._last_x = x; self._last_y = y; self._last_yaw = yaw
        self._ops425.on_pose(x, y, yaw)                           # 4.25: nhớ vị trí cuối khi định vị tốt
        self._stations.set_current_pose(x, y, yaw)
        self._home.set_pose(x, y)
        self._nav.update_pose_on_map(x, y, yaw)
        self._routes.update_pose(x, y, yaw)
        self._sidebar.set_ros_status(tr("status_amcl"), ok=True)

    def on_odom_update(self, x: float, y: float, yaw: float):
        self._odom_x = x; self._odom_y = y; self._odom_yaw = yaw
        self._nav.update_pose(x, y, yaw)

    def on_odom_twist_update(self, linear: float, angular: float):
        self._robot_speed = float(linear)
        self._odom_twist = (float(linear), float(angular), _time.monotonic())                 # 4.29
        self._routes.update_velocity(linear, angular)
        self._diag.feed_odom_twist(linear, angular)
        self._dashboard.set_speed(linear, angular)
        self._home.set_speed(linear, angular)

    def on_map_update(self, msg):
        self.live_map.on_grid(msg)                             # 5.5.5
        self._map_msg = msg                                    # 4.28: kiểm làn cắt qua vật cản trước khi chạy
        self._mapping.update_map(msg)
        if not self._nav._selected_map_path:
            self._nav.update_map(msg)
        # Fleet phải dùng cùng metadata /map với AMCL và Nav2.
        if hasattr(self, "_fleet"):
            try:
                self._fleet.update_map_info(msg)
            except Exception as exc:
                print(
                    f"[MainWindow] Không chuyển được /map info sang Fleet: {exc}"
                )

    def on_scan_update(self, world_pts):
        self._mapping.update_scan(world_pts)
        self._nav.update_scan(world_pts)
        self._routes.update_scan(world_pts)

    def on_battery_update(self, pct: int):
        """pct < 0 = không biết (chưa có hoặc mất dữ liệu pin): hiện "—", không giữ số cũ."""
        bat = self._diag.battery_view.live()
        self._titlebar.set_battery(pct, bool(bat and bat["charging"]))
        self.health.battery_pct = int(pct) if pct >= 0 else None
        self._dashboard.set_battery(int(pct))
        self.alarms.set_condition("battery.low", 0 <= pct < 15, "warn", tr("al_battery", pct), "Battery")

    def on_battery_state(self, d: dict):
        """4.30: /agv/battery"""
        self._diag.battery_view.feed_battery(d)
        self.on_battery_update(-1 if d["pct"] is None else d["pct"])

    def on_bms_state(self, d: dict):
        """4.30: /agv/bms/state"""
        view = self._diag.battery_view; view.feed_bms(d)
        b = view.live()
        if b is not None and b is not view.bat:                              # 5.4.1: không có battery_monitor, lấy thẳng từ BMU
            self.on_battery_update(-1 if b["pct"] is None else b["pct"])
        active = {k: (t, lv) for k, t, lv in battery_view.status_items(d["status_bits"] if d["online"] else 0)}
        for k in battery_view.ALL_STATUS:
            text, lv = active.get(k, ("", "warn"))
            self.alarms.set_condition(f"battery.{k}", k in active, lv, text, "Battery")

    def _acs_watch(self):
        """5.5.3: mở / tắt chương trình nối ACS và cho biết vì sao chưa nối được."""
        self.control.tick()                                          # 5.5.6
        self.acs_prog.tick(); on, st = ACSP.enabled(), self._acs_effective()
        if st == "lost" and _time.monotonic() - self._acs_seen > 6.0 and (not on or not self.acs_prog.running()):
            st = self._acs_state = None                              # chương trình nối đã tắt hẳn, không còn là "mất kết nối"
        if st != self._acs_shown:
            self._acs_shown = st; self._titlebar.set_acs(st); self._refresh_banner()
        self._settings.set_live(acs=st, acs_note=ACSP.note(on, self.acs_prog.problem, st, self._acs_reason, self._exec_alive(), bool(self.modes_alive_fn())), jobs_note=self.control.note())

    def _battery_watch(self):
        view = self._diag.battery_view
        self.dock_prog.tick()                                                                                        # 5.5
        self._acs_watch()                                                                                            # 5.5.3
        self.battery_prog.tick(); view.own, view.program = self.battery_prog.running(), self.battery_prog.problem   # 5.4.1
        lost = view.lost()
        self.alarms.set_condition("battery.lost", lost, "error", T("Mất dữ liệu pin"), "Battery")
        if lost and self.health.battery_pct is not None:
            self.on_battery_update(-1)

    def _open_battery(self):
        if self._battery_dlg is None:
            self._battery_dlg = BatteryDialog(self._diag.battery_view, self)
        self._battery_dlg.setWindowTitle(T("Pin"))
        self._battery_dlg.panel.retranslate()
        self._battery_dlg.show(); self._battery_dlg.raise_()

    def on_connection_update(self, state: str):
        self._titlebar.set_connection(state); self._ros_state = state
        self.health.ros_online = (state != "offline")
        self.alarms.set_condition("ros.offline", state == "offline", "error", tr("al_ros"), "ROS")
        self._home.update_connection(state)
        self._sidebar.set_ros_status(
            tr(f"status_{state}"), ok=(state != "offline"))

    def on_agv_status_update(self, moving: bool):
        self._home.update_agv_status(moving)

    def on_conveyor_cargo_update(self, belt_id: int, has_cargo: bool):
        self._home.update_conveyor_cargo(belt_id, has_cargo)
        self._conveyor.update_cargo(belt_id + 1, has_cargo)
        self._dashboard.diagram.set_cargo(belt_id + 1, has_cargo)   # signal is 0-based

    def on_sensor_update(self, sensor_id: int, on: bool):
        self._conveyor.update_sensor(sensor_id, on)
        self._dashboard.diagram.set_sensor(sensor_id, on)

    def on_bumper_update(self, side: str, triggered: bool):
        self._routes.update_bumper(side, triggered)
        self._bumpers[side] = bool(triggered); self._home.view.set_bumper(side, triggered)
        self._dashboard.diagram.set_bumper(side, triggered)
        self.alarms.set_condition(
            f"bumper.{side}", triggered, "error",
            tr("al_bumper", tr("side_left") if side == "left" else tr("side_right")), "Bumper")

    def on_plc_connection_update(self, state: str):
        self._home.update_plc_connection(state)
        online = (state == "online")
        self.health.set_plc(online)
        self.alarms.set_condition("plc.offline", not online, "error", tr("al_plc_offline"), "PLC")

    def on_estop_update(self, active: bool):
        self._home.update_estop(active)
        self.health.estop = bool(active)
        self.alarms.set_condition("estop", active, "critical", tr("al_estop"), "E-stop")
        self._estop_banner.setVisible(bool(active))
        if active and not self._estop_active:
            audit_log.audit("estop_pressed")
            self._abort_fork_wait(send_stop=True)
            if self._mission_running:
                self._stop_mission("cancelled")
                self._toasts.show_toast(tr("estop_mission_cancelled"), "error", 6000)
        self._estop_active = bool(active)

    def on_driver_status_update(self, payload: str):
        self._home.update_driver_status(payload)
        self.health.set_driver_payload(payload)
        d = self.health.driver
        online = bool(d.get("online"))
        try:
            faults = [int(x) for x in (d.get("fault") or [0, 0])]
        except (TypeError, ValueError):
            faults = [0, 0]
        self.alarms.set_condition("driver.offline", not online, "error", tr("al_driver_offline"), "KEYA")
        self.alarms.set_condition(
            "driver.fault", online and any(faults), "critical",
            tr("al_driver_fault", i18n_keya.text(faults, get_lang()) or "/".join(f"{c:04X}" for c in faults)), "KEYA")
        # 4.33: node tự tắt cả hai motor (một motor lỗi, hoặc mất truyền thông). Phải bấm Bật motor lại
        trip = str(d.get("trip") or "")
        self.alarms.set_condition("driver.trip", bool(trip), "critical", tr("al_driver_trip"), "KEYA")
        self.alarms.set_condition("driver.gear", online and d.get("gear_ratio") == 0, "warn", tr("al_driver_gear"), "KEYA")

    def on_motor_enable_result(self, requested: bool, success: bool, message: str):
        if message == "__no_service__" and self._exec_alive():      # 5.5.6: chạy Gazebo không có driver motor: dừng và nhả dừng qua mode_manager
            if requested:
                self.control.release(); self._soft_stop = False; self.alarms.clear_alarm("estop.soft")
            return
        self._home.motor_request_done()
        audit_log.audit("motor_enable" if requested else "motor_disable", "ok" if success else message)
        if success:
            if requested:
                self.control.release()                               # 5.5.6
                self._soft_stop = False
                self.alarms.clear_alarm("estop.soft")
            return
        detail = tr("home_motor_no_service") if message == "__no_service__" else message
        QMessageBox.warning(self, tr("home_motor"), tr("home_motor_failed", detail))

    def on_robot_status_update(self, msg: str):
        self._mapping.error_header.update_from_ros(msg)
        self._nav.error_header.update_from_ros(msg)
        self._routes.update_error(msg)

    def on_nav2_status_update(self, status_msg: str):
        level = "ok"; message = ""
        try:
            data = json.loads(status_msg or "{}")
            if isinstance(data, dict):
                level   = str(data.get("level",   "ok")).lower().strip()
                message = str(data.get("message", "")).strip()
        except Exception:
            message = str(status_msg or "").strip()
            level   = "error" if message else "ok"
        _ok = level in ("ok", "normal", "none", "0", "false")
        message = message.removeprefix("Nav2:").strip()
        # 5.1: executive đang chạy thì nó tự thử lại, hỏng thật sẽ báo kẹt. Nav2 huỷ goal cũ khi đổi goal không phải lỗi để báo người dùng
        if not _ok and self._exec_alive() and int(self._exec_ms.get("state", 0) or 0) in (1, 3, 4):
            _ok, level, message = True, "ok", ""
        self.alarms.set_condition(
            "nav2", not _ok, "warn" if level in ("warn", "warning", "1") else "error",
            tr("al_nav2", message or level), "Nav2")
        for header in (self._nav.error_header, self._routes.error_header):
            if level in ("ok", "normal", "none", "0", "false"):
                header.clear_nav2()
            elif level in ("warn", "warning", "1"):
                header.set_nav2_warning(message or T("Nav2 cảnh báo"))
            else:
                header.set_nav2_error(message or T("Nav2 lỗi"))

    # ── 4.5.0: diagnostics, safety, alarms ───────────────────────────

    def on_topic_stats(self, rates: dict):
        self._diag.update_rates(rates)
        scan = float(rates.get("/scan", 0.0))
        if scan > 0.0:
            self._scan_seen = True
            self._scan_low_ticks = 0
        elif self._scan_seen:
            self._scan_low_ticks += 1
        self.alarms.set_condition("lidar.lost", self._scan_seen and self._scan_low_ticks >= 3,
                                  "error", tr("al_lidar"), "Lidar")

    def on_loc_quality(self, payload: str):                         # 4.25
        self._ops425.on_loc_quality(payload)
        self._op_panel.set_loc_state(self.health.loc_quality_state())  # 4.26

    # ── 4.26: bảng người vận hành ─────────────────────────────────────
    def _operator_action(self, action: str):
        """Nhiệm vụ HMI tự chạy bằng bộ chạy cũ -> dùng luồng cũ; còn lại (order ACS / executive) -> executive."""
        local_old_runner = self._mission_running and not self._exec_run
        if action == "PAUSE":
            self._pause_mission() if local_old_runner else self._exec_send("PAUSE")
        elif action == "RESUME":
            self._resume_mission() if local_old_runner else self._exec_send("RESUME")
        elif action == "CONFIRM":
            if self._confirm_continue:
                self._confirm_task_continue()
            else:
                self._exec_send("CONFIRM")

    def _operator_set_pose(self):
        self._sidebar.switch(Sidebar.IDX_NAV)
        self._nav.open_pose_estimate()

    def _operator_report(self, payload: str):
        """5.0 Gọi kỹ thuật: báo ACS và kêu còi trên xe (3 phút, bấm lại để tắt)."""
        self.incident_signal.emit(payload)
        audit_log.audit("call_support", payload)
        horn = bool(prefs.get("call_horn")) and self._conveyor_cmd_cb is not None
        acs = self._acs_effective() == "online"
        self._toasts.show_toast(T("Đã báo ACS, còi trên xe đang kêu") if acs and horn else T("Đã báo ACS") if acs
                                else T("ACS đang mất kết nối. Chỉ có còi trên xe kêu") if horn else T("ACS đang mất kết nối, tin chưa tới nơi"), "ok" if acs else "warn", 6000)
        if horn:
            self._call_left = 15; self._call_horn(); self._call_t.start(); self._op_panel.set_calling(True)

    def _call_horn(self):
        if self._call_left <= 0:
            self._call_stop(); return
        self._call_left -= 1
        self._conveyor_cmd_cb({"type": "buzzer", "duration": 1.5})

    def _call_stop(self):
        self._call_t.stop(); self._call_left = 0; self._op_panel.set_calling(False)
        audit_log.audit("call_support_stop")

    # ── 5.0: một câu trạng thái, trang chủ, Cài đặt ───────────────────
    def _run_from_home(self, route: dict):
        """Đúng đường đi của trang Lộ trình (chọn rồi Chạy) để nhật ký, lặp lại, kiểm tra trước khi chạy giữ nguyên."""
        full = next((r for r in RM.load_all() if r.get("id") == route.get("id")), route)
        self._routes._on_run(full)
        if self._routes._start_btn.isEnabled():
            self._routes._on_start()
        else:
            self._toasts.show_toast(T("Chưa mở được bản đồ của lộ trình này"), "warn", 5000)
            self._sidebar.switch(Sidebar.IDX_ROUTES)
        self._refresh_status()

    def _cancel_from_home(self):
        if QMessageBox.question(self, T("Huỷ chuyến"), T("Xe dừng lại và bỏ chuyến đang chạy?"), QMessageBox.StandardButton.Yes | QMessageBox.StandardButton.No,
                                QMessageBox.StandardButton.No) != QMessageBox.StandardButton.Yes:
            return
        self._stop_mission() if self._mission_running else self._exec_send("CANCEL")

    def _stuck_from_home(self, what: str):
        if what == "bypass":
            self._exec_send("BYPASS_LANE"); self._toasts.show_toast(T("Xe đang tìm đường vòng"), "info")
        elif what == "retry":
            self._on_retry_wp()
        else:
            self._on_skip_wp()

    def _refresh_home_routes(self):
        try:
            import agv_hmi.ui.mission_logger as ML
            self._op_panel.set_routes(RM.load_all(), ML.load_all())
        except Exception as exc:
            print(f"[HMI] trang chủ: {exc}")

    def _open_from_settings(self, i: int):
        if i == -1:
            self._open_plc()
        elif i == -2:
            self._open_battery()
        else:
            self._sidebar.switch(i)

    def _motor_dialog(self):
        from agv_hmi.ui.v5.dialogs import MotorDialog
        MotorDialog(self._home.motor_state(), self.motor_enable_signal.emit, self).exec()

    def set_fullscreen(self, on: bool):
        prefs.set("ui_fullscreen", bool(on))
        self.showFullScreen() if on else self.showNormal()
        self._settings.set_fullscreen(bool(on))

    def _link_alive(self) -> bool:
        """Có nghe được phần mềm xe không. /connection_status chỉ do node driver KEYA phát, nên node đó tắt không có nghĩa là mất cả xe."""
        odom = _time.monotonic() - getattr(self, "_odom_twist", (0, 0, 0))[2] < 3.0
        return self._ros_state != "offline" or self._exec_alive() or self.health.safety_ever and self.health.safety_fresh() or odom

    def _status_state(self) -> dict:
        """Gom mọi tín hiệu thành trạng thái cho core/status_line."""
        ms = self._exec_ms if self._exec_alive() else {}
        st = int(ms.get("state", 0)) if ms else 0
        chg = self._charge_status or {}
        to_chg = bool(ms) and ms.get("order_type") == "CHARGE"
        run = bool(self._mission_running) and not self._exec_parked and not (to_chg and st in (1, 4))
        d = self.health.driver if self.health.driver_ever and self.health.driver_fresh() else {}
        fault = ""
        try:
            f = [int(x) for x in (d.get("fault") or [0, 0])]
            if d and any(x & ~1 for x in f):
                fault = T("Lỗi động cơ: {}", i18n_keya.text(f, get_lang()) or "/".join(f"{c:04X}" for c in f))
        except (TypeError, ValueError):
            pass
        if not fault and d.get("trip"):
            fault = tr("al_driver_trip")
        target = ""
        if run and 0 <= self._mission_idx < len(self._mission_wps):
            target = _wp_disp(self._mission_wps[self._mission_idx])
        elif ms:
            target = str((chg.get("target") if to_chg else "") or ms.get("station") or "")
        saf = self.health.safety_state if self.health.safety_ever and self.health.safety_fresh() else None
        confirm = False
        if self._confirm_continue is not None:
            confirm = True
        elif st == 8:
            det = str(ms.get("detail") or ""); confirm = det.split("confirm:", 1)[-1].strip() if "confirm:" in det else True
        bat = self._diag.battery_view.live()
        ex_run = st in (1, 3)
        if run or ex_run:
            self._run_seen_t = _time.monotonic()
        return {"pad": "brake" if self.gamepad.braking() else "drive" if self.gamepad.driving() else "", "estop": self._estop_active, "bumper": next((k for k, v in self._bumpers.items() if v), None), "soft_stop": "local" if self._soft_stop else "acs" if self.control.stopped() else "",
                "ros": self._link_alive(), "driver_lost": self.health.driver_ever and not self.health.driver_fresh(), "override": OVERRIDE.is_on(), "fault": fault, "mission": run, "stuck": self._mission_stuck, "target": target,
                "loc": self.health.loc_quality_state(), "safety": saf, "blocked": "lane blocked" in str(ms.get("detail") or "") and st == 1, "near": (self._safety._node_state or {}).get("nearest_m"),
                "confirm": confirm, "paused": self._mission_paused or st == 2, "paused_by": T("ACS đã tạm dừng xe") if "by acs" in str(ms.get("detail") or "").lower() else "", "exec_run": ex_run, "transfer": st == 3,
                "to_charge": to_chg and st == 1, "charge_fault": chg.get("state") == "FAULT", "pct": self.health.battery_pct, "full": (chg.get("cfg") or {}).get("full_pct"),
                "parked": (getattr(self._routes, "_active_record", None) or {}).get("route_name", "") if self._exec_parked else "",
                "charging": st == 4 or bool(bat and bat["charging"]), "speed": self._robot_speed if _time.monotonic() - getattr(self, "_odom_twist", (0, 0, 0))[2] < 1.5 else 0.0, "motor": self._home.motor_state(),
                "coast": _time.monotonic() - getattr(self, "_run_seen_t", -9.0) < 3.0}           # vừa xong chuyến, xe còn trôi: không gọi là lái tay

    def _mission_view(self) -> dict:
        """Dữ liệu cột phải khi đang có chuyến: các điểm, thời gian còn lại, nút nào bấm được."""
        ms = self._exec_ms if self._exec_alive() else {}
        st = int(ms.get("state", 0)) if ms else 0
        if ms.get("order_type") == "CHARGE" and st in (1, 2, 3, 4):              # 5.1: đi sạc / đang sạc: huỷ ở dải báo sạc
            return {"can_cancel": False, "items": [], "name": "", "can_bypass": "lane blocked" in str(ms.get("detail") or ""), "can_pause": False, "can_resume": True}
        out = {"can_cancel": self._mission_running or st in (1, 2, 3, 8), "items": [], "name": "",
               "can_bypass": "lane blocked" in str(ms.get("detail") or ""), "can_pause": self._mission_phase == "moving" or (not self._mission_running and st in (1, 3)),
               "can_resume": True}                                      # 5.5.6: người ở xe cao hơn ACS, chạy tiếp được cả khi ACS tạm dừng
        if self._mission_running and not self._exec_parked:
            wps, cur = self._mission_wps, self._mission_idx
            keep = [i for i, w in enumerate(wps) if not w.get("pass_through") or i == cur or w.get("tasks")]
            lo = max(0, next((n for n, i in enumerate(keep) if i >= cur), 0) - 1)
            for i in keep[lo:lo + 6]:
                n = len(wps[i].get("tasks") or [])
                out["items"].append(("done" if i < cur else "now" if i == cur else "next", _wp_disp(wps[i]), T("{} việc", n) if n else ""))
            rec = getattr(self._routes, "_active_record", None)
            if isinstance(rec, dict):
                out["name"] = rec.get("route_name", "")
                try:
                    from datetime import datetime
                    import agv_hmi.ui.mission_logger as ML
                    from agv_hmi.ui.v5.home import usual_seconds
                    if self._usual.get("id") != rec["id"]:
                        self._usual = {"id": rec["id"], "s": usual_seconds(rec.get("route_id"), ML.load_all())}
                    if self._usual["s"]:
                        left = self._usual["s"] - (datetime.now() - datetime.fromisoformat(rec["started_at"])).total_seconds()
                        out["eta_s"] = left if left > 20 else None
                except (KeyError, ValueError):
                    pass
        elif ms.get("order_id"):
            out["name"] = f"{ms.get('order_id')}  {int(ms.get('step', 0)) + 1}/{int(ms.get('total', 0))}" if ms.get("total") else str(ms.get("order_id"))
        return out

    def _refresh_status(self):
        self._pad_tick()
        s = self._status_state(); v = SL.view(s)
        self._sview = v
        self._titlebar.set_status(v)
        z = {"stop": "stop", "slow": "slow", "ok": "ok", "no_scan": "stop", "override": "slow"}.get(s["safety"], "off")
        if v["tone"] == "halt":
            z = "stop"
        self._home.view.set_zone(z); self._home.view.set_obstacle(v["key"] == "block")
        if self._home.isVisible():
            self._op_panel.apply(v, self._mission_view())
        if self._mes.running():
            self._mes.update(self._mes_payload(s, v))

    def _mes_payload(self, s: dict, v: dict) -> dict:
        from agv_hmi.core.speed_config import config_robot_id
        ms = self._exec_ms if self._exec_alive() else {}
        return {"robot_id": config_robot_id() or "", "state": v["key"], "text": v["text"], "battery_pct": self.health.battery_pct, "charging": bool(s["charging"]), "estop": bool(s["estop"]),
                "speed_mps": round(float(s["speed"] or 0.0), 2), "pose": {"x": round(self._last_x, 3), "y": round(self._last_y, 3), "yaw": round(self._last_yaw, 3)}, "localization": s["loc"],
                "order_id": ms.get("order_id") or "", "step": ms.get("step"), "steps": ms.get("total"), "target": s["target"], "acs": self._acs_effective() or "off", "hmi_version": APP_VERSION,
                "conveyors": [{"id": d["id"], "loaded": bool(self._home._cargo.get(d["id"], False))} for d in RMD.devices(self._safety.active_profile())],
                "alarms": [{"source": a.get("source"), "level": a.get("level"), "message": a.get("message")} for a in self.alarms.active()][:20]}

    def _device_states(self) -> dict:
        h = self.health; p = self._diag.plc_tab.view.level(); r = h.rates; b = self._diag.battery_view.live()
        scan = float(r.get("/scan", 0.0)); d = h.driver if h.driver_ever and h.driver_fresh() else None; st = self._diag.plc_tab.view.state or {}
        return {"plc": ({"ok": "ok", "warn": "warn", "bad": "stop"}.get(p, "off"), {"ok": T("Đang kết nối"), "warn": T("Có cảnh báo"), "bad": T("Mất kết nối")}.get(p, T("Chưa có dữ liệu")), f"{st.get('port') or ''}  {('firmware ' + st['firmware']) if st.get('firmware') else ''}".strip()),
                "drv": ("off", T("Chưa có dữ liệu"), "") if d is None else (("ok", T("Đang kết nối"), T("Motor đang bật") if d.get("armed") else T("Motor đang tắt")) if d.get("online") else ("stop", T("Mất kết nối"), "")),
                "bat": ("ok", T("Đang kết nối"), "") if b else ("off", T("Chưa có dữ liệu"), ""),
                "lidar": ("ok" if scan >= 5 else "warn" if scan > 0 else "off", f"{scan:.0f} Hz" if scan else T("Chưa có dữ liệu"), "/scan"),
                "nav": ("ok", T("Đang chạy"), "") if h.nav2_ready else ("off", T("Đang tắt"), "")}

    def on_amcl_cov(self, sigma: float):
        self.health.set_amcl_cov(sigma)
        if sigma > 0.5:
            self.alarms.raise_alarm("loc.poor", "warn", tr("al_loc", sigma), "AMCL")
        elif sigma <= 0.35:
            self.alarms.clear_alarm("loc.poor")

    def on_rosout(self, level: int, node: str, text: str, stamp: float):
        self._diag.feed_rosout(level, node, text, stamp)

    def on_cmd_vel(self, lin: float, ang: float):
        self._diag.feed_cmd_vel(lin, ang)

    def on_joy(self, axes: list, buttons: list):
        """Gamepad teleop with a dead-man button (release = stop)."""
        if not prefs.get("joy_enabled") or self.gamepad.connected():        # 5.2: tay cầm PS5 đã có đường riêng, không gửi trùng
            return
        db = int(prefs.get("joy_deadman_button"))
        if 0 <= db < len(buttons) and buttons[db]:
            la, aa = int(prefs.get("joy_lin_axis")), int(prefs.get("joy_ang_axis"))
            lin = axes[la] * float(prefs.get("joy_max_lin")) if 0 <= la < len(axes) else 0.0
            ang = axes[aa] * float(prefs.get("joy_max_ang")) if 0 <= aa < len(axes) else 0.0
            self._joy_active = True
            self._teleop(lin, ang)
        elif self._joy_active:
            self._joy_active = False
            self._teleop(0.0, 0.0)

    # ── 5.1.2: lái tay ───────────────────────────────────────────────
    # mode_manager chỉ nghe joystick ở MANUAL. Trước đây HMI không hề xin MANUAL nên xe đang AUTO thì joystick vô tác dụng.

    def _tele_say(self, key: str, text: str, lv: str = "warn", gap: float = 4.0):
        now = _time.monotonic()
        if now - self._tele["say"].get(key, -99.0) >= gap:
            self._tele["say"][key] = now; self._toasts.show_toast(text, lv, 5000)

    def _teleop(self, lin: float, ang: float):
        """Mọi joystick và tay cầm đi qua đây. Chạm vào là người giành lái: tạm dừng chuyến, chuyển sang MANUAL rồi mới gửi lệnh."""
        t = self._tele
        if abs(lin) < 1e-3 and abs(ang) < 1e-3:
            t["on"] = False; self.velocity_signal.emit(0.0, 0.0); return
        if not self._teleop_take():
            t["on"] = False; self.velocity_signal.emit(0.0, 0.0); return
        if not t["on"]:
            t["on"], t["t0"] = True, _time.monotonic()
        self.velocity_signal.emit(lin, ang)

    def _teleop_take(self) -> bool:
        t, now, alive = self._tele, _time.monotonic(), self._exec_alive()
        st = int((self._exec_ms or {}).get("state", 0) or 0) if alive else 0
        if self._auto_wait is not None:
            self._auto_wait = None                                      # người lại cầm lái: bỏ yêu cầu về tự động
        if st == 4:
            self._tele_say("chg", T("Xe đang sạc. Huỷ sạc trước khi lái tay.")); return False
        if st in (3, 8) or (self._mission_running and not self._mission_paused and not self._mission_stuck and self._mission_phase != "moving"):
            self._tele_say("task", T("Xe đang chuyển hàng. Đợi xong hoặc huỷ chuyến rồi mới lái tay.")); return False
        if self._mission_running and not self._mission_paused and not self._mission_stuck:
            self._pause_mission(); audit_log.audit("teleop_take", "pause mission")
            self._tele_say("pause", T("Đã tạm dừng chuyến để lái tay. Lái xong bấm Tiếp tục."), "info")
        elif st == 1 and not self._mission_running and now - t["ask"] > 0.5:
            self._exec_send("PAUSE"); audit_log.audit("teleop_take", "pause order")
            self._tele_say("pause", T("Đã tạm dừng chuyến để lái tay. Lái xong bấm Tiếp tục."), "info")
        if self._exec_mode in ("AUTO", "FAULT") and now - t["ask"] > 0.5:
            t["ask"] = now; self.mode_request_signal.emit("MANUAL")
        return True

    # ── 5.2: tay cầm PS5. agv_control/gamepad_teleop_node tự gửi lệnh lái; HMI chỉ gác chuyến, hiện trạng thái và nhắc.
    def on_gamepad(self, raw: str):
        if not self.gamepad.feed(raw):
            return
        g = self.gamepad; on, drv, why = g.connected(), g.driving(), g.why_not()
        on0, drv0, why0 = self._pad_was; self._pad_was = (on, drv, why)
        if on != on0:
            if on:
                self._toasts.show_toast(T("Đã nối tay cầm. Giữ L1 để lái, L1 + R1 chạy nhanh, R2 phanh."), "ok", 6000)
            else:
                self._toasts.show_toast(T("Tay cầm đã ngắt, xe đã dừng") if drv0 else T("Tay cầm đã ngắt"), "warn", 5000)
            audit_log.audit("gamepad", "connected" if on else "disconnected")
        fix = g.fix_hint()
        if fix and fix != self._pad_fix:
            self._toasts.show_toast(fix, "warn", 12000)
        self._pad_fix = fix
        if g.braking() and not drv and self._mission_running and not self._mission_paused and not self._mission_stuck and self._mission_phase == "moving":
            self._teleop_take()                                          # 5.2.1: không có mode_manager thì HMI phải tự dừng chuyến, thả R2 xe không chạy tiếp
        if drv:
            if self._teleop_take() and not drv0:
                self._tele["on"], self._tele["t0"] = True, _time.monotonic()
        elif drv0:
            self._tele["on"] = False
        if g.d.get("why") == "mode":
            self._mode_why = str(g.d.get("detail") or "").replace("mode_manager", T("Chưa thấy bộ quản lý chế độ trên xe"))
        if why and why != why0:
            self._tele_say("pad:" + why, why, "warn", 2.0)
        self._titlebar.set_gamepad(on, g.battery(), g.d.get("why") == "lost")
        self._settings.set_gamepad(g)

    def _pad_tick(self):
        g = self.gamepad
        self.gamepad_prog.tick(g.alive())
        if g.program != self.gamepad_prog.problem or (self._pad_seen and not g.alive()):
            g.program, self._pad_seen = self.gamepad_prog.problem, g.alive(); self._settings.set_gamepad(g)
        self._pad_seen = g.alive()
        if self._pad_was[1] and g.age() > 1.6:
            self._tele["on"] = False
        if self._pad_was[0] and not g.alive():
            self._pad_was = (False, False, ""); self._tele["on"] = False; self._titlebar.set_gamepad(False, None, False)
        if g.connected() and self._mission_running and not self._mission_paused and not self._mission_stuck and self._mission_phase != "moving":
            self.gamepad_hold_signal.emit("transfer")

    def _teleop_hint(self, d: dict):
        """Đang giữ joystick mà xe không đi: nói rõ vì sao."""
        t = self._tele
        if self.gamepad.braking():                                      # 5.2: đứng vì đang bóp phanh, không phải lỗi
            t["t0"] = _time.monotonic(); return
        if not t["on"] or _time.monotonic() - t["t0"] < 0.8:
            return
        try:
            ci, co = [max(abs(float(v)) for v in d.get(k) or (0, 0)) for k in ("cmd_in", "cmd_out")]
        except (TypeError, ValueError):
            return
        st = str(d.get("state", ""))
        if co > 0.005:
            if d.get("escape"):
                self._tele_say("esc", {"bumper": T("Cạnh xe đang chạm vật: xe chạy rất chậm. Lái ra xa vật."), "no_scan": T("Mất dữ liệu lidar: xe chạy rất chậm. Nhìn quanh xe khi lái.")}.get(
                    d.get("contact"), T("Sát vật cản: xe chạy rất chậm. Nhìn quanh xe khi lái.")), "warn", 12.0)
            return
        why = {"estop": T("Nút dừng khẩn đang nhấn"), "stop_button": T("Nút STOP trên xe đang nhấn"), "bumper": T("Cạnh xe đang chạm vật. Kéo vật ra trước."),
               "plc_offline": T("Mất kết nối PLC"), "no_scan": T("Mất dữ liệu lidar")}.get(st)
        if why is None and ci < 0.005:
            why = self._mode_why or (T("Xe chưa vào chế độ lái tay") if self._exec_mode not in (None, "MANUAL", "MAINTENANCE") else T("Lệnh lái chưa tới bộ an toàn"))
        if why is None and st == "stop":
            why = T("Hướng này sát vật cản. Thử lùi hoặc tiến thẳng ra chỗ trống.")
        if why:
            self._tele_say("why:" + why, T("Không lái được: {}", why))

    def on_mode_result(self, mode: str, ok: bool, why: str):
        self._mode_why = "" if ok else (T("Chưa thấy bộ quản lý chế độ trên xe") if why == "mode_manager" else why)

    def _to_auto(self, then=None, fail=None):
        """Về AUTO rồi mới làm `then`. mode_manager chỉ nhận khi xe đã đứng yên nên hỏi lại tới khi được, tối đa 5 s."""
        if self._exec_mode not in ("MANUAL", "MAINTENANCE", "FAULT"):
            if then:
                then()
            return
        self.velocity_signal.emit(0.0, 0.0); self._mode_why = ""
        me = self._auto_wait = (then, _time.monotonic() + 5.0, fail)

        def ask():
            if self._auto_wait is not me:
                return
            if _time.monotonic() > me[1]:
                self._auto_wait = None
                self._toasts.show_toast(T("Chưa về được chế độ tự động: {}", self._mode_why or T("không có trả lời")), "error", 7000)
                if fail:
                    fail()
                return
            self.mode_request_signal.emit("AUTO"); QTimer.singleShot(500, ask)
        ask()

    def _on_soft_estop(self):
        """Soft stop: zero velocity, motors off, running mission cancelled."""
        audit_log.audit("soft_estop")
        self._soft_stop = True
        self.soft_estop_signal.emit()
        self.control.stop()                                              # 5.5.6: dừng cả việc do ACS giao
        self._abort_fork_wait(send_stop=True)
        if self._mission_running:
            self._stop_mission("cancelled")
        else:
            self.velocity_signal.emit(0.0, 0.0)
        self.alarms.raise_alarm("estop.soft", "error", tr("estop_soft_done"), "Soft stop")
        self._toasts.show_toast(tr("estop_soft_done"), "warn", 5000)

    def _preflight(self) -> bool:
        """True when the mission may start. Shows the checklist only if something fails."""
        if self._skip_preflight_once:
            self._skip_preflight_once = False
            return True
        if not prefs.get("preflight_enabled"):
            return True
        checks = self.health.checks()
        if all(c.ok or not c.blocking for c in checks):
            return True
        dlg = PreflightDialog(self.health, allow_override=(self._role == "engineer"), parent=self)
        ok = dlg.exec() == PreflightDialog.DialogCode.Accepted
        audit_log.audit("preflight", "accepted" if ok else "cancelled")
        return ok

    def _on_alarms_changed(self):
        self._titlebar.set_alarm_badge(self.alarms.unacked_count(), self.alarms.worst_active_level())
        self._dashboard.set_alarm_count(len(self.alarms.active()))
        self._subtabs.set_badge(Sidebar.IDX_ALARMS, len(self.alarms.active()))
        self._sidebar.set_badge(Sidebar.IDX_ALARMS, self.alarms.unacked_count())
        self._update_tower()

    def _on_alarm_raised(self, alarm: dict):
        if alarm.get("level") in ("error", "critical") and alarm.get("source") not in ("E-stop", "Bumper", "Soft stop"):     # 5.0: thanh trạng thái đã báo
            self._toasts.show_toast(f"{alarm['source']}: {alarm['message']}", alarm["level"], 6000)
            if prefs.get("sound_enabled"):
                QApplication.beep()

    def _update_tower(self):
        if not prefs.get("tower_enabled"):
            return
        worst = self.alarms.worst_active_level()
        if worst in ("error", "critical"):
            state = "error"
        elif self._mission_running and self._mission_paused:
            state = "paused"
        elif self._mission_running:
            state = "running"
        else:
            state = "idle"
        mask = int(prefs.get(f"tower_mask_{state}"))
        if mask != self._last_tower_mask:
            self._last_tower_mask = mask
            self.light_mask_signal.emit(mask)

    # ── Robot profile + safety monitor ──────────────────────────────

    def _apply_robot_profile(self, p: dict):
        """Use the configured size on every map and show the zones around the robot."""
        for mw in self.findChildren(MapWidget):
            mw.set_robot_size(p["length_m"], p["width_m"], p["center_x_m"])
            mw.set_safety_overlay(p if p.get("safety_enabled") else None)

    def _apply_belts(self, p: dict):
        from agv_hmi.core import plc_view as PV
        PV.set_belts([] if p.get("robot_type") == "forklift" else RMD.devices(p))
        self._diag.plc_tab.retranslate()
        self._x_last = None                                     # đọc lại đèn cảm biến ở bản tin PLC kế tiếp

    def _on_profile_applied(self, p: dict):
        audit_log.audit("robot_profile", f"{p['name']} {p['length_m']}x{p['width_m']}")
        self._apply_robot_profile(p)
        self._forklift.set_profile(p)
        self._nav.set_robot_type(p.get("robot_type", "agv"))                    # 5.0: ô chọn loại xe trên trang bản đồ đã bỏ
        try:                                                   # 4.24.1: thẻ băng tải theo model xe
            from agv_hmi.core import robot_model as _RM
            self._home.apply_model(_RM.devices(p)); self._conveyor.set_profile(p); self._apply_belts(p)
        except Exception:
            pass
        self.safety_config_signal.emit(_json.dumps(p))
        self.publish_robot_model(p)
        self._toasts.show_toast("🛡 " + p["name"], "ok")

    def publish_saved_safety_config(self):
        """Send the saved profile to ROS (the topic is latched, so a late node still gets it)."""
        self.safety_config_signal.emit(_json.dumps(self._safety.active_profile()))
        self.publish_robot_model()

    def _on_motion_profile(self, payload: str):
        """4.27: hồ sơ gia tốc theo loại hàng -> safety_monitor (motion_shaper)."""
        self.motion_profile_signal.emit(payload)
        try:
            name = _json.loads(payload).get("name", "")
            audit_log.audit("motion_profile", name)
            self._toasts.show_toast("🚚 " + T("Hồ sơ gia tốc: {}", name), "ok", 2500)
        except Exception:
            pass

    def publish_motion_profile(self):
        """Khi khởi động: gửi lại hồ sơ đang dùng (latched -> safety_monitor khởi động sau vẫn nhận)."""
        try:
            self._settings.accel_box.publish_active()
        except Exception as exc:
            print(f"[HMI] motion profile: {exc}")

    def publish_robot_model(self, p: dict | None = None):
        """4.26: gửi model xe (factsheet) cho ACS qua cầu MQTT (latched + retained)."""
        try:
            from agv_hmi.core import factsheet as FS
            from agv_hmi.ui.speed_control import SpeedController
            from agv_hmi.version import APP_VERSION
            ctl = SpeedController.instance()
            fs = FS.build(p or self._safety.active_profile(), ctl.cfg if ctl.configured else None, APP_VERSION)
            self.robot_model_signal.emit(_json.dumps(fs, ensure_ascii=False))
        except Exception as exc:
            print(f"[HMI] factsheet: {exc}")

    def _on_override_changed(self, on: bool):
        if on and self._role != "engineer":          # defensive: only Engineer may do this
            OVERRIDE.set(False)
            return
        audit_log.audit("safety_override", "ON (teleop, zones off)" if on else "OFF")
        if on:
            self._override_timer.start()
            self.safety_override_signal.emit(True)
            self._toasts.show_toast(tr("joy_safety_toast_on"), "warn", 4000)
        else:
            self._override_timer.stop()
            self.safety_override_signal.emit(False)
            self._toasts.show_toast(tr("joy_safety_toast_off"), "ok", 2500)

    def _refresh_override(self):
        """Keep the override alive while it is on. A running mission always puts the zones back."""
        if not OVERRIDE.is_on():
            self._override_timer.stop()
            return
        if self._mission_running and not self._mission_paused and not self._mission_stuck:      # 5.1.2: kẹt / tạm dừng thì vẫn được lái ra
            OVERRIDE.set(False)
            return
        self.safety_override_signal.emit(True)

    def on_safety_points(self, payload: str):
        """Points as the safety_monitor sees them (base frame): the Safety page draws exactly these."""
        if self._safety.isVisible():
            self._safety.feed_points(payload)

    def on_safety_state(self, payload: str):
        try:
            d = _json.loads(payload)
        except ValueError:
            return
        state = str(d.get("state", ""))
        self.health.set_safety(state); self._teleop_hint(d)
        self._safety.feed_state(payload)
        self._dashboard.set_safety(state)
        self._titlebar.set_safety_chip(state)
        self._forklift.feed_bypass(d.get("bypass", []))
        self._settings.accel_box.feed_robot_motion(d.get("motion"))         # 4.27
        self.alarms.set_condition("safety.stop", state == "stop", "warn", tr("al_safety_stop"), "Safety")
        self.alarms.set_condition("safety.noscan", state == "no_scan", "error", tr("al_safety_noscan"), "Safety")
        self.alarms.set_condition("safety.override", state == "override", "warn", tr("al_safety_override"), "Safety")

    def on_scan_raw(self, angle_min: float, inc: float, rmin: float, rmax: float, ranges: list):
        if self._safety.isVisible():        # only while the page is open
            self._safety.feed_scan(angle_min, inc, rmin, rmax, ranges)

    def _mission_summary(self):
        """(kind, text) of the mission for the title-bar chip: idle / run / wait / pause / stuck."""
        if not self._mission_running:
            return "idle", ""
        total = len(self._mission_wps)
        pos = self._mission_idx
        n = f"{min(pos + 1, total)}/{total}" if total else ""
        if self._mission_stuck:
            return "stuck", tr("chip_mission_stuck", n)
        if self._confirm_continue is not None:
            return "wait", tr("chip_mission_wait", n)
        if self._mission_paused:
            return "pause", tr("chip_mission_pause", n)
        return "run", tr("chip_mission_run", n)

    def _update_status_chips(self):
        self._titlebar.set_mission_chip(*self._mission_summary())
        ready = None
        if self.nav_client is not None:
            try:
                ready = bool(self.nav_client.is_ready(0.0))
            except Exception:
                ready = None
        self._titlebar.set_nav_chip(ready)
        if self.health_safety_stale():
            self._titlebar.set_safety_chip(None)

    def health_safety_stale(self) -> bool:
        """True when /safety_state has not been received for a while (the chip must not keep showing 'ok')."""
        try:
            return not self.health.safety_fresh()
        except Exception:
            return False

    def _update_mission_bar(self):
        """Show the progress of a running mission when Navigation / Routes is not the open page."""
        self._update_status_chips()
        idx = self._current_page_idx
        away = bool(self._mission_running) and idx not in (Sidebar.IDX_HOME, Sidebar.IDX_NAV, Sidebar.IDX_ROUTES)
        if not away:
            if self._mission_bar.isVisible():
                self._mission_bar.setVisible(False)
            self._mission_bar_state = ""
            return
        total = len(self._mission_wps)
        pos = self._mission_idx
        label = _wp_disp(self._mission_wps[pos]) if 0 <= pos < total else "?"
        waiting = self._confirm_continue is not None
        if self._mission_stuck:
            key, color = "mb_stuck", "#F85149"
        elif waiting:
            key, color = "mb_confirm", "#E3B341"
        elif self._mission_paused:
            key, color = "mb_paused", "#E3B341"
        else:
            key, color = "mb_running", "#3FB950"
        self._mission_bar_lbl.setText(tr(key, min(pos + 1, total) if total else 0, total, label))
        self._mission_bar_ok.setText(tr("mb_ok")); self._mission_bar_ok.setVisible(waiting and not self._mission_stuck)
        self._mission_bar_view.setText(tr("mb_view")); self._mission_bar_stop.setText(tr("mb_stop"))
        sig = f"{key}|{color}"
        if sig != self._mission_bar_state:
            self._mission_bar_state = sig
            self._mission_bar.setStyleSheet(
                f"QWidget#MissionBar{{background:#26{color[1:]};border-bottom:2px solid {color};}}"
                f"QLabel{{color:{color};}}")
        self._mission_bar.setVisible(True)

    def _mission_bar_goto(self):
        self._sidebar.switch(Sidebar.IDX_ROUTES if self._mission_source == "routes" else Sidebar.IDX_NAV)

    def _mission_bar_stop_clicked(self):
        ans = QMessageBox.question(self, tr("mb_stop"), tr("mb_stop_confirm"),
                                   QMessageBox.StandardButton.Yes | QMessageBox.StandardButton.No,
                                   QMessageBox.StandardButton.No)
        if ans == QMessageBox.StandardButton.Yes:
            self._stop_mission()
            self._update_mission_bar()

    def _notify_away(self, text: str, kind: str = "warn", ms: int = 8000):
        """Toast for a mission event the operator cannot see because another page is open."""
        if self._current_page_idx not in (Sidebar.IDX_NAV, Sidebar.IDX_ROUTES):
            self._toasts.show_toast(text, kind, ms)

    def _housekeeping(self):
        self._settings.set_live(dev=self._device_states(), acs=self._acs_effective(), bat="—" if self.health.battery_pct is None else f"{self.health.battery_pct}%")
        self._titlebar.set_acs(self._acs_effective())
        self._update_mission_bar()
        self._refresh_banner()
        self._update_tower()
        if self.health.safety_ever and not self.health.safety_fresh():
            self._safety.mark_state_stale()
            self._dashboard.set_safety(None)
        self._housekeeping_ticks += 1
        self._check_fork_watchdog()
        self._forklift.set_node_alive(_time.monotonic() - self._fork_seen_status < 3.0 if self._fork_seen_status else False)
        if self._housekeeping_ticks % 15 == 0:
            self._schedule_tick()
        self._charge_housekeeping()
        cnt = getattr(self, "safety_count_fn", None)
        if cnt is not None and self._housekeeping_ticks % 5 == 0:
            self.alarms.set_condition("safety.dup", cnt() > 1, "error",
                                      T("Hai bộ an toàn đang chạy cùng lúc. Tắt Nav2 rồi bật lại để chỉ còn một bộ."), "Safety")

    # ── Fork lift tasks ─────────────────────────────────────────────

    def _robot_type_ok(self, wps: list) -> bool:
        """Fork tasks need a fork-lift robot profile (and the other way round is a warning only)."""
        has_fork = any(str(t.get("type", "")).startswith("fork_")
                       for wp in wps for t in wp.get("tasks", []))
        prof_type = self._safety.active_profile().get("robot_type", "agv")
        if has_fork and prof_type != "forklift":
            self._toasts.show_toast(tr("rt_mismatch", tr("rt_forklift"), tr("rt_" + prof_type)), "error", 7000)
            return False
        issues = self._ops425.route_issues(wps)                   # 4.25: route khớp model xe
        if issues:
            more = T(" (+{} lỗi nữa)", len(issues) - 3) if len(issues) > 3 else ""
            self._toasts.show_toast(tr("pf_route_model") + ": " + "; ".join(issues[:3]) + more + "\n" +
                                    T("Sửa: Lộ trình → mở route → chọn điểm → task băng tải, chọn lại băng tải; "
                                      "hoặc thêm băng tải vào model ở Cài đặt → Robot & An toàn."), "error", 12000)
            return False
        if WM.lane_settings()["lane"] and getattr(self, "_map_msg", None) is not None:    # 4.28: chỉ cảnh báo
            try:
                w = float(self._safety.active_profile().get("width_m", 0.6) or 0.6)
            except Exception:
                w = 0.6
            from agv_hmi.core import route_checks as RC
            lane_warn = RC.lane_obstacle_issues(wps, self._map_msg, clearance_m=max(0.1, w / 2 - 0.05))
            if lane_warn:
                self._toasts.show_toast(T("Đi theo làn: {}. Xe sẽ dừng chờ ở đó — kiểm tra lại điểm.",
                                          "; ".join(lane_warn[:3])), "warn", 10000)
        return True

    def _start_fork_task(self, task: dict, tasks: list, next_idx: int, on_done, token):
        cmd = {k: v for k, v in task.items() if k not in ("type", "order")}
        cmd["cmd"] = str(task["type"])[5:]                       # fork_pick -> pick
        cmd["id"] = _uuid.uuid4().hex[:10]
        self._fork_wait = {"id": cmd["id"], "tasks": tasks, "next": next_idx, "on_done": on_done,
                           "token": token, "t0": _time.monotonic(), "seen": False,
                           "label": tr("task_" + str(task["type"]))}
        audit_log.audit("fork_task", f"{cmd['cmd']} {json.dumps({k: v for k, v in cmd.items() if k not in ('id', 'cmd')})}")
        self._routes.set_task_status(tr("fk_waiting", self._fork_wait["label"]))
        self.forklift_cmd_signal.emit(_json.dumps(cmd))

    def _abort_fork_wait(self, send_stop: bool = False):
        had = self._fork_wait is not None
        self._fork_wait = None
        if send_stop and (had or self._forklift.is_running()):
            self.forklift_cmd_signal.emit(_json.dumps({"cmd": "stop"}))

    def _fail_fork_task(self, message: str):
        self._abort_fork_wait(send_stop=True)
        self._toasts.show_toast(tr("fk_failed", message), "error", 8000)
        self.alarms.raise_alarm("forklift.error", "error", tr("al_forklift", message), "Fork lift")
        audit_log.audit("fork_task_failed", message)
        if self._mission_running:
            self._stop_mission("failed")

    def on_forklift_status(self, payload: str):
        try:
            st = _json.loads(payload)
        except ValueError:
            return
        self._fork_seen_status = _time.monotonic()
        self._forklift.feed_status(st)
        state = st.get("state")
        if state == "error":
            self.alarms.raise_alarm("forklift.error", "error", tr("al_forklift", st.get("message", "")), "Fork lift")
        else:
            self.alarms.clear_alarm("forklift.error")
        w = self._fork_wait
        if not w or st.get("id") != w["id"]:
            return
        w["seen"] = True
        if state == "done":
            self._fork_wait = None
            if self._mission_active(w["token"]):
                self._run_sequential(w["tasks"], w["next"], w["on_done"], token=w["token"])
        elif state == "error":
            self._fail_fork_task(str(st.get("message", "")))
        else:
            self._routes.set_task_status(tr("fk_waiting", f"{w['label']} - {st.get('step', '')} {int(100 * float(st.get('progress', 0)))}%"))

    def _check_fork_watchdog(self):
        w = self._fork_wait
        if not w:
            return
        age = _time.monotonic() - w["t0"]
        if not w["seen"] and age > 5.0:
            self._fail_fork_task(tr("fk_no_node"))
        elif age > 300.0:
            self._fail_fork_task("timeout")

    # ── Stations, schedule, queue, touch mode ───────────────────────

    def _goto_station(self, st: dict):
        if self._mission_running:
            self._toasts.show_toast(tr("st_busy"), "warn")
            return
        if st.get("kind") == "charge" and self._exec_alive() and (self._charge_status or {}).get("state") in ("GOING", "CHARGING"):
            self._toasts.show_toast(T("Xe đang về sạc hoặc đang sạc rồi"), "info"); return
        audit_log.audit("goto_station", str(st.get("name", "")))
        self._toasts.show_toast("📍 " + str(st.get("name", "")), "info")
        wp = {"label": st["name"], "name": st["name"], "x": st["x"], "y": st["y"], "tasks": [], "heading": round(math.degrees(st.get("yaw", 0.0) or 0.0), 1)}
        if st.get("kind") == "charge":
            wp["go_charge"] = True                               # 5.1: tới nơi thì vào bước sạc, không chỉ đứng ở trạm
        # 5.1: đi trên bản đồ ĐANG CHẠY. Trước đây lấy bản đồ đang chọn ở trang Bản đồ: khác nhau là Nav2 khởi động lại, xe mất định vị
        self._run_navigation_mission([wp], self._active_map_path())

    def _active_map_path(self) -> str:
        """Bản đồ Nav2 đang chạy; Nav2 chưa chạy thì bản đồ đang chọn ở trang Bản đồ."""
        if self.live_map.path:
            return self.live_map.path                          # 5.5.5: tầng xe đang đứng, không phải tầng lúc mở Nav2
        if self._nav_launcher.is_running():
            for a in getattr(self._nav_launcher, "current_extra_args", None) or []:
                if str(a).startswith("map:="):
                    return str(a)[5:]
        return getattr(self._nav, "_selected_map_path", "") or ""

    def _on_live_map(self, path: str, old: str):
        """5.5.5: Nav2 vừa chạy trên bản đồ khác (đi thang máy sang tầng khác, Nav2 mở / tắt)."""
        self.acs_share.on_nav_map(path)
        if not path:
            return
        a = getattr(self._nav_launcher, "current_extra_args", None)
        if a and self._nav_launcher.is_running():              # lần chạy sau so với bản đồ THẬT: cùng tầng thì không khởi động lại Nav2, khác tầng thì không chạy nhầm
            self._nav_launcher.current_extra_args = [f"map:={path}" if str(v).startswith("map:=") else v for v in a]
        nav = self._nav
        if old and nav._selected_map_path and not nav._waypoints and not nav.map_widget.is_editing() and MM.same_file(nav._selected_map_path, old):
            nav.load_map_path(path)                            # đang xem bản đồ của xe: đi theo xe. Đang soạn lộ trình thì để yên
        for m in (nav.map_widget, self._routes.map_widget):
            m.update()
        self._publish_charge_stations()
        if old:
            self._toasts.show_toast(T("Xe đã chuyển sang bản đồ {}", self._live_map_name(path)), "info", 6000)

    def _live_map_name(self, path: str) -> str:
        try:
            r = next(r for r in self._fleet_map_registry.list_maps() if str(r.get("map_id")) == self.acs_share.nav_map_id)
            return str(r.get("name") or r["map_id"])
        except (StopIteration, KeyError, TypeError):
            return os.path.splitext(os.path.basename(path))[0]

    def _schedule_tick(self):
        if not self._schedule.auto_enabled():
            return
        for job in self._schedule.scheduler.due():
            route = RM.get_route(job["route_id"])
            if route:
                audit_log.audit("schedule_due", job.get("route_name", ""))
                self._schedule.enqueue(route)
        self._try_run_queue()

    def _try_run_queue(self, manual: bool = False):
        """Run the next queued route. Automatic runs never bypass the safety checks."""
        if self._mission_running or not self._schedule.queue:
            if not self._schedule.queue:
                self._queue_run_active = False
            return
        if manual:
            self._queue_run_active = True
        elif not (self._queue_run_active or self._schedule.auto_enabled()):
            return
        if not manual:
            blocked = self._estop_active or any(
                (not c.ok) and c.blocking for c in self.health.checks())
            if blocked:
                self.alarms.raise_alarm("schedule.blocked", "warn", tr("sc_blocked"), "Schedule")
                return
            self.alarms.clear_alarm("schedule.blocked")
            self._skip_preflight_once = True      # checks were just verified above
        route = self._schedule.pop_next()
        if route is None:
            return
        audit_log.audit("queue_run", str(route.get("name", "")))
        self._toasts.show_toast(tr("sc_started", route.get("name", "")), "info", 5000)
        self._run_route_from_list(route)

    def apply_touch_mode(self, on: bool):
        """5.0: nút của các trang cũ to hơn khi đeo găng. Toàn màn hình là thiết lập riêng."""
        self.setStyleSheet("QPushButton{min-height:42px;font-size:16px;} QComboBox,QLineEdit,QSpinBox,QDoubleSpinBox,QTimeEdit{min-height:38px;font-size:16px;}"
                           "QCheckBox{min-height:40px;font-size:16px;}" if on else "")

    # ── Conveyor ─────────────────────────────────────────────────────

    def set_fleet_map_context_callback(self, cb):
        """Set ROS publisher callback for /fleet/map_context."""
        self._fleet_map_context_cb = cb

    def _ensure_route_map_record(self, route: dict) -> dict:
        """Register legacy/new route map and return its canonical Fleet record."""
        mp = self._normalize_map_path(route.get("map_path", ""))
        if not mp or not os.path.exists(mp):
            raise FileNotFoundError(
                T("Route thiếu map .yaml hợp lệ: {}", route.get('map_path', '(trống)'))
            )

        record = self._fleet_map_registry.ensure_registered(
            mp,
            name=str(route.get("name") or os.path.splitext(os.path.basename(mp))[0]),
            preferred_map_id=str(route.get("map_id", "") or ""),
        )
        route["map_id"] = record["map_id"]
        route["map_version"] = int(record.get("map_version", 1))
        route["map_checksum"] = str(record.get("checksum", ""))
        # Canonical Fleet YAML is also used by Nav2, guaranteeing that RViz,
        # Routes and Fleet Monitor read the same origin/resolution/image pair.
        route["map_path"] = str(record["active_yaml"])

        route_id = str(route.get("id", "") or "")
        if route_id:
            try:
                RM.attach_map_context(
                    route_id,
                    map_id=route["map_id"],
                    map_version=route["map_version"],
                    map_path=route["map_path"],
                    map_checksum=route["map_checksum"],
                )
            except Exception as exc:
                print(f"[Fleet auto map] Không migrate được route {route_id}: {exc}")
        return record

    def _on_wp_progress(self, idx: int, status: str):
        """Tiến độ waypoint (từ RoutesPage): tô trên map Navigation nếu đang chạy từ đó, và báo Fleet điểm đang đi."""
        if self._mission_source != "routes":
            try:
                self._nav.map_widget.set_waypoint_status(idx, status)
            except Exception:
                pass
        if status in ("moving", "task", "done"):
            self._fleet_publish_progress(idx + 1)

    def _fleet_publish_progress(self, current: int):
        """Cập nhật waypoint_current cho Fleet (chỉ khi route này đã gắn map context và giá trị đổi)."""
        ctx = getattr(self, "_fleet_ctx_payload", None)
        cb = self._fleet_map_context_cb
        if not ctx or cb is None or ctx.get("waypoint_current") == current:
            return
        ctx["waypoint_current"] = int(current)
        try:
            cb(dict(ctx))
        except Exception as exc:
            print(f"[Fleet] publish tiến độ lỗi: {exc}")

    def _publish_fleet_route_context(self, route: dict, record: dict) -> bool:
        cb = self._fleet_map_context_cb
        if cb is None:
            print("[Fleet auto map] Chưa gắn callback /fleet/map_context")
            return False
        payload = {
            "map_id": str(record["map_id"]),
            "map_version": int(record.get("map_version", 1)),
            "map_checksum": str(record.get("checksum", "")),
            "map_path": str(record["active_yaml"]),
            "route_id": str(route.get("id", "")),
            "route_name": str(route.get("name", "")),
            "waypoint_current": 0,
            "waypoint_total": len(route.get("waypoints", []) or []),
            # 4.16: đường đi gọn để Fleet vẽ lên bản đồ chung (robot vẫn chạy route đầy đủ)
            "route_path": WM.compact_path(route.get("waypoints", []) or []),
            "frame_id": "map",
        }
        self._fleet_ctx_payload = dict(payload)
        try:
            return bool(cb(payload))
        except Exception as exc:
            print(f"[Fleet auto map] Publish map context lỗi: {exc}")
            return False

    def set_conveyor_cmd_callback(self, cb):
        self._conveyor_cmd_cb = cb

    def _on_conveyor_cmd(self, payload: dict):
        if self._conveyor_cmd_cb:
            self._conveyor_cmd_cb(payload)

    def _on_connection_toggle(self):
        self._sidebar.switch(Sidebar.IDX_NAV)

    # ── [NEW] Đổi người vận hành ─────────────────────────────────────

    def _on_switch_user_clicked(self):
        audit_log.audit("switch_user")
        """
        Nút "Đổi người vận hành" trên Home. Nếu mission đang chạy, hỏi
        xác nhận trước vì đổi user sẽ dừng mission (tránh robot chạy vô
        chủ khi HMI đã đóng để đăng nhập lại). ROS node vẫn giữ nguyên,
        chỉ MainWindow bị đóng và LoginDialog mở lại — xem agv_hmi/main.py.
        """
        if self._mission_running:
            reply = QMessageBox.question(
                self, tr("home_switch_user"),
                T("Đang chạy lộ trình. Dừng lộ trình và đổi người vận hành?"),
                QMessageBox.StandardButton.Yes | QMessageBox.StandardButton.No)
            if reply != QMessageBox.StandardButton.Yes:
                return
            self._stop_mission()
        else:
            reply = QMessageBox.question(
                self, tr("home_switch_user"),
                T("Quay về màn hình đăng nhập để đổi người vận hành?"),
                QMessageBox.StandardButton.Yes | QMessageBox.StandardButton.No)
            if reply != QMessageBox.StandardButton.Yes:
                return
        # [FIX] Đánh dấu đây là đóng cửa sổ để đổi người vận hành —
        # closeEvent() sẽ dựa vào cờ này để KHÔNG gọi app.quit().
        self._switching_user = True
        self.switch_user_signal.emit()

    # ── Map save ──────────────────────────────────────────────────────

    def _do_save_map(self, path: str):
        audit_log.audit("map_save", path)
        if not self.map_saver:
            return
        ok = self.map_saver.save(path)
        record = None
        if ok:
            yaml_path = path if str(path).lower().endswith(".yaml") else path + ".yaml"
            MapLibraryPage.save_thumbnail(yaml_path, self._mapping.map_widget)
            try:
                # Every newly created Mapping result receives a new random Mxxxxx ID.
                record = self._fleet_map_registry.register_new_map(
                    yaml_path,
                    name=os.path.splitext(os.path.basename(yaml_path))[0],
                )
            except Exception as exc:
                print(f"[Fleet auto map] Đăng ký map mới thất bại: {exc}")

        if ok and record:
            self._sidebar.set_ros_status(
                f"{tr('map_saved')}: {record['map_id']} v{record.get('map_version', 1)}",
                True,
            )
        else:
            self._sidebar.set_ros_status(
                tr("map_saved") if ok else tr("map_save_fail"),
                ok,
            )
        self._maplib.refresh()

    def _load_map_to_nav(self, path: str):
        ok = self._nav.load_map_path(path) if hasattr(self._nav, "load_map_path") else False
        if ok:
            self._sidebar.switch(Sidebar.IDX_NAV)
        else:
            self._sidebar.set_ros_status(T("Không load được map đã chọn"), ok=False)

    # ── Normalize map path ────────────────────────────────────────────

    def _normalize_map_path(self, path: str) -> str:
        path = os.path.expanduser(str(path or "").strip())
        if not path: return ""
        if os.path.exists(path): return path
        root, ext = os.path.splitext(path)
        if ext.lower() == ".pgm" and os.path.exists(root + ".yaml"):
            return root + ".yaml"
        if not ext and os.path.exists(path + ".yaml"):
            return path + ".yaml"
        return path

    # ── Route save / edit ─────────────────────────────────────────────

    def _save_and_share(self, name: str, map_path: str, wps: list, route_id: str = ""):
        """5.5.4: nút Lưu và gửi lên ACS ở trang Xem và lái."""
        had = {r["id"] for r in RM.load_all()}
        self._save_route(name, map_path, wps, route_id)
        rt = RM.get_route(route_id) if route_id else next((r for r in RM.load_all() if r["id"] not in had), None)
        if rt is not None:
            self.acs_share.share_route(rt)

    def _save_route(self, name: str, map_path: str,
                    wps: list, route_id: str = ""):
        mp = self._normalize_map_path(map_path)
        if not mp or not os.path.exists(mp):
            self._sidebar.set_ros_status(
                T("Không lưu: route thiếu map hợp lệ"), ok=False)
            return

        try:
            record = self._fleet_map_registry.ensure_registered(
                mp,
                name=os.path.splitext(os.path.basename(mp))[0],
            )
        except Exception as exc:
            self._sidebar.set_ros_status(
                T("Không đăng ký được map Fleet: {}", exc), ok=False)
            return

        canonical_mp = str(record["active_yaml"])
        map_id = str(record["map_id"])
        map_version = int(record.get("map_version", 1))
        map_checksum = str(record.get("checksum", ""))

        if route_id:
            ok = RM.update_route(
                route_id,
                name,
                canonical_mp,
                wps,
                map_id=map_id,
                map_version=map_version,
                map_checksum=map_checksum,
            )
            route = RM.get_route(route_id) or {
                "id": route_id,
                "name": name,
                "map_path": canonical_mp,
                "map_id": map_id,
                "map_version": map_version,
                "map_checksum": map_checksum,
                "waypoints": wps,
            }
            if not ok:
                self._sidebar.set_ros_status(
                    T("Không cập nhật được: {}", name), ok=False)
                return
        else:
            route = RM.create_route(
                name,
                canonical_mp,
                wps,
                map_id=map_id,
                map_version=map_version,
                map_checksum=map_checksum,
            )

        try:
            RM.set_route_field(route["id"], "robot_type", self._nav.robot_type())
        except Exception as exc:
            print(f"[Route] robot_type not saved: {exc}")

        try:
            thumb_dir = os.path.expanduser("~/.agv_hmi/route_thumbnails")
            os.makedirs(thumb_dir, exist_ok=True)
            thumb_path = os.path.join(thumb_dir, f"{route['id']}.png")
            pix = self._nav.map_widget.grab()
            if not pix.isNull():
                pix = pix.scaled(
                    240,
                    160,
                    Qt.AspectRatioMode.KeepAspectRatio,
                    Qt.TransformationMode.SmoothTransformation,
                )
                pix.save(thumb_path, "PNG")
                routes = RM.load_all()
                for saved_route in routes:
                    if saved_route.get("id") == route.get("id"):
                        saved_route["thumbnail_path"] = thumb_path
                        break
                RM.save_all(routes)
        except Exception as exc:
            print(f"[Route thumbnail] save failed: {exc}")

        action = T("Đã cập nhật") if route_id else T("Đã lưu")
        self._sidebar.set_ros_status(
            f"{action}: {name} | Map {map_id} v{map_version}", ok=True)
        self._routes.refresh()

    def _edit_route(self, route: dict):
        if self._role != "engineer":
            self._sidebar.set_ros_status(
                T("Chỉ Engineer được chỉnh sửa route"), ok=False)
            return
        try:
            self._nav.load_route_for_edit(route)
            self._sidebar.switch(Sidebar.IDX_NAV)
        except Exception as e:
            self._sidebar.set_ros_status(
                T("Không mở được route để sửa: {}", e), ok=False)

    # ── Route run from list ───────────────────────────────────────────

    def _run_route_from_list(self, route: dict):
        """Run a saved route and automatically activate its Fleet map."""
        if self._mission_running:                  # a mission already runs (maybe in the background)
            self._toasts.show_toast(tr("st_busy"), "warn")
            return
        self._mission_source = "routes"
        if self.control.hold(lambda: self._run_route_from_list(route), lambda: self._routes.set_mission_done()):
            return                                                  # 5.5.6: hỏi trước khi đụng tới Nav2 đang chạy việc của ACS
        if not self._preflight():
            try:
                self._routes.set_mission_done()
            except Exception:
                pass
            return
        route = copy.deepcopy(route or {})

        try:
            record = self._ensure_route_map_record(route)
        except Exception as exc:
            self._routes.set_status(str(exc))
            self._sidebar.set_ros_status(T("Route thiếu map hợp lệ"), ok=False)
            try:
                self._routes.set_mission_done()
            except Exception:
                pass
            return

        mp = self._normalize_map_path(route.get("map_path", ""))
        wps = copy.deepcopy(route.get("waypoints", []))
        audit_log.audit("mission_start", str(route.get("name", "")))
        if not self._robot_type_ok(wps):
            try:
                self._routes.set_mission_done()
            except Exception:
                pass
            return
        if not wps:
            self._routes.set_status(T("Route không có waypoint."))
            try:
                self._routes.set_mission_done()
            except Exception:
                pass
            return

        token = self._new_mission_token()
        self._cancel_mission_timers()
        self._clear_route_confirm()
        self._cancel_reason = None
        self._stop_nav_retry()

        # Nav2 receives the canonical active.yaml also used by Fleet Monitor.
        ok, msg = self._ensure_nav_running(mp)
        try:
            self._nav.set_nav_launch_running(ok, msg)
        except Exception:
            pass
        self._sidebar.set_ros_status(msg, ok=ok)
        if not ok:
            self._routes.set_status(msg)
            try:
                self._routes.set_mission_done()
            except Exception:
                pass
            return

        published = self._publish_fleet_route_context(route, record)
        if published:
            self._routes.set_status(
                T("Đã kích hoạt Fleet map {} v{}. Đang chờ Nav2...", record['map_id'], record.get('map_version', 1))
            )
        else:
            self._routes.set_status(
                T("Map đã đăng ký nhưng chưa publish được Fleet context. "
                "Đang chờ Nav2...")
            )
        self._start_nav_retry(wps, token, max_attempts=60)

    # ── Single-timer retry ────────────────────────────────────────────

    def _start_nav_retry(self, wps: list[dict],
                         token: int, max_attempts: int = 60):
        self._nav_retry_wps      = wps
        self._nav_retry_token    = token
        # [FIX-2] Lưu lại tổng attempt để tính đúng số giây đã trôi qua.
        self._nav_retry_total    = max_attempts
        self._nav_retry_attempts = max_attempts
        if self._nav_retry_timer is None:
            self._nav_retry_timer = QTimer(self)
            self._nav_retry_timer.setSingleShot(False)
            self._nav_retry_timer.timeout.connect(self._on_nav_retry_tick)
        self._nav_retry_timer.start(500)

    def _stop_nav_retry(self):
        if self._nav_retry_timer is not None:
            self._nav_retry_timer.stop()
        self._nav_retry_attempts = 0

    def _on_nav_retry_tick(self):
        token = self._nav_retry_token
        if token != self._mission_token:
            self._stop_nav_retry(); return
        if not self.nav_client:
            self._stop_nav_retry()
            self._routes.set_status(T("NavClient chưa được khởi tạo."))
            try: self._routes.set_mission_done()
            except Exception: pass
            return
        if self.nav_client.is_ready(timeout_sec=0.05):
            self._stop_nav_retry()
            self._start_mission(self._nav_retry_wps, token=token)
            return
        self._nav_retry_attempts -= 1

        # [FIX-2] Tính đúng số giây theo interval timer thực tế (500ms/tick)
        # thay vì lấy trực tiếp số tick làm số giây (bug cũ: "1/30s"...
        # "60/30s" — sai đơn vị hoàn toàn).
        total_sec   = int(self._nav_retry_total * 0.5)
        elapsed_sec = int((self._nav_retry_total - self._nav_retry_attempts) * 0.5)
        self._routes.set_status(
            T("Đang chờ Nav2 sẵn sàng... ({}/{}s)", elapsed_sec, total_sec))

        if self._nav_retry_attempts <= 0:
            self._stop_nav_retry()
            # [FIX-2] Phân biệt rõ "không bắt đầu được mission" (Nav2
            # chưa ready, mission chưa hề start) với "mission failed"
            # (mission đã chạy nhưng thất bại giữa chừng) — 2 trạng thái
            # khác nhau, tránh gây hiểu nhầm khi xem log/status.
            self._routes.set_status(
                T("Không bắt đầu được mission: Nav2 action server chưa sẵn sàng sau {}s.\nKiểm tra navigation.launch.py.", total_sec))
            self._sidebar.set_ros_status(T("Nav2 chưa sẵn sàng"), ok=False)
            try: self._routes.set_mission_done()
            except Exception: pass

    # ── Mission control ───────────────────────────────────────────────

    def _new_mission_token(self) -> int:
        self._mission_token += 1
        return self._mission_token

    def _cancel_mission_timers(self):
        for timer in list(self._mission_timers):
            try: timer.stop(); timer.deleteLater()
            except Exception: pass
        self._mission_timers.clear()

    def _mission_active(self, token: int | None = None) -> bool:
        if token is not None and token != self._mission_token:
            return False
        return self._mission_running and not self._mission_paused

    def _set_pause_controls(self, can_pause: bool, paused: bool = False):
        """Đồng bộ Pause/Resume cho đúng page đang sở hữu mission."""
        nav_owner = self._mission_source == "navigation"
        route_owner = self._mission_source == "routes"

        try:
            self._nav._pause_btn.setEnabled(
                bool(nav_owner and can_pause and not paused))
            self._nav._resume_btn.setEnabled(bool(nav_owner and paused))
        except Exception:
            pass

        try:
            manual = route_owner and self._manual_mode
            self._routes._pause_btn.setEnabled(
                bool(route_owner and can_pause and not paused and not manual))
            self._routes._resume_btn.setEnabled(
                bool(route_owner and paused and not manual))
        except Exception:
            pass

    def _schedule_mission_timer(self, delay_ms: int,
                                callback, token: int | None = None):
        timer = QTimer(self); timer.setSingleShot(True)
        def _wrapped():
            try:
                if timer in self._mission_timers:
                    self._mission_timers.remove(timer)
                timer.deleteLater()
            except Exception: pass
            if not self._mission_active(token): return
            callback()
        timer.timeout.connect(_wrapped)
        self._mission_timers.append(timer)
        timer.start(max(0, int(delay_ms)))

    def _clear_route_confirm(self):
        try:
            if hasattr(self._routes, "clear_confirm"):
                self._routes.clear_confirm()
        except Exception: pass

    def _request_route_confirm(self):
        try:
            if hasattr(self._routes, "request_confirm"):
                self._routes.request_confirm(tr("nav_confirm"))
        except Exception: pass

    def _start_mission(self, waypoints: list[dict],
                       token: int | None = None):
        if not waypoints or not self.nav_client:
            return
        ok, why = AP.start_gate(exec_alive=self._exec_alive(), authority=self._exec_authority,
                                acs=self._acs_effective(), isolated=bool(self._standalone.get("isolated")),
                                mode=self._exec_mode)
        if not ok:
            msg = tr(why)
            self._nav.set_status(msg)
            self._nav.set_mission_running(False)
            if self._mission_source == "routes":
                self._routes.set_status(msg)
                try:
                    self._routes.set_mission_done()
                except Exception:
                    pass
            self._toasts.show_toast(msg, "warn", 7000)
            return
        OVERRIDE.set(False)          # an autonomous mission never runs with the safety zones off
        if token is None:
            token = self._new_mission_token()
        else:
            self._mission_token = token

        self._cancel_mission_timers()
        self._clear_route_confirm()
        self._confirm_continue = None
        self._mission_phase = "idle"

        # Reset trạng thái stuck/manual của lần chạy trước.
        self._mission_stuck = False
        self._stuck_wp_idx = -1
        self._manual_pending_action = None
        try:
            self._routes.clear_stuck()
        except Exception:
            pass

        if self._mission_running:
            self._cancel_reason = "restart"
            if self._exec_run:
                self._exec_end()          # order mới sẽ thay order đang chạy bên executive
            self.nav_client.cancel_goal()

        self._mission_wps = copy.deepcopy(waypoints)
        self._mission_idx = 0
        self._mission_running = True
        self._mission_paused = False
        self._cancel_reason = None

        self._nav.set_mission_running(True)
        if self._mission_source == "routes":
            for i in range(len(waypoints)):
                self._routes.set_wp_status(i, WP_PENDING)

            # Chỉ Routes mission được phép đóng/mở route log.
            try:
                if getattr(self._routes, "_active_record", None) is not None:
                    self._routes._stop_logging("cancelled")
            except Exception:
                pass

            if getattr(self._routes, "_current_route", None) is not None:
                try:
                    self._routes._start_logging()
                except Exception as e:
                    print(f"[Mission] _start_logging failed: {e}")

        self._stn_run.docked, self._stn_ran = False, -1
        self._stn_leave = WM.SM.standing_in(self._mission_wps, self._nav._pose_now)      # xe đang nằm trong giá: ra trước đã
        if any(WM.SM.of(w) for w in self._mission_wps):                        # 5.5: lộ trình có điểm vào giá theo mốc
            self.dock_prog.want()
        if self._exec_start_if_enabled(token):
            return
        self._run_next(token=token)

    def _run_next(self, token: int | None = None):
        if not self._mission_active(token):
            return
        if self._mission_idx >= len(self._mission_wps):
            self._on_mission_done()
            return

        if self._stn_run.docked and self._stn_ran == self._mission_idx:        # 5.5: thử lại sau khi kẹt lúc RA khỏi giá: ra tiếp, không vào lại
            self._advance(token=token)
            return
        if self._stn_leave:
            def out():
                self._stn_leave = None; self._run_next(token=self._mission_token)
            self._station_go("leave", self._stn_leave, out)
            return
        self._mission_phase = "moving"
        self._set_pause_controls(can_pause=True, paused=False)

        wp = self._mission_wps[self._mission_idx]
        idx = self._mission_idx
        msg = tr("nav_going", _wp_disp(wp), wp["x"], wp["y"])
        self._nav.set_status(msg)
        if self._mission_source == "routes":
            self._routes.set_status(msg)
            self._routes.set_wp_status(idx, WP_MOVING)

        t = self._mission_token
        try:                                     # 4.23: hướng thật tại điểm (trước đây luôn 0)
            gx, gy, yaw = WM.nav_pose(self._mission_wps, idx)      # 5.5: điểm nhận hàng -> Nav2 chỉ tới điểm chờ
        except (KeyError, TypeError, ValueError, IndexError):
            gx, gy, yaw = wp["x"], wp["y"], 0.0
        self._goal_seq += 1
        q = self._goal_seq
        self.nav_client.send_goal(
            gx, gy, yaw,
            on_result=lambda ok, t=t, q=q: q == self._goal_seq and self._nav_result_signal.emit(ok, t),
            on_feedback=lambda d, t=t, q=q: q == self._goal_seq and self._nav_feedback_signal.emit(
                idx + 1, d, t),
        )

    def _on_feedback(self, n: int, dist: float, token: int = None):
        if token is not None and token != self._mission_token:
            return
        if not self._mission_running:
            return
        msg = tr("nav_remaining", n, dist)
        self._nav.set_status(msg)
        if self._mission_source == "routes":
            self._routes.set_status(msg)
        if self._pass_through_due(n - 1, dist):          # 4.27.2: bộ chạy cục bộ cũng đi qua điểm giao, không dừng
            self._goal_seq += 1                          # kết quả "bị thay" của goal cũ sẽ bị bỏ qua
            self._on_wp_result(True, token)

    def _pass_through_due(self, idx: int, dist: float) -> bool:
        """Điểm idx là điểm đi qua (không task, không phải điểm dừng) và còn ≤ tầm nhìn trước RPP (v × 1.5 s, 0.6..2.5 m)."""
        # 4.28.1: bộ chạy dự phòng không đi theo làn -> KHÔNG cua sớm (cua sớm tự do làm xe bỏ qua giao lộ cũ,
        # có khi đi chéo cách giao lộ vài mét). Luôn tới tâm giao lộ rồi quay (bản cua sớm: xem overlay 4.27.2).
        return False

    def _on_wp_result(self, success: bool, token: int = None):
        if token is not None and token != self._mission_token:
            return
        if not self._mission_running:
            return

        if not success:
            if self._mission_paused or self._cancel_reason in (
                    "pause", "stop", "restart"):
                return

            self._set_pause_controls(can_pause=False, paused=False)

            # Navigation test mission không được ghi log hoặc điều khiển
            # repeat state của RoutesPage.
            if self._mission_source != "routes":
                self._mission_running = False
                self._mission_phase = "idle"
                self._nav.set_status(tr("nav_failed"))
                self._nav.set_mission_running(False)
                self._cancel_mission_timers()
                self._clear_route_confirm()
                return

            # Routes mission: giữ tiến độ và chuyển sang STUCK.
            idx = self._mission_idx
            self._mission_phase = "stuck"
            self._mission_stuck = True
            self._stuck_wp_idx = idx
            self._routes.set_wp_status(idx, WP_STUCK)
            label = (_wp_disp(self._mission_wps[idx])
                     if 0 <= idx < len(self._mission_wps) else "?")
            msg = T("⚠ Gặp sự cố tại điểm {} — xem lựa chọn bên dưới", label)
            self._nav.set_status(msg)
            self._routes.on_mission_stuck(label)
            self._notify_away(tr("mb_stuck_toast", label), "error", 10000)
            return

        idx = self._mission_idx
        self._mission_phase = "task"
        self._set_pause_controls(can_pause=False, paused=False)
        if self._mission_source == "routes":
            self._routes.set_wp_status(idx, WP_TASK)
        st = WM.SM.of(self._mission_wps[idx])                                  # 5.5: vào giá theo mốc rồi mới làm việc
        if st and self._stn_ran != idx:
            self._station_go("dock", st, lambda: self._on_wp_result(True, self._mission_token))
            return
        tasks = self._mission_wps[idx].get("tasks", [])

        if self._mission_source == "routes" and self._manual_mode:
            self._mission_phase = "manual_wait"
            label = _wp_disp(self._mission_wps[idx])
            self._manual_pending_action = ("task", idx)
            if tasks:
                self._routes.manual_prompt(tr("manual_step_task", label))
            else:
                self._routes.manual_prompt(tr("manual_step_confirm", label))
            return

        if tasks:
            self._execute_tasks(
                tasks, on_done=self._advance, token=self._mission_token)
        else:
            self._advance(token=self._mission_token)

    def _execute_tasks(self, tasks: list[dict], on_done,
                       token: int | None = None):
        if not self._mission_active(token):
            return
        self._mission_phase = "task"
        self._set_pause_controls(can_pause=False, paused=False)
        if not tasks:
            on_done(token=token)
            return
        sequential = [
            t for t in tasks
            if t.get("order") != "parallel" or t.get("type") == "confirm"
            or str(t.get("type", "")).startswith("fork_")
        ]
        parallel = [
            t for t in tasks
            if t.get("order") == "parallel" and t.get("type") != "confirm"
            and not str(t.get("type", "")).startswith("fork_")
        ]
        delays = []
        for task in parallel:
            d = self._execute_single_task(task, token=token)
            if isinstance(d, int):
                delays.append(d)
        wait_ms = max(delays, default=0)

        def _after():
            self._run_sequential(sequential, 0, on_done, token=token)

        if wait_ms > 0:
            self._schedule_mission_timer(wait_ms, _after, token=token)
        else:
            _after()

    def _run_sequential(self, tasks: list[dict], idx: int,
                        on_done, token: int | None = None):
        if not self._mission_active(token): return
        if idx >= len(tasks): on_done(token=token); return
        task = tasks[idx]
        if task.get("type", "") == "confirm":
            self._confirm_continue = (tasks, idx + 1, on_done, token)
            self._routes.set_task_status(T("⏸ Chờ xác nhận"))
            self._nav.set_status(tr("nav_confirm"))
            self._routes.set_status(
                T("⏸ Chờ người vận hành xác nhận để tiếp tục."))
            self._notify_away(tr("mb_confirm_toast"), "warn", 10000)
            self._request_route_confirm(); return
        if str(task.get("type", "")).startswith("fork_"):
            self._start_fork_task(task, tasks, idx + 1, on_done, token)
            return
        delay = self._execute_single_task(task, token=token)
        if delay is None: return
        self._schedule_mission_timer(
            max(0, delay),
            lambda: self._run_sequential(tasks, idx + 1, on_done, token=token),
            token=token)

    def _confirm_task_continue(self):
        cont = self._confirm_continue
        self._confirm_continue = None; self._clear_route_confirm()
        if not cont: return
        if cont == ("exec",):
            self._exec_send("CONFIRM")
            return
        tasks, idx, on_done, token = cont
        if not self._mission_active(token): return
        self._run_sequential(tasks, idx, on_done, token=token)

    def _execute_single_task(self, task: dict,
                             token: int | None = None) -> int | None:
        if not self._mission_active(token): return 0
        t = task.get("type", "")
        self._routes.set_task_status(f"▶ {t}")
        if t == "conveyor":
            ids  = task.get("conveyor_ids", [1])
            mode = task.get("conveyor_mode", "receive")
            by_id = task.get("conveyor_mode_by_id") or {}                  # 4.24.1
            for cid in ids:
                payload = {
                    "conveyor_id": cid, "mode": by_id.get(str(cid), mode),
                    "speed": task.get("speed", 75),
                    "duration": task.get("duration", 5.0),
                }
                if self._conveyor_cmd_cb:
                    self._conveyor_cmd_cb(payload)
            try: self._routes.notify_cargo_delivered(len(ids))
            except AttributeError: pass
            return int(float(task.get("duration", 5.0)) * 1000)
        if t == "wait":
            delay = int(task.get("delay", 3))
            self._routes.set_status(tr("nav_stopping", delay))
            return delay * 1000
        if t == "buzzer":
            if self._conveyor_cmd_cb:
                self._conveyor_cmd_cb({"type": "buzzer"})
            return 500
        if t == "io":
            if self._conveyor_cmd_cb:
                self._conveyor_cmd_cb({"type": "io"})
            return 200
        return 0

    def _advance(self, token: int | None = None):
        if not self._mission_active(token):
            return
        idx = self._mission_idx
        if not (0 <= idx < len(self._mission_wps)):
            return
        if self._stn_run.docked and self._stn_ran == idx:                      # 5.5: xong việc -> ra khỏi giá theo đường ra rồi mới đi tiếp
            self._station_go("undock", WM.SM.of(self._mission_wps[idx]), lambda: self._advance(token=self._mission_token))
            return
        self._stn_ran = -1
        if self._mission_source == "routes":
            self._routes.set_wp_status(idx, WP_DONE)
            self._routes.set_task_status("—")
        self._clear_route_confirm()
        self._mission_idx += 1
        self._run_next(token=token)

    # ── 5.5: vào / ra giá theo mốc (bộ chạy dự phòng) ───────────────────────
    _stn_ran = -1                 # điểm mà xe ĐÃ vào giá xong
    _dock_told = None
    _stn_leave = None             # lúc bấm Chạy, xe đang nằm trong giá của điểm này

    def _leave_rack(self, st: dict):
        """5.5.1: nút Ra khỏi giá. Bấm lần nữa khi đang ra thì dừng."""
        if self._stn_run.busy():
            self._stn_run.cancel(); self._nav.set_leaving(False); self._nav.set_status(tr("nav_stopped")); return
        if self._mission_running:
            self._stop_mission()

        def done(ok: bool, text: str):
            self._nav.set_leaving(False); msg = T("Xe đã ra khỏi giá.") if ok else T("Không ra được khỏi giá: {}", text)
            self._nav.set_status(msg); self._toasts.show_toast(msg, "ok" if ok else "error", 8000)

        def go():
            self._nav.set_leaving(True); self._nav.set_status(T("Đang ra khỏi giá…")); self._stn_run.start("leave", st, done)
        self.dock_prog.want(); self._to_auto(go)

    def _station_go(self, cmd: str, st: dict, then):
        tok, idx = self._mission_token, self._mission_idx
        self._mission_phase = "task"; self._set_pause_controls(can_pause=False, paused=False)
        msg = T("Đang vào giá theo mốc…") if cmd == "dock" else T("Đang ra khỏi giá…")
        self._nav.set_status(msg)
        if self._mission_source == "routes":
            self._routes.set_status(msg)

        def done(ok: bool, text: str):
            if tok != self._mission_token or not self._mission_running:
                return
            if ok:
                self._stn_ran = idx if cmd == "dock" else -1
                then(); return
            if cmd == "dock":
                self._stn_run.docked, self._stn_leave = False, st               # vào hỏng: thử lại là ra khỏi giá, về điểm chờ rồi vào lại
            self._toasts.show_toast((T("Không vào được giá: {}", text) if cmd == "dock" else T("Không ra được khỏi giá: {}", text)), "error", 10000)
            self._on_wp_result(False, tok)
        self._stn_run.start(cmd, st, done)

    # ── [E] Manual mode: xử lý task xong → chờ bước "di chuyển kế" ──────

    def _manual_after_task_done(self, token: int | None = None):
        """Dừng chờ operator sau khi task của waypoint hiện tại hoàn tất."""
        if token is not None and token != self._mission_token:
            return
        if not self._mission_running:
            return

        self._mission_phase = "manual_wait"
        self._set_pause_controls(can_pause=False, paused=False)
        idx = self._mission_idx
        self._routes.set_task_status("—")
        self._clear_route_confirm()

        self._manual_pending_action = ("move", idx)
        next_idx = idx + 1
        if next_idx < len(self._mission_wps):
            next_label = _wp_disp(self._mission_wps[next_idx])
            self._routes.manual_prompt(tr("manual_step_move", next_label))
        else:
            self._routes.manual_prompt(tr("manual_step_finish"))

    def _on_manual_continue(self):
        """Thực hiện đúng một bước Manual đang chờ."""
        if self._mission_source != "routes" or not self._manual_mode:
            return
        if self._manual_pending_action is None:
            return

        if self._exec_run:
            self._manual_pending_action = None
            self._mission_phase = "task"
            self._exec_send("CONFIRM")
            return

        kind, idx = self._manual_pending_action
        self._manual_pending_action = None

        if kind == "task":
            tasks = (self._mission_wps[idx].get("tasks", [])
                     if 0 <= idx < len(self._mission_wps) else [])
            if tasks:
                self._execute_tasks(
                    tasks,
                    on_done=self._manual_after_task_done,
                    token=self._mission_token,
                )
            else:
                self._manual_after_task_done(token=self._mission_token)

        elif kind == "move":
            # Task tại WP hiện tại đã xong: đánh dấu WP hiện tại DONE,
            # tăng mission_idx rồi mới gửi goal WP kế tiếp.
            self._advance(token=self._mission_token)

        elif kind == "move_after_skip":
            # _on_skip_wp() đã tăng mission_idx. Không được gọi _advance()
            # vì sẽ đánh dấu nhầm WP kế tiếp DONE và bỏ qua thêm một điểm.
            self._run_next(token=self._mission_token)

    def _on_mode_changed(self, manual: bool):
        """RoutesPage đổi Auto/Manual — chỉ có tác dụng khi mission rảnh
        (RoutesPage đã tự khoá 2 nút này trong lúc đang chạy)."""
        self._manual_mode = manual

    # ── [D] Stuck-handling: Thử lại / Bỏ qua / Huỷ ──────────────────────

    def _on_retry_wp(self):
        """Gửi lại đúng goal của waypoint đang dở — Nav2 tự replan từ
        vị trí hiện tại của robot (kể cả sau khi operator lái tay)."""
        if not self._mission_stuck: return
        idx = self._stuck_wp_idx
        self._mission_stuck = False
        self._stuck_wp_idx = -1
        self._routes.clear_stuck()
        if not (0 <= idx < len(self._mission_wps)):
            return
        if self._exec_run:
            self._routes.set_wp_status(idx, WP_MOVING)
            self._mission_phase = "moving"
            self._exec_send("RETRY_STEP")
            return
        self._routes.set_wp_status(idx, WP_MOVING)
        wp = self._mission_wps[idx]
        msg = tr("nav_going", _wp_disp(wp), wp.get("x", 0.0), wp.get("y", 0.0))
        self._nav.set_status(msg); self._routes.set_status(msg)
        self._run_next(token=self._mission_token)

    def _on_skip_wp(self):
        """Bỏ qua waypoint đang kẹt mà không bỏ nhầm waypoint kế tiếp."""
        if not self._mission_stuck:
            return
        idx = self._stuck_wp_idx
        self._mission_stuck = False
        self._stuck_wp_idx = -1
        self._routes.clear_stuck()
        if not (0 <= idx < len(self._mission_wps)):
            return

        self._routes.set_wp_status(idx, WP_DONE)
        self._mission_idx = idx + 1
        if self._stn_run.docked:                                                # 5.5.1: bỏ qua điểm mà xe còn trong giá thì ra trước đã
            self._stn_leave = WM.SM.of(self._mission_wps[idx])
        self._stn_run.docked, self._stn_ran = False, -1                         # 5.5

        if self._exec_run and self._exec_order is not None:
            # bỏ qua trọn waypoint (kể cả task của nó) như bộ chạy cũ: executive bỏ N step liên tiếp
            self._exec_send("SKIP_STEP", count=OB.count_wp_steps(self._exec_order, idx, self._exec_step))
            return

        if self._mission_idx >= len(self._mission_wps):
            self._on_mission_done()
            return

        if self._manual_mode:
            self._mission_phase = "manual_wait"
            self._set_pause_controls(can_pause=False, paused=False)
            next_label = _wp_disp(self._mission_wps[self._mission_idx])
            self._manual_pending_action = (
                "move_after_skip", self._mission_idx)
            self._routes.manual_prompt(tr("manual_step_move", next_label))
        else:
            self._run_next(token=self._mission_token)

    def _on_cancel_stuck(self):
        """Huỷ mission do lỗi và ghi log failed thay vì cancelled."""
        if not self._mission_stuck:
            return
        self._mission_stuck = False
        self._stuck_wp_idx = -1
        self._routes.clear_stuck()
        self._stop_mission(log_status="failed")

    def _on_mission_done(self):
        source = self._mission_source
        self._mission_running = False
        self._mission_paused = False
        self._mission_phase = "idle"
        self._cancel_reason = None
        self._confirm_continue = None
        self._cancel_mission_timers()
        self._clear_route_confirm()
        self._set_pause_controls(can_pause=False, paused=False)

        self._nav.set_status(tr("nav_done"))
        self._nav.set_mission_running(False)
        self._nav.map_widget.clear_nav_path()
        self._notify_away(tr("mb_done_toast"), "ok", 6000)
        self._update_mission_bar()

        if source == "routes" and self._schedule.queue:
            QTimer.singleShot(2500, self._try_run_queue)
        if source == "routes":
            self._routes.set_status(tr("nav_done"))
            self._routes.map_widget.clear_nav_path()
            try:
                self._routes.on_mission_success()
            except AttributeError:
                self._routes.set_mission_done()

    def _pause_mission(self):
        # Pause task có thể khiến timer bị huỷ rồi task chạy lại từ đầu.
        # Vì vậy chỉ cho Pause khi Nav2 đang di chuyển tới waypoint.
        if not self._mission_running or self._mission_paused:
            return

        if self._mission_phase != "moving":
            msg = T("Chỉ có thể Pause khi robot đang di chuyển.")
            self._nav.set_status(msg)
            if self._mission_source == "routes":
                self._routes.set_status(msg)
            self._set_pause_controls(can_pause=False, paused=False)
            return

        if self._exec_run:
            self._exec_send("PAUSE")
        self._mission_paused = True
        self._phase_paused = "moving"; self._mission_phase = "paused_moving"
        self._cancel_reason = "pause"
        self._cancel_mission_timers()
        self._clear_route_confirm()
        self._confirm_continue = None
        if self.nav_client:
            self.nav_client.cancel_goal()
        self._nav.set_mission_paused(True)
        self._set_pause_controls(can_pause=False, paused=True)
        self._nav.set_status(T("⏸ Đã tạm dừng."))
        if self._mission_source == "routes":
            self._routes.set_status(T("⏸ Đã tạm dừng."))

    def _resume_mission(self):
        if self._mission_running and self._mission_paused:
            self._mission_paused = False
            self._mission_phase = "moving"
            self._cancel_reason = None
            self._nav.set_mission_paused(False)
            self._set_pause_controls(can_pause=True, paused=False)
            if self._exec_run:
                self._exec_send("RESUME")      # executive tự gửi lại goal; HMI không gửi Nav2 trực tiếp
                return
            tok = self._mission_token
            self._to_auto(lambda: self._mission_running and self._mission_token == tok and self._run_next(token=tok))

    def _stop_mission(self, log_status: str = "cancelled"):
        source = self._mission_source
        was_running = self._mission_running
        if self._exec_run:
            self._exec_send("CANCEL")
            self._exec_end()
        if was_running:
            audit_log.audit("mission_stop", log_status)
        self._queue_run_active = False
        self._abort_fork_wait(send_stop=True)
        self._stn_run.cancel(); self._stn_ran, self._stn_leave = -1, None        # 5.5
        self._cancel_reason = "stop"
        self._new_mission_token()
        self._stop_nav_retry()
        self._cancel_mission_timers()
        self._clear_route_confirm()
        self._confirm_continue = None

        self._mission_stuck = False
        self._stuck_wp_idx = -1
        self._manual_pending_action = None
        try:
            self._routes.clear_stuck()
        except Exception:
            pass

        self._mission_running = False
        self._mission_paused = False
        self._mission_phase = "idle"
        self._mission_wps = []
        self._mission_idx = 0
        self._set_pause_controls(can_pause=False, paused=False)

        if self.nav_client:
            self.nav_client.cancel_goal()

        self._nav.set_status(tr("nav_stopped"))
        self._nav.set_mission_running(False)
        self.velocity_signal.emit(0.0, 0.0)
        self._nav.map_widget.clear_nav_path()

        if source == "routes":
            self._routes.set_status(tr("nav_stopped"))
            self._routes.map_widget.clear_nav_path()

            if was_running:
                try:
                    if getattr(self._routes, "_active_record", None) is not None:
                        self._routes._stop_logging(log_status)
                except Exception:
                    pass

            try:
                self._routes.set_mission_done()
            except Exception:
                pass

    # ── 4.13: bộ điều phối agv_executive ─────────────────────────────
    #
    # Khi executive sống, quyền là LOCAL_HMI và robot ở AUTO, mission cục bộ được đổi thành order JSON và giao cho
    # executive (bộ chạy duy nhất trên robot). HMI chỉ phản chiếu /agv/mission/state lên các thành phần UI cũ
    # (trạng thái từng waypoint, kẹt/thử lại/bỏ qua, Manual, xác nhận). Các trường hợp khác dùng bộ chạy cũ như trước.

    def _exec_alive(self) -> bool:
        return self._exec_seen > 0 and (_time.monotonic() - self._exec_seen) < 3.0

    def _acs_effective(self):
        """online | lost | None. Cầu nối MQTT im lặng quá 6 s cũng tính là mất ACS (khớp executive)."""
        if self._acs_state is None:
            return None
        if _time.monotonic() - self._acs_seen > 6.0:
            return "lost"
        return self._acs_state

    def _exec_send(self, action: str, **params):
        if action in ("RESUME", "RETRY_STEP", "SKIP_STEP") and self._exec_mode in ("MANUAL", "MAINTENANCE"):
            self._to_auto(lambda: self._exec_send(action, **params)); return          # 5.1.2: vừa lái tay xong
        self.exec_action_signal.emit(action, json.dumps(params))

    def _exec_end(self):
        self._exec_run = False
        self._exec_parked = False; self._park_idle_t = 0.0
        self._exec_order = None
        self._exec_mirror = None
        self._exec_pending = None

    def _exec_start_if_enabled(self, token) -> bool:
        if self._exec_mode in ("MANUAL", "MAINTENANCE") and self._exec_alive() and AP.use_executive(
                setting=str(prefs.get("exec_mode") or "auto"), exec_alive=True, authority=self._exec_authority, mode="AUTO"):
            mine = self._mission_token                                # 5.1.2: bấm Chạy khi xe còn ở lái tay -> tự về AUTO rồi chạy
            ok = lambda: self._mission_running and self._mission_token == mine
            self._mission_phase = "moving"
            self._to_auto(lambda: ok() and (self._exec_start_if_enabled(token) or self._run_next(token=mine)), lambda: ok() and self._stop_mission("failed"))
            return True
        if not AP.use_executive(setting=str(prefs.get("exec_mode") or "auto"), exec_alive=self._exec_alive(),
                                authority=self._exec_authority, mode=self._exec_mode):
            return False
        routes = self._mission_source == "routes"
        cur = getattr(self._routes, "_current_route", None) if routes else None
        name = str(cur.get("name", "")) if isinstance(cur, dict) else ""
        try:
            order = OB.route_to_order(self._mission_wps, name=name, manual=bool(routes and self._manual_mode), leave=self._stn_leave)
        except (ValueError, KeyError, TypeError) as exc:
            print(f"[Mission] order build failed, dùng bộ chạy cũ: {exc}")
            return False
        if self._mission_wps[-1].get("go_charge"):              # 5.1: đi sạc theo lệnh tay = cùng loại order với xe tự về sạc
            order["order_type"] = "CHARGE"; last = order["steps"][-1]
            order["steps"].append({"step_id": f"S{len(order['steps']) + 1}", "action": "CHARGE_START", "station_id": last["station_id"], "released": True,
                                   "meta": {**last["meta"], "kind": "task"}})
        self._exec_order = order
        self._exec_mirror = ExecMirror(order)
        self._exec_run = True
        self._exec_pending = order["order_id"]
        self._exec_step = 0
        self._mission_phase = "moving"
        self._nav.set_status(tr("exec_sending"))
        if routes:
            self._routes.set_status(tr("exec_sending"))
        self.exec_order_signal.emit(json.dumps(order, ensure_ascii=False))
        oid = order["order_id"]
        QTimer.singleShot(3500, lambda: self._exec_ack_timeout(oid, token))
        return True

    def _exec_ack_timeout(self, order_id: str, token):
        """Executive im lặng (không ack, không MissionState): quay về bộ chạy cũ, không để mission treo."""
        if not (self._exec_run and self._exec_pending == order_id and self._mission_running):
            return
        msg = tr("exec_fallback")
        if WM.lane_settings()["lane"]:                          # 4.28: bộ chạy dự phòng dùng planner, không theo làn
            msg += " " + T("Bộ chạy dự phòng KHÔNG đi theo làn (Nav2 tự tìm đường).")
            self._toasts.show_toast(msg, "warn", 8000)
        self._nav.set_status(msg)
        if self._mission_source == "routes":
            self._routes.set_status(msg)
        self._exec_end()
        self._run_next(token=token if token is not None else self._mission_token)

    def on_exec_mode(self, mode: str, authority: str):
        was = self._exec_mode
        self._exec_mode, self._exec_authority = mode, authority
        if was == "ESTOP" and mode != "ESTOP" and self._soft_stop:             # 5.5.6: đã nhả dừng
            self._soft_stop = False; self.alarms.clear_alarm("estop.soft")
        self.control.on_authority()
        if mode == "AUTO" and self._auto_wait is not None:
            then = self._auto_wait[0]; self._auto_wait = None
            if then:
                QTimer.singleShot(200, then)                          # executive cũng phải nhận tin AUTO trước
        self._refresh_banner()

    def on_acs_link(self, payload: str):
        try:
            d = json.loads(payload); st = str(d.get("state", "")); self._acs_reason = str(d.get("reason", ""))
        except (ValueError, AttributeError):
            return
        self._acs_state = "online" if st == "online" else "lost"
        self._acs_seen = _time.monotonic()
        self._titlebar.set_acs(self._acs_state); self._settings.set_live(acs=self._acs_state)
        self._op_panel.set_link(st == "online")                            # 4.26
        self._refresh_banner()

    def on_standalone_status(self, payload: str):
        try:
            d = json.loads(payload)
        except ValueError:
            return
        self._standalone = d if isinstance(d, dict) else {}
        self._nav.set_autonomy_status(self._standalone)
        self._refresh_banner()

    def on_exec_ack(self, payload: str):
        try:
            d = json.loads(payload)
        except ValueError:
            return
        if not (self._exec_run and self._exec_mirror and d.get("order_id") == self._exec_mirror.order_id):
            return
        self._exec_pending = None
        if d.get("accepted"):
            return
        msg = tr("exec_rejected", d.get("reason", ""))
        self._nav.set_status(msg)
        if self._mission_source == "routes":
            self._routes.set_status(msg)
        self._toasts.show_toast(msg, "error", 8000)
        self._exec_end()                     # bị từ chối: không có gì để CANCEL bên executive
        self._stop_mission(log_status="failed")

    def on_exec_mission(self, ms: dict):
        self._exec_seen = _time.monotonic()
        self._exec_ms = ms
        self._op_panel.set_mission(ms)                                     # 4.26
        self._nav.set_exec_alive(True)
        if self._exec_run and self._exec_mirror is not None and self._exec_follow(ms):
            if ms.get("order_id") == self._exec_mirror.order_id:
                self._exec_pending = None
                self._exec_step = int(ms.get("step", 0))
            self._exec_apply(self._exec_mirror.feed(ms))
        self._show_lane_block(ms)                                          # 4.28
        self._refresh_banner()

    def _exec_follow(self, ms: dict) -> bool:
        """5.1: executive tự đổi order (đi sạc, chạy tiếp, lệnh khác). True = phản chiếu bản tin này như thường."""
        k = EF.classify(ms, self._exec_order or {}, self._exec_pending is None, self._exec_parked)
        if k == EF.PARK:
            if not self._exec_parked:
                self._exec_parked = True; self._park_idle_t = 0.0
                self._set_pause_controls(can_pause=False, paused=False)
                msg = T("Đang gác chuyến này để đi sạc"); self._nav.set_status(msg)
                if self._mission_source == "routes":
                    self._routes.set_status(msg)
            return False
        if k == EF.RESUMED:
            o = EF.resumed_order(self._exec_order or {}, ms)
            if o is None:
                k = EF.REPLACED
            else:
                self._exec_order, self._exec_mirror = o, ExecMirror(o)
                self._exec_pending, self._exec_parked = None, False
                self._toasts.show_toast(T("Sạc xong, xe chạy tiếp chuyến đang dở"), "info", 5000)
                return True
        if k == EF.REPLACED:
            msg = T("Xe đã nhận lệnh khác, chuyến này dừng lại")
            self._toasts.show_toast(msg, "warn", 7000)
            self._exec_end_and_stop("cancelled"); self._nav.set_status(msg)
            return False
        return k == EF.OWN

    def _park_watch(self, st: dict):
        """Chuyến đã gác mà quy trình sạc kết thúc không chạy tiếp (người huỷ sạc, chọn "rảnh chờ lệnh"): kết thúc chuyến trên HMI."""
        if not (self._exec_run and self._exec_parked):
            return
        if str(st.get("state")) not in ("NORMAL", "SUPPRESSED"):
            self._park_idle_t = 0.0; return
        now = _time.monotonic()
        if not self._park_idle_t:
            self._park_idle_t = now
            QTimer.singleShot(3200, lambda: self._park_watch(self._charge_status or {}))
        elif now - self._park_idle_t >= 3.0:                      # đợi 3 s vì tin "chạy tiếp" tới trên topic khác
            self._toasts.show_toast(T("Chuyến đang dở đã bỏ vì xe phải đi sạc"), "warn", 8000)
            self._exec_end_and_stop("cancelled")

    def _show_lane_block(self, ms: dict):
        """4.28: executive đang dừng chờ vật cản trên làn -> báo rõ trên Lộ trình / Điều hướng."""
        import re
        m = re.match(r"lane blocked (\d+)s(.*)", str(ms.get("detail", "")))
        blocked = bool(m) and int(ms.get("state", -1)) != 6          # 6 = STATE_FAILED (đã báo kẹt E043)
        if blocked:
            secs, rest = int(m.group(1)), m.group(2)
            msg = T("⛔ Có vật cản trên làn — xe đang dừng chờ ({} s)", secs)
            if "bypass" in rest:
                msg = T("↪ Vật cản trên làn {} s — cho phép lách, Nav2 đang tìm đường vòng", secs)
            self._nav.set_status(msg)
            if self._mission_source == "routes":
                self._routes.set_status(msg)
            if not getattr(self, "_lane_block_toast", False):
                self._toasts.show_toast(msg, "warn", 5000)
                self._lane_block_toast = True
        else:
            self._lane_block_toast = False

    def _exec_apply(self, events: list):
        routes = self._mission_source == "routes"
        status = {"moving": WP_MOVING, "task": WP_TASK, "done": WP_DONE, "stuck": WP_STUCK}

        def wp_label(i: int) -> str:
            return _wp_disp(self._mission_wps[i]) if 0 <= i < len(self._mission_wps) else "?"

        for ev in events:
            kind = ev[0]
            if kind == "wp_status":
                _, wp, st = ev
                if routes:
                    self._routes.set_wp_status(wp, status[st])
                if st == "moving" and 0 <= wp < len(self._mission_wps):
                    self._mission_idx = wp
                    self._mission_phase = "moving"
                    self._set_pause_controls(can_pause=True, paused=False)
                    w = self._mission_wps[wp]
                    msg = tr("nav_going", _wp_disp(w), w.get("x", 0.0), w.get("y", 0.0))
                    self._nav.set_status(msg)
                    if routes:
                        self._routes.set_status(msg)
                elif st == "task":
                    self._mission_idx = max(wp, 0)
                    if self._mission_phase not in ("manual_wait", "stuck"):
                        self._mission_phase = "task"
                    self._set_pause_controls(can_pause=False, paused=False)
            elif kind == "confirm":
                _, wp, ckind, _prompt = ev
                self._mission_idx = max(wp, 0)
                self._set_pause_controls(can_pause=False, paused=False)
                if ckind in ("manual_arrive", "manual_leave") and routes and self._manual_mode:
                    self._mission_phase = "manual_wait"
                    self._manual_pending_action = ("task" if ckind == "manual_arrive" else "move", wp)
                    has_tasks = bool(self._mission_wps[wp].get("tasks")) if 0 <= wp < len(self._mission_wps) else False
                    if ckind == "manual_arrive":
                        self._routes.manual_prompt(tr("manual_step_task" if has_tasks else "manual_step_confirm", wp_label(wp)))
                    elif wp + 1 < len(self._mission_wps):
                        self._routes.manual_prompt(tr("manual_step_move", wp_label(wp + 1)))
                    else:
                        self._routes.manual_prompt(tr("manual_step_finish"))
                else:
                    self._mission_phase = "task"
                    self._confirm_continue = ("exec",)
                    if routes:
                        self._routes.set_task_status(T("⏸ Chờ xác nhận"))
                        self._routes.set_status(T("⏸ Chờ người vận hành xác nhận để tiếp tục."))
                    self._nav.set_status(tr("nav_confirm"))
                    self._notify_away(tr("mb_confirm_toast"), "warn", 10000)
                    self._request_route_confirm()
            elif kind == "stuck":
                wp = ev[1]
                self._set_pause_controls(can_pause=False, paused=False)
                if not routes:                                  # test waypoint trên Navigation: như bộ chạy cũ, kết thúc
                    self._nav.set_status(tr("nav_failed"))
                    self._exec_end_and_stop("failed")
                    return
                self._mission_phase = "stuck"
                self._mission_stuck = True
                self._stuck_wp_idx = wp
                msg = T("⚠ Gặp sự cố tại điểm {} — xem lựa chọn bên dưới", wp_label(wp))
                self._nav.set_status(msg)
                self._routes.on_mission_stuck(wp_label(wp))
                self._notify_away(tr("mb_stuck_toast", wp_label(wp)), "error", 10000)
            elif kind == "paused":
                if not self._mission_paused:
                    self._mission_paused = True
                    self._phase_paused = self._mission_phase
                    self._mission_phase = "paused_moving"
                    self._nav.set_mission_paused(True)
                    self._set_pause_controls(can_pause=False, paused=True)
                    self._nav.set_status(T("⏸ Đã tạm dừng."))
                    if routes:
                        self._routes.set_status(T("⏸ Đã tạm dừng."))
            elif kind == "resumed":
                if self._mission_phase == "paused_moving":              # 5.2: trước đây kẹt ở đây, lần sau không giành lái được nữa
                    self._mission_phase = "task" if getattr(self, "_phase_paused", "") == "task" else "moving"
                if self._mission_paused:
                    self._mission_paused = False
                    self._nav.set_mission_paused(False)
                    self._set_pause_controls(can_pause=True, paused=False)
            elif kind == "restored":
                self._toasts.show_toast(tr("exec_restored"), "warn", 10000)
                self._nav.set_status(tr("exec_restored"))
            elif kind == "done":
                self._exec_end()
                self._on_mission_done()
                return
            elif kind == "cancelled":
                msg = tr("exec_cancelled", ev[1])
                self._nav.set_status(msg)
                self._toasts.show_toast(msg, "warn", 7000)
                self._exec_end_and_stop("cancelled")
                return

    def _exec_end_and_stop(self, log_status: str):
        """Executive đã tự kết thúc order (huỷ/thất bại): dọn UI mà không gửi CANCEL nữa."""
        self._exec_end()
        self._stop_mission(log_status=log_status)

    # ── tự về sạc (4.17) ─────────────────────────────────────────────

    def _charge_startup_publish(self):
        """Gửi lại cấu hình đã áp dụng (nếu có) và danh sách trạm sạc khi HMI khởi động."""
        if prefs.get("charge_cfg_applied") and isinstance(prefs.get("charge_cfg"), dict):
            self.charge_config_signal.emit(json.dumps(CC.sanitize(prefs.get("charge_cfg"))[0]))
        self._publish_charge_stations(force=True)

    def _on_charge_apply(self, cfg: dict):
        audit_log.audit("charge_config", json.dumps(cfg, sort_keys=True))
        self.charge_config_signal.emit(json.dumps(cfg))
        self._publish_charge_stations(force=True)

    def _publish_charge_stations(self, force: bool = False):
        map_path = self._active_map_path()
        payload = json.dumps(CC.charge_stations_payload(ST.load(), map_path), sort_keys=True)
        if force or payload != self._charge_stations_sent:
            self._charge_stations_sent = payload
            self.charge_stations_signal.emit(payload)

    def _charge_housekeeping(self):
        sts = CC.charge_stations_payload(ST.load(), self._active_map_path())
        self._settings.set_live(charge=(self._charge_status, sts, self._exec_mode if self._exec_alive() else ""))
        self._op_panel.has_charger = bool(sts)
        if self._housekeeping_ticks % 5 == 0:
            self._publish_charge_stations()
        if self._charge_status is not None and _time.monotonic() - self._charge_seen > 10.0:
            self._charge_status = None                       # executive không còn báo: ẩn banner, không hiện số liệu cũ
            self._charge_banner.apply_status(None)
            self._settings.charge_box.set_status(None)

    # ── 4.19: đồ thị chung ACS ──────────────────────────────────────
    def on_acs_graph(self, payload: str):
        try:
            d = json.loads(payload)
        except ValueError:
            return
        if isinstance(d, dict):
            self._nav.on_acs_graph(d)

    def on_dock_status(self, payload: str):
        """4.23: /agv/dock/status -> trang Navigation (kết quả dạy vị trí)."""
        self._nav.on_dock_status(payload)
        try:                                                                   # 5.5: bộ chạy dự phòng chờ kết quả vào / ra giá
            d = json.loads(payload)
            if d.get("state") == "FAILED" and d.get("cmd") in ("dock", "undock", "leave") and not str(d.get("id", "")).startswith("hmi-") and d.get("id") != self._dock_told:
                self._dock_told = d.get("id")                                  # 5.5.1: executive đang chạy: nói cho người đứng cạnh xe biết phải làm gì
                self._toasts.show_toast(dock_help(str(d.get("error_code") or ""), str(d.get("detail") or "")), "error", 12000)
            self._stn_run.on_status(d)
        except (ValueError, AttributeError):
            pass

    def on_acs_route_ack(self, payload: str):
        try:
            d = json.loads(payload)
        except ValueError:
            return
        if not isinstance(d, dict):
            return
        self._nav.on_acs_ack(d)
        st = d.get("status", "")
        if st in ("published", "rejected", "needs_review", "invalid"):
            from agv_hmi.core import acs_graph as AG
            level = "info" if st == "published" else ("warn" if st == "needs_review" else "error")
            self._toasts.show_toast(AG.describe_ack(d), level, 6000)

    def on_charge_status(self, payload: str):
        try:
            d = json.loads(payload)
        except ValueError:
            return
        if not isinstance(d, dict):
            return
        self._charge_status, self._charge_seen = d, _time.monotonic()
        prev = getattr(self, "_charge_prev_state", "NORMAL")
        self._charge_banner.apply_status(d)
        self._settings.charge_box.set_status(d)
        self._park_watch(d)
        st = str(d.get("state", "NORMAL"))
        if st != prev:                                       # chỉ thông báo khi đổi trạng thái
            self._charge_prev_state = st
            if st == "GOING":
                self._toasts.show_toast(tr("bc_going_emg" if d.get("emergency") else "bc_going",
                                           "?" if d.get("pct") is None else f"{d['pct']:.0f}", d.get("target") or "?"),
                                        "error" if d.get("emergency") else "warn", 6000)
            elif st == "FAULT":
                self._toasts.show_toast(tr("bc_fault", "?" if d.get("pct") is None else f"{d['pct']:.0f}"), "error", 9000)
            elif st == "NORMAL" and prev == "CHARGING":
                self._toasts.show_toast(tr("bc_charged", "?" if d.get("pct") is None else f"{d['pct']:.0f}"), "info", 5000)
        self.alarms.set_condition("charge.fault", st == "FAULT", "error", tr("bc_fault", "?"), "Charge")

    def on_plc_io(self, online: bool, sensor_mask: int, pio_in_mask: int):
        self._settings.charge_box.set_plc(online, sensor_mask, pio_in_mask)

    # ── 4.29: PLC I/O ────────────────────────────────────────────────

    def _open_plc(self):
        if self._role == "engineer":
            self._sidebar.switch(Sidebar.IDX_DIAG)
            self._diag.open_plc_tab()
        else:
            self._sidebar.switch(Sidebar.IDX_HOME)

    def _plc_test_context(self):
        tw = getattr(self, "_odom_twist", None)
        speed = None if tw is None else (tw[0], tw[1], _time.monotonic() - tw[2])
        return (self._role == "engineer", bool(self._mission_running),
                (self._exec_mode or "") if self._exec_alive() else "", speed)

    def _on_plc_test_cmd(self, payload: dict):
        audit_log.audit("plc_output_test", json.dumps(payload))
        self.plc_test_signal.emit(payload)

    def _on_plc_light_test(self, mask: int):
        """Bật thử một đèn; -1 = trả lại đèn theo trạng thái xe."""
        self.light_mask_signal.emit(mask if mask >= 0 else max(0, int(self._last_tower_mask or 0)))

    def on_plc_state(self, d: dict):
        if d.get("online") and d.get("raw_valid") and d["x_mask"] != getattr(self, "_x_last", None):       # 5.0: đèn cảm biến theo đầu nối đã khai báo
            self._x_last = d["x_mask"]; self._home.feed_plc(d["x_mask"]); self._conveyor.feed_plc(d["x_mask"])
        self._diag.plc_view.feed(d)
        self.alarms.set_condition("plc.relay_fault", d["online"] and d["relay_fault"], "critical",
                                  T("Nhấn dừng khẩn nhưng rơ-le an toàn không nhả"), "PLC")
        for i in range(4):
            self.alarms.set_condition(f"plc.conveyor_fault.{i + 1}", bool(d["online"] and d["fault_mask"] >> i & 1), "error",
                                      T("Băng tải {} báo lỗi: hàng kẹt hoặc chạy quá giờ", i + 1), "PLC")

    def on_plc_cmd_result(self, d: dict):
        text = self._diag.plc_view.feed_result(d)
        if text:
            self._toasts.show_toast(text, "warn", 6000)

    def _plc_watch(self):
        """Node cầu PLC chết thì không ai báo 'offline' nữa: HMI tự nhận ra khi hết dữ liệu."""
        view = self._diag.plc_view
        self._titlebar.set_plc_chip(view.level())
        if view.stale() and self.health.plc_online:
            self.on_plc_connection_update("offline")

    # ── banner quyền điều phối ───────────────────────────────────────

    def _refresh_banner(self):
        alive = self._exec_alive()
        self._nav.set_exec_alive(alive)
        model = AP.banner_state(exec_alive=alive, authority=self._exec_authority, mode=self._exec_mode,
                                acs=self._acs_effective(), status=self._standalone, busy=self._mission_running)
        self._auth_banner.apply(model, (self._standalone.get("program", ""), self._standalone.get("cycles", 0)))

    def _banner_take_local(self):
        self.control.take()

    def _banner_isolate(self, on: bool):
        if on:
            box = QMessageBox(QMessageBox.Icon.Warning, tr("bn_btn_isolate"), tr("bn_iso_confirm"),
                              QMessageBox.StandardButton.Yes | QMessageBox.StandardButton.No, self)
            if box.exec() != QMessageBox.StandardButton.Yes:
                return
        self.standalone_ctl_signal.emit(json.dumps({"cmd": "isolate", "on": bool(on)}))

    def _banner_handback(self):
        self.standalone_ctl_signal.emit(json.dumps({"cmd": "handback"}))

    def _banner_set_auto(self):
        self._to_auto()

    # ── Window controls ───────────────────────────────────────────────

    def _toggle_maximize(self):
        """Phóng to hết màn hình / về cỡ cửa sổ cũ. Đang toàn màn hình thì thoát toàn màn hình."""
        if self.isFullScreen():
            self.set_fullscreen(False)
        elif self.isMaximized():
            self.showNormal()
        else:
            self.showMaximized()

    def _ask_close(self):
        """5.1: nút X. Đóng app sẽ dừng chuyến và tắt Nav2 do app mở, nên luôn hỏi lại."""
        ms = self._exec_ms if self._exec_alive() else {}
        busy = self._mission_running or int(ms.get("state", 0) or 0) in (1, 2, 3, 8) or abs(self._status_state()["speed"]) > 0.03
        nav = self._nav_launcher.is_running() or self._mapping._launcher.is_running()
        text = T("Xe đang làm việc. Đóng ứng dụng sẽ dừng xe và huỷ chuyến này.") if busy else T("Nav2 do ứng dụng mở cũng sẽ tắt.") if nav else T("Xe đang đứng yên, không có việc nào bị ảnh hưởng.")
        box = QMessageBox(QMessageBox.Icon.Warning if busy else QMessageBox.Icon.Question, T("Đóng ứng dụng?"), text, parent=self)
        yes = box.addButton(T("Đóng ứng dụng"), QMessageBox.ButtonRole.DestructiveRole)
        no = box.addButton(T("Ở lại"), QMessageBox.ButtonRole.RejectRole); box.setDefaultButton(no); box.setEscapeButton(no)
        box.exec()
        if box.clickedButton() is yes:
            self.close()

    def closeEvent(self, ev):
        """Dọn process và thoát Qt, trừ trường hợp đổi người vận hành."""
        try:
            OVERRIDE.set(False)
        except Exception:
            pass
        try:
            self.shutdown_processes()
        except Exception as e:
            print(f"[MainWindow] Shutdown failed: {e}")

        try:
            self._mes.stop()
            if not (self.isFullScreen() or self.isMaximized()):
                prefs.set("ui_window", [self.width(), self.height()])
        except Exception:
            pass
        super().closeEvent(ev)

        if ev.isAccepted() and not self._switching_user:
            app = QApplication.instance()
            if app is not None:
                # Tránh gọi quit lồng ngay bên trong closeEvent stack.
                QTimer.singleShot(0, app.quit)

    def resizeEvent(self, ev):
        super().resizeEvent(ev)
        if hasattr(self, "_toasts"):
            self._toasts.reposition()
        if hasattr(self, "acs_commands"):
            self.acs_commands.card.place()

    def changeEvent(self, ev):
        super().changeEvent(ev)
        if ev.type() == QEvent.Type.WindowStateChange and hasattr(self, "_titlebar"):
            self._titlebar.set_maximized(self.isMaximized() or self.isFullScreen())

    # ── 4.7.0: sidebar / focus mode ──────────────────────────────────

    def _init_ui_extras(self):
        QShortcut(QKeySequence("Ctrl+B"), self, activated=self.toggle_sidebar)
        QShortcut(QKeySequence("F11"), self, activated=lambda: self.set_fullscreen(not self.isFullScreen()))
        QShortcut(QKeySequence("Esc"), self, activated=self._exit_focus_mode)

    def toggle_sidebar(self):
        """Ctrl+B: ẩn / hiện thanh menu và các khung bên."""
        self.toggle_focus_mode()

    def _exit_focus_mode(self):
        if self._focus_mode:
            self.toggle_focus_mode()

    def toggle_focus_mode(self):
        """Hide the sidebar and every side panel of the current page (maximum map); toggle back."""
        self._focus_mode = not self._focus_mode
        if self._focus_mode:
            self._focus_collapsed = collapse_panels(self._pages.currentWidget(), True)
            self._sidebar.set_hidden(True)
        else:
            self._sidebar.set_hidden(False)
            collapse_panels(self._pages, False,
                            only=[p for p in self._focus_collapsed if p is not None])
            self._focus_collapsed = []
        self._titlebar.set_focus_mode(self._focus_mode)

    # draw path on map widget 
       
    def on_nav_path_update(self, pts: list):
        self._nav.map_widget.update_nav_path(pts)
        self._routes.map_widget.update_nav_path(pts)

    def on_fleet_snapshot_update(self, payload: str):
        """Receive aggregated multi-AGV state from /fleet/snapshot."""
        self._fleet.update_snapshot_json(payload)


    # ── i18n ─────────────────────────────────────────────────────────

    def _retranslate_all(self):
        from agv_hmi.ui.i18n import get_lang
        from agv_hmi.ui.v5 import relang
        old, new = getattr(self, "_shown_lang", get_lang()), get_lang(); self._shown_lang = new
        TH.relang()                                              # chữ Hàn / Nhật / Trung cần thứ tự phông khác
        self._retranslate_pages(); self.acs_commands.retranslate()
        relang.refresh(self, old, new)
        for w in (self._safety, self._home):
            if hasattr(w, "relang_dynamic"):
                w.relang_dynamic()

    def _retranslate_pages(self):
        self._titlebar.retranslate(); self._sidebar.retranslate()
        self._home.retranslate(); self._mapping.retranslate(); self._op_panel.retranslate()   # 4.26
        self._nav.retranslate(); self._routes.retranslate()
        self._auth_banner.retranslate()
        self._conveyor.retranslate(); self._maplib.retranslate()
        self._settings.retranslate(); self._fleet.retranslate()
        self._alarm_page.retranslate(); self._diag.retranslate()
        self._reports.retranslate(); self._stations.retranslate(); self._schedule.retranslate()
        self._safety.retranslate(); self._forklift.retranslate()
        self._dashboard.retranslate()
        self._subtabs.retranslate()
        for js in self.findChildren(JoystickWidget):
            js.retranslate()
        for panel in self.findChildren(CollapsiblePanel):
            panel.retranslate()
        self._estop_banner.setText(tr("estop_banner"))
        self.setWindowTitle(tr("app_name"))
        self._switch_page(self._pages.currentIndex())
