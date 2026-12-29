"""
ros_node.py — AGV Pacific Autonomous Robot HMI v4.3.3

Chức năng chính:
- ROS2 spin bằng SingleThreadedExecutor trong thread riêng.
- Nhận AMCL, odometry, map, laser scan, trạng thái robot, sensor và Nav2.
- Chuyển dữ liệu ROS sang Qt signal cho các màn hình HMI.
- Nhận snapshot đội AGV từ Fleet Server qua /fleet/snapshot.

FIX v4.3.3 — Fleet Monitor:
- Bổ sung fleet_snapshot_signal.
- Chỉ subscribe /fleet/snapshot một lần.
- QoS RELIABLE + TRANSIENT_LOCAL khớp Fleet Server.
- Kiểm tra JSON trước khi chuyển snapshot sang UI.
- Ghi log khi HMI nhận snapshot Fleet đầu tiên.
"""

import json
import math
import os
import re
import threading
import time

import rclpy
from rclpy.node import Node
from rclpy.executors import SingleThreadedExecutor
from rclpy.qos import (
    QoSProfile,
    ReliabilityPolicy,
    DurabilityPolicy,
    HistoryPolicy,
)
from rclpy.time import Time
from rclpy.duration import Duration

from nav_msgs.msg import Odometry, OccupancyGrid, Path
from sensor_msgs.msg import BatteryState, LaserScan
from geometry_msgs.msg import Twist, PoseWithCovarianceStamped
from std_msgs.msg import String, Int32, Bool
from sensor_msgs.msg import Joy
from rcl_interfaces.msg import Log
from std_srvs.srv import SetBool
from action_msgs.msg import GoalStatusArray

from tf2_ros import Buffer, TransformListener
from agv_hmi.core import nav_runtime                          # 4.32
from agv_hmi.core.hw_topics import estop_topic
from agv_hmi.ui.i18n import T  # 4.26: chuỗi tiếng Việt -> bản dịch theo câu gốc

# 4.13: giao tiếp với agv_executive. agv_interfaces có thể vắng trên máy dev -> HMI tự dùng bộ chạy cũ.
try:
    from agv_interfaces.msg import MissionState as _MissionState, ModeState as _ModeState
except ImportError:
    _MissionState = _ModeState = None
# 4.17: tín hiệu PLC (tiếp xúc trạm sạc). Thiếu agv_interfaces -> chỉ mất phần hiển thị PLC.
try:
    from agv_interfaces.msg import PlcIoState as _PlcIoState
except ImportError:
    _PlcIoState = None
# 4.29: trạng thái đầy đủ + kết quả lệnh PLC (trang PLC I/O)
try:
    from agv_interfaces.msg import PlcState as _PlcState, PlcCmdResult as _PlcCmdResult
except ImportError:
    _PlcState = _PlcCmdResult = None
try:                                                     # 4.30: số liệu chi tiết của pin
    from agv_interfaces.msg import BmsState as _BmsState
except ImportError:
    _BmsState = None
from agv_hmi.core import battery_view as _battery_view, plc_view as _plc_view

from PyQt6.QtCore import QObject, pyqtSignal

# Khoảng lùi timestamp khi lookup TF (giây).
_TF_LOOKBACK_SEC = 0.02
_ROBOT_ID_RE = re.compile(r"^[A-Z][A-Z0-9_-]{2,31}$")
# Same rule as agv_fleet.protocol.MAP_ID_RE: M12345 (local) or AGV001_20261126_KHO-A (shared by the server).
_MAP_ID_RE = re.compile(r"^(?:M\d{5}|[A-Z][A-Z0-9_-]{2,31}_\d{8}_[A-Z0-9][A-Z0-9-]{0,39})$")


def _load_local_robot_id() -> str:
    """Read the local AGV ID used to target /fleet/map_context."""
    candidates = [str(os.environ.get("AGV_ROBOT_ID", "")).strip()]
    config_path = os.path.expanduser("~/.agv_hmi/config.json")
    try:
        with open(config_path, "r", encoding="utf-8") as handle:
            config = json.load(handle)
        if isinstance(config, dict):
            candidates.append(str(config.get("robot_id", "")).strip())
    except Exception:
        pass
    candidates.append("AGV001")
    for value in candidates:
        robot_id = value.upper()
        if _ROBOT_ID_RE.fullmatch(robot_id):
            return robot_id
    return "AGV001"


def _yaw_from_quat(q):
    return math.atan2(
        2.0 * (q.w * q.z + q.x * q.y),
        1.0 - 2.0 * (q.y * q.y + q.z * q.z),
    )


def _stamp_minus(stamp, seconds: float):
    ns = stamp.sec * 1_000_000_000 + stamp.nanosec
    ns -= int(seconds * 1_000_000_000)
    if ns < 0:
        ns = 0
    return Time(nanoseconds=ns)


# Map GoalStatus status code → text hiển thị
# FIX: EXECUTING không còn map sang "ok" (trước đây bị clear_nav2() nuốt
# mất, không bao giờ hiển thị). Để trống banner khi đang chạy bình thường —
# ErrorHeader chỉ cần báo warn/error, không cần báo "đang chạy" liên tục.
_GOAL_STATUS = {
    0: None,            # STATUS_UNKNOWN  — không hiển thị
    1: None,            # STATUS_ACCEPTED — chờ
    2: None,            # EXECUTING       — chạy bình thường, không cần banner
    3: ("warn",  T("Nav2: Đang huỷ goal.")),      # CANCELING
    4: None,            # SUCCEEDED       — xoá banner
    5: ("warn",  T("Nav2: Goal bị huỷ.")),        # CANCELED
    6: ("error", T("Nav2: Goal thất bại!")),      # ABORTED
}


class RosInterface(QObject):
    pose_signal           = pyqtSignal(float, float, float)
    mapping_pose_signal   = pyqtSignal(float, float, float)
    odom_signal           = pyqtSignal(float, float, float)
    odom_twist_signal     = pyqtSignal(float, float)
    map_signal            = pyqtSignal(object)
    scan_signal           = pyqtSignal(list)
    robot_status_signal   = pyqtSignal(str)
    battery_state_signal  = pyqtSignal(dict)    # 4.30: /agv/battery
    bms_state_signal      = pyqtSignal(dict)    # 4.30: /agv/bms/state
    connection_signal     = pyqtSignal(str)
    agv_moving_signal     = pyqtSignal(bool)
    conveyor_cargo_signal = pyqtSignal(int, bool)
    sensor_signal          = pyqtSignal(int, bool)
    bumper_signal          = pyqtSignal(str, bool)
    path_signal            = pyqtSignal(list)   # list of (x, y) world coords

    # Hardware layer (hiep_robot2)
    plc_connection_signal  = pyqtSignal(str)    # "online" | "offline" (/plc_connection_status)
    emergency_stop_signal  = pyqtSignal(bool)   # E-stop phần cứng (topics.estop_hw của agv_config)
    driver_status_signal   = pyqtSignal(str)    # JSON from /keya_driver_status
    # (requested_enable, success, message) for the /motor_enable call
    motor_enable_result_signal = pyqtSignal(bool, bool, str)

    # Diagnostics / safety (4.5.0)
    topic_stats_signal     = pyqtSignal(dict)   # {topic: Hz} once per second
    amcl_cov_signal        = pyqtSignal(float)  # sqrt(max(var_x, var_y)) in metres
    rosout_signal          = pyqtSignal(int, str, str, float)  # level, node, text, stamp
    cmd_vel_signal         = pyqtSignal(float, float)          # observed /cmd_vel
    joy_signal             = pyqtSignal(list, list)            # axes, buttons
    gamepad_signal         = pyqtSignal(str)                   # 5.2: JSON từ /agv/gamepad/state
    safety_state_signal    = pyqtSignal(str)                   # JSON from /safety_state
    safety_points_signal   = pyqtSignal(str)                   # JSON from /safety_points (points the safety node classifies)
    scan_raw_signal        = pyqtSignal(float, float, float, float, list)  # angle_min, inc, rmin, rmax, ranges
    forklift_status_signal = pyqtSignal(str)                   # JSON from /forklift/status

    # Nav2 planner/controller status → ErrorHeader trong nav/routes
    # payload: JSON string {"level":"ok|warn|error","message":"..."}
    nav2_status_signal     = pyqtSignal(str)

    # Snapshot JSON tổng hợp nhiều AGV từ Fleet Server.
    fleet_snapshot_signal = pyqtSignal(str)

    # 4.13 — agv_executive (bộ chạy mission duy nhất trên robot)
    mode_result_signal     = pyqtSignal(str, bool, str)   # 5.1.2
    exec_mode_signal       = pyqtSignal(str, str)   # (mode, authority) vd ("AUTO", "LOCAL_HMI") từ /agv/mode
    exec_mission_signal    = pyqtSignal(dict)       # MissionState -> dict
    exec_ack_signal        = pyqtSignal(str)        # JSON /agv/mission/ack (order được nhận / bị từ chối)
    acs_link_signal        = pyqtSignal(str)        # JSON /agv/acs/link {"state":"online|lost", ...}
    charge_status_signal = pyqtSignal(str)          # 4.17: JSON /agv/charge/status (tự về sạc)
    plc_io_signal = pyqtSignal(bool, int, int)      # 4.17: PLC online, sensor_mask, pio_in_mask (chỉ phát khi đổi)
    plc_state_signal = pyqtSignal(dict)             # 4.29: /agv/plc/state
    plc_cmd_result_signal = pyqtSignal(dict)        # 4.29: /agv/plc/cmd_result
    standalone_status_signal = pyqtSignal(str)      # JSON /agv/standalone/status (failover, chương trình tự chủ)
    acs_route_ack_signal = pyqtSignal(str)          # 4.19: JSON /agv/acs/route_ack (kết quả đề xuất route)
    dock_status_signal = pyqtSignal(str)            # 4.23: JSON /agv/dock/status (docking băng tải)
    loc_quality_signal = pyqtSignal(str)            # 4.25: JSON /localization/quality
    param_result_signal = pyqtSignal(str)          # 4.24.2: JSON {"node","ok","reason","tag"} kết quả SetParameters
    acs_share_signal = pyqtSignal(str)              # 5.5.4: JSON /agv/acs/share_status (bản đồ, lộ trình đã lên ACS tới đâu)
    acs_commands_signal = pyqtSignal(str)           # 5.5.4: JSON /agv/acs/commands (lệnh ACS đang chờ trả lời + lệnh gần đây)
    map_context_signal = pyqtSignal(str)           # 5.5.5: /fleet/map_context (executive đổi bản đồ trong thang máy)
    nav_map_signal = pyqtSignal(str)                # 5.5.4: tệp yaml mà map_server của Nav2 đang dùng ("" = đã tắt)
    acs_graph_signal = pyqtSignal(str)              # 4.19: JSON /agv/acs/graph (đồ thị chung ACS đã cache)

    def __init__(self, args=None):
        super().__init__()
        self._is_shutdown = False

        rclpy.init(args=args)
        self.node = Node("agv_hmi")

        self._tf_buffer   = Buffer()
        self._tf_listener = TransformListener(self._tf_buffer, self.node)

        # TF stats
        self._scan_tf_exact_ok = 0
        self._scan_tf_fallback = 0
        self._scan_tf_drop     = 0
        self._scan_log_count   = 0

        # Fleet snapshot diagnostics
        self._fleet_snapshot_count = 0
        self._fleet_snapshot_invalid_count = 0
        self._fleet_robot_id = _load_local_robot_id()

        # ── QoS ───────────────────────────────────────────────────
        sensor_qos = QoSProfile(
            reliability=ReliabilityPolicy.BEST_EFFORT,
            history=HistoryPolicy.KEEP_LAST,
            depth=5,
        )
        map_qos = QoSProfile(
            reliability=ReliabilityPolicy.RELIABLE,
            durability=DurabilityPolicy.TRANSIENT_LOCAL,
            history=HistoryPolicy.KEEP_LAST,
            depth=1,
        )
        amcl_qos = QoSProfile(
            reliability=ReliabilityPolicy.RELIABLE,
            history=HistoryPolicy.KEEP_LAST,
            depth=5,
        )
        best_effort = QoSProfile(
            reliability=ReliabilityPolicy.BEST_EFFORT,
            history=HistoryPolicy.KEEP_LAST,
            depth=1,
        )
        action_qos = QoSProfile(
            reliability=ReliabilityPolicy.RELIABLE,
            history=HistoryPolicy.KEEP_LAST,
            depth=10,
        )

        # ── Subscriptions ─────────────────────────────────────────
        self.node.create_subscription(
            PoseWithCovarianceStamped, "/amcl_pose",
            self._amcl_cb, amcl_qos)
        self.node.create_subscription(
            Odometry, "/odometry/filtered",
            self._odom_cb, 10)
        self.node.create_subscription(
            OccupancyGrid, "/map",
            self._map_cb, map_qos)
        self.node.create_subscription(
            LaserScan, "/scan",
            self._scan_cb, sensor_qos)
        self.node.create_subscription(
            String,  "/robot_status",      self._robot_status_cb, best_effort)
        # 4.30: trước đây nghe /battery_status, không node nào phát nên HMI không bao giờ hiện mức pin
        self.node.create_subscription(BatteryState, "/agv/battery", self._battery_cb, best_effort)
        if _BmsState is not None:
            self.node.create_subscription(_BmsState, "/agv/bms/state", self._bms_cb, best_effort)
        self.node.create_subscription(
            String,  "/connection_status", self._connection_cb,   best_effort)
        self.node.create_subscription(
            Bool,    "/agv_status",        self._agv_status_cb,   best_effort)
        self.node.create_subscription(
            String,  "/conveyor_cargo",    self._conveyor_cargo_cb, best_effort)
        self.node.create_subscription(
            String,  "/sensor_states",     self._sensor_cb,        best_effort)
        self.node.create_subscription(
            String,  "/bumper_states",     self._bumper_cb,        best_effort)
        # Hardware layer. RELIABLE so a single e-stop edge is never dropped.
        reliable_10 = QoSProfile(
            reliability=ReliabilityPolicy.RELIABLE,
            history=HistoryPolicy.KEEP_LAST,
            depth=10,
        )
        self.node.create_subscription(
            String, "/plc_connection_status", self._plc_connection_cb, reliable_10)
        self.node.create_subscription(
            Bool,   estop_topic(),            self._estop_cb,          reliable_10)   # 4.28.3: theo model xe
        self.node.create_subscription(
            String, "/keya_driver_status",    self._driver_status_cb,  reliable_10)
        self._motor_enable_cli = self.node.create_client(SetBool, "/motor_enable")
        self._param_clis = {}                                  # 4.24.2: node -> client SetParameters
        _latched = QoSProfile(reliability=ReliabilityPolicy.RELIABLE, durability=DurabilityPolicy.TRANSIENT_LOCAL,
                              history=HistoryPolicy.KEEP_LAST, depth=1)
        self._robot_model_pub = self.node.create_publisher(String, "/agv/robot_model", _latched)   # 4.26
        self._incident_pub = self.node.create_publisher(String, "/agv/hmi/incident", 10)             # 4.26
        self._motion_profile_pub = self.node.create_publisher(String, "/motion_profile", _latched)   # 4.27
        # ── Nav2 action status ─────────────────────────────────────
        # GoalStatusArray được publish bởi action server navigate_to_pose
        self.node.create_subscription(
            GoalStatusArray,
            "/navigate_to_pose/_action/status",
            self._nav2_action_status_cb,
            action_qos,
        )


        # Snapshot tổng hợp nhiều AGV từ Fleet Server.
        # QoS phải khớp publisher trong agv_fleet/fleet_server.py.
        fleet_snapshot_qos = QoSProfile(
            reliability=ReliabilityPolicy.RELIABLE,
            durability=DurabilityPolicy.TRANSIENT_LOCAL,
            history=HistoryPolicy.KEEP_LAST,
            depth=1,
        )
        self._fleet_snapshot_sub = self.node.create_subscription(
            String,
            "/fleet/snapshot",
            self._fleet_snapshot_cb,
            fleet_snapshot_qos,
        )

        # Durable map/route context. Fleet Agent can start before or after HMI
        # and still receive the latest context for its robot_id.
        fleet_context_qos = QoSProfile(
            reliability=ReliabilityPolicy.RELIABLE,
            durability=DurabilityPolicy.TRANSIENT_LOCAL,
            history=HistoryPolicy.KEEP_LAST,
            depth=20,
        )
        self._fleet_map_context_pub = self.node.create_publisher(
            String,
            "/fleet/map_context",
            fleet_context_qos,
        )
        self.node.create_subscription(String, "/fleet/map_context", lambda m: self.map_context_signal.emit(m.data), fleet_context_qos)

        # ── Publishers ────────────────────────────────────────────
        self._cmd_pub = self.node.create_publisher(
            Twist, "/cmd_vel", 10)
        # 4.32: có mode_manager thì nó phát /cmd_vel 30 Hz (không ai lái thì phát 0) -> lái tay phải đi đường riêng của nó
        self._teleop_pub = self.node.create_publisher(Twist, "/cmd_vel_teleop", 10)
        self._escape_pub = self.node.create_publisher(String, "/safety_escape", 10)
        self._init_pose_pub = self.node.create_publisher(
            PoseWithCovarianceStamped, "/initialpose", 10)
        self._conveyor_pub = self.node.create_publisher(
            String, "/conveyor_cmd", 10)

        # ── 4.13: agv_executive ────────────────────────────────────
        latched_qos = QoSProfile(
            reliability=ReliabilityPolicy.RELIABLE,
            durability=DurabilityPolicy.TRANSIENT_LOCAL,
            history=HistoryPolicy.KEEP_LAST, depth=1)
        self._exec_order_pub = self.node.create_publisher(String, "/agv/hmi/order_raw", 10)
        self._exec_action_pub = self.node.create_publisher(String, "/agv/hmi/instant_action_raw", 10)
        self._standalone_prog_pub = self.node.create_publisher(String, "/agv/standalone/program", latched_qos)
        self._standalone_ctl_pub = self.node.create_publisher(String, "/agv/standalone/ctl", 10)
        self.node.create_subscription(String, "/agv/mission/ack", self._exec_ack_cb, 10)
        self.node.create_subscription(String, "/agv/acs/link", self._acs_link_cb, 10)
        self.node.create_subscription(String, "/agv/standalone/status", self._standalone_status_cb, latched_qos)
        # 4.17: tự về sạc — HMI soạn cấu hình + danh sách trạm sạc, executive quyết định và báo trạng thái
        self._charge_cfg_pub = self.node.create_publisher(String, "/agv/charge/config", latched_qos)
        self._charge_stations_pub = self.node.create_publisher(String, "/agv/charge/stations", latched_qos)
        self._charge_ctl_pub = self.node.create_publisher(String, "/agv/charge/ctl", 10)
        self.node.create_subscription(String, "/agv/charge/status", self._charge_status_cb, latched_qos)
        # 4.19: đề xuất route lên ACS (qua cầu MQTT) + đồ thị chung
        self._acs_proposal_pub = self.node.create_publisher(String, "/agv/acs/route_proposal", 10)
        self._dock_cmd_pub = self.node.create_publisher(String, "/agv/dock/command", 10)          # 4.23
        self.node.create_subscription(String, "/localization/quality",                # 4.25
                                      lambda m: self.loc_quality_signal.emit(m.data),
                                      QoSProfile(reliability=ReliabilityPolicy.RELIABLE,
                                                 durability=DurabilityPolicy.TRANSIENT_LOCAL,
                                                 history=HistoryPolicy.KEEP_LAST, depth=1))
        self.node.create_subscription(String, "/agv/dock/status",
                                      lambda m: self.dock_status_signal.emit(m.data), 10)
        self.node.create_subscription(String, "/agv/dock/watch",                                   # 5.5: gương đang thấy, kết quả quét
                                      lambda m: self.dock_status_signal.emit(m.data), 10)
        self.node.create_subscription(String, "/agv/acs/route_ack",
                                      lambda m: self.acs_route_ack_signal.emit(m.data), 10)
        self.node.create_subscription(String, "/agv/acs/graph",
                                      lambda m: self.acs_graph_signal.emit(m.data), latched_qos)
        self._acs_share_pub = self.node.create_publisher(String, "/agv/acs/map_share", 10)          # 5.5.4
        self.node.create_subscription(String, "/agv/acs/share_status", lambda m: self.acs_share_signal.emit(m.data), latched_qos)
        self._cmd_reply_pub = self.node.create_publisher(String, "/agv/hmi/command_reply", 10)
        self.node.create_subscription(String, "/agv/acs/commands", lambda m: self.acs_commands_signal.emit(m.data), latched_qos)
        self._map_srv = self._make_map_probe()
        self._plc_io_last = None
        if _PlcIoState is not None:
            self.node.create_subscription(_PlcIoState, "/agv/plc/io_state", self._plc_io_cb, best_effort)
        self._plc_stop_pub = self.node.create_publisher(Bool, "/plc/stop_all", 10)             # 4.29
        if _PlcState is not None:
            self.node.create_subscription(_PlcState, "/agv/plc/state", self._plc_state_cb, 10)
            self.node.create_subscription(_PlcCmdResult, "/agv/plc/cmd_result", self._plc_result_cb, 20)
        if _ModeState is not None and _MissionState is not None:
            self.node.create_subscription(_ModeState, "/agv/mode", self._exec_mode_cb, latched_qos)
            self.node.create_subscription(_MissionState, "/agv/mission/state", self._exec_mission_cb, 10)

        self._path_sub = self.node.create_subscription(
            Path,
            "/plan",
            self._path_cb,
            10,
        )

        # ── Diagnostics (topic rates, /rosout, /cmd_vel, /joy) ─────
        self._rate_lock = threading.Lock()
        self._rate_counts: dict[str, int] = {}
        self._rate_t0 = time.monotonic()
        sensor_qos = QoSProfile(
            reliability=ReliabilityPolicy.BEST_EFFORT,
            history=HistoryPolicy.KEEP_LAST, depth=5)
        self.node.create_subscription(
            Odometry, "/wheel/odom", lambda m: self._count("/wheel/odom"), sensor_qos)
        self.node.create_subscription(Twist, "/cmd_vel", self._cmd_vel_cb, 10)
        self.node.create_subscription(Log, "/rosout", self._rosout_cb, 50)
        self.node.create_subscription(Joy, "/joy", self._joy_cb, 10)
        self._light_pub = self.node.create_publisher(String, "/light_cmd", 10)
        latched = QoSProfile(
            reliability=ReliabilityPolicy.RELIABLE, durability=DurabilityPolicy.TRANSIENT_LOCAL,
            history=HistoryPolicy.KEEP_LAST, depth=1)
        self._safety_cfg_pub = self.node.create_publisher(String, "/safety_config", latched)
        self._forklift_cmd_pub = self.node.create_publisher(String, "/forklift/command", 10)
        self.node.create_subscription(String, "/forklift/status", self._forklift_status_cb, 10)
        self.node.create_subscription(String, "/safety_state", self._safety_state_cb, 10)
        self.node.create_subscription(String, "/agv/gamepad/state", lambda m: self.gamepad_signal.emit(m.data), 10)      # 5.2
        self._pad_cfg_pub = self.node.create_publisher(String, "/agv/gamepad/config", 10)
        self._pad_hold_pub = self.node.create_publisher(String, "/agv/gamepad/hold", 10)
        self.node.create_subscription(String, "/safety_points", self._safety_points_cb, 1)
        # Engineer teleop override: must be re-published (the node lets it expire after <= 2 s)
        self._safety_override_pub = self.node.create_publisher(String, "/safety_override", 10)
        self._scan_raw_t = 0.0
        self.node.create_timer(1.0, self._publish_rates)

        # ── Spin thread ───────────────────────────────────────────
        self._executor = SingleThreadedExecutor()
        self._executor.add_node(self.node)
        self._spin_thread = threading.Thread(
            target=self._spin_loop, daemon=True, name="ros_spin")
        self._spin_thread.start()

        self.node.get_logger().info(
            "AGV HMI node started "
            f"(spin thread active, fleet enabled, robot_id={self._fleet_robot_id})"
        )

    def _spin_loop(self):
        try:
            self._executor.spin()
        except Exception:
            pass

    # ── TF helpers ────────────────────────────────────────────────

    def _lookup_tf(self, target: str, source: str, stamp):
        target = target.strip().lstrip("/")
        source = source.strip().lstrip("/")
        try:
            t = _stamp_minus(stamp, _TF_LOOKBACK_SEC)
            return self._tf_buffer.lookup_transform(
                target, source, t, timeout=Duration(seconds=0.0))
        except Exception:
            pass
        try:
            return self._tf_buffer.lookup_transform(
                target, source, Time(), timeout=Duration(seconds=0.0))
        except Exception:
            return None

    def _lookup_tf_latest(self, target: str, source: str):
        target = target.strip().lstrip("/")
        source = source.strip().lstrip("/")
        try:
            return self._tf_buffer.lookup_transform(
                target, source, Time(), timeout=Duration(seconds=0.0))
        except Exception:
            return None

    # ── Callbacks ─────────────────────────────────────────────────

    # ── Diagnostics helpers ───────────────────────────────────────

    def _count(self, topic: str):
        with self._rate_lock:
            self._rate_counts[topic] = self._rate_counts.get(topic, 0) + 1

    def _publish_rates(self):
        now = time.monotonic()
        with self._rate_lock:
            counts, self._rate_counts = self._rate_counts, {}
        dt = max(1e-3, now - self._rate_t0)
        self._rate_t0 = now
        names = ("/scan", "/odom", "/wheel/odom", "/amcl_pose", "/cmd_vel")
        self.topic_stats_signal.emit({n: counts.get(n, 0) / dt for n in names})

    def _cmd_vel_cb(self, msg: Twist):
        self._count("/cmd_vel")
        self.cmd_vel_signal.emit(float(msg.linear.x), float(msg.angular.z))

    def _rosout_cb(self, msg: Log):
        self.rosout_signal.emit(
            int(msg.level), str(msg.name), str(msg.msg),
            float(msg.stamp.sec) + msg.stamp.nanosec * 1e-9)

    def _joy_cb(self, msg: Joy):
        self.joy_signal.emit(list(msg.axes), list(msg.buttons))

    def _safety_state_cb(self, msg: String):
        self.safety_state_signal.emit(msg.data)

    def set_fleet_robot_id(self, robot_id: str):
        """The Fleet control panel changed this robot's ID: /fleet/map_context must be addressed to the new one."""
        rid = str(robot_id or "").strip().upper()
        if _ROBOT_ID_RE.fullmatch(rid):
            self._fleet_robot_id = rid

    def _safety_points_cb(self, msg: String):
        self.safety_points_signal.emit(msg.data)

    def publish_safety_override(self, active: bool):
        """Engineer teleop: switch the slow / stop zones off (True) or back on (False). Call at ~5 Hz while on."""
        if not self._ros_context_alive():
            return
        payload = {"id": "hmi_teleop", "active": bool(active), "ttl": 1.0}
        self._safe_publish(self._safety_override_pub, String(data=json.dumps(payload)))

    def _forklift_status_cb(self, msg: String):
        self.forklift_status_signal.emit(msg.data)

    def publish_forklift_command(self, payload: str):
        """JSON command for hiep_robot2/forklift_node (pick, drop, lift, lower, insert, retract, stop, reset, set_carrying)."""
        if not self._ros_context_alive():
            return
        self._safe_publish(self._forklift_cmd_pub, String(data=payload))

    def publish_safety_config(self, payload: str):
        """Robot size / lidar pose / zones for the hiep_robot2 safety_monitor (latched JSON)."""
        if not self._ros_context_alive():
            return
        self._safe_publish(self._safety_cfg_pub, String(data=payload))

    def publish_light_mask(self, mask: int):
        """Tower lights on the Mega2560 PLC (bit0..3 = left_1, left_2, right_1, right_2)."""
        if not self._ros_context_alive():
            return
        import json as _json
        self._safe_publish(self._light_pub, String(data=_json.dumps({"mask": int(mask) & 0x0F})))

    def soft_estop(self):
        """Software emergency stop: zero velocity burst + motors disabled."""
        if not self._ros_context_alive():
            return
        for _ in range(5):
            self.publish_velocity(0.0, 0.0)
        self.set_motor_enable(False)

    def _amcl_cb(self, msg: PoseWithCovarianceStamped):
        self._count("/amcl_pose")
        cov = msg.pose.covariance
        self.amcl_cov_signal.emit(float(max(max(cov[0], 0.0), max(cov[7], 0.0)) ** 0.5))
        p = msg.pose.pose
        self.pose_signal.emit(
            float(p.position.x),
            float(p.position.y),
            float(_yaw_from_quat(p.orientation)),
        )

    def _odom_cb(self, msg: Odometry):
        self._count("/odom")
        p = msg.pose.pose
        self.odom_signal.emit(
            float(p.position.x),
            float(p.position.y),
            float(_yaw_from_quat(p.orientation)),
        )
        lin = float(msg.twist.twist.linear.x)
        ang = float(msg.twist.twist.angular.z)
        self.odom_twist_signal.emit(lin, ang)
        self.agv_moving_signal.emit(abs(lin) > 0.01 or abs(ang) > 0.01)

    def _map_cb(self, msg: OccupancyGrid):
        self.map_signal.emit(msg)

    def _scan_cb(self, msg: LaserScan):
        self._count("/scan")
        _now = time.monotonic()
        if _now - self._scan_raw_t >= 0.2:          # 5 Hz copy for the safety page
            self._scan_raw_t = _now
            self.scan_raw_signal.emit(float(msg.angle_min), float(msg.angle_increment),
                                      float(msg.range_min), float(msg.range_max), list(msg.ranges))
        src_frame = msg.header.frame_id.strip().lstrip("/")
        if not src_frame:
            return

        tf = None
        try:
            t  = _stamp_minus(msg.header.stamp, _TF_LOOKBACK_SEC)
            tf = self._tf_buffer.lookup_transform(
                "map", src_frame, t, timeout=Duration(seconds=0.0))
            self._scan_tf_exact_ok += 1
        except Exception:
            try:
                tf = self._tf_buffer.lookup_transform(
                    "map", src_frame, Time(), timeout=Duration(seconds=0.0))
                self._scan_tf_fallback += 1
            except Exception:
                self._scan_tf_drop += 1
                return

        self._scan_log_count += 1
        if self._scan_log_count % 100 == 0:
            total = (self._scan_tf_exact_ok
                     + self._scan_tf_fallback + self._scan_tf_drop)
            pct_e = self._scan_tf_exact_ok * 100 // total if total else 0
            pct_f = self._scan_tf_fallback * 100 // total if total else 0
            pct_d = self._scan_tf_drop * 100 // total if total else 0
            self.node.get_logger().info(
                f"[HMI scan TF] lookback={self._scan_tf_exact_ok}({pct_e}%), "
                f"fallback={self._scan_tf_fallback}({pct_f}%), "
                f"drop={self._scan_tf_drop}({pct_d}%), src={src_frame}")

        tx  = tf.transform.translation.x
        ty  = tf.transform.translation.y
        yaw = _yaw_from_quat(tf.transform.rotation)

        robot_tf = None
        for base_frame in ("base_footprint", "base_link"):
            robot_tf = self._lookup_tf("map", base_frame, msg.header.stamp)
            if robot_tf is not None:
                break

        if robot_tf is not None:
            self.mapping_pose_signal.emit(
                float(robot_tf.transform.translation.x),
                float(robot_tf.transform.translation.y),
                float(_yaw_from_quat(robot_tf.transform.rotation)),
            )
        else:
            self.mapping_pose_signal.emit(float(tx), float(ty), float(yaw))

        cy = math.cos(yaw)
        sy = math.sin(yaw)

        ranges = msg.ranges
        n = len(ranges)
        if n == 0:
            return

        max_points = 720
        step = max(1, n // max_points)

        pts = []
        for i in range(0, n, step):
            r = ranges[i]
            if not math.isfinite(r):
                continue
            if not (msg.range_min < r < msg.range_max):
                continue
            a  = msg.angle_min + i * msg.angle_increment
            lx = r * math.cos(a)
            ly = r * math.sin(a)
            pts.append((
                float(tx + lx * cy - ly * sy),
                float(ty + lx * sy + ly * cy),
            ))

        self.scan_signal.emit(pts)

    def _nav2_action_status_cb(self, msg: GoalStatusArray):
        """
        Parse GoalStatusArray từ navigate_to_pose action server.
        Chỉ lấy goal cuối (mới nhất) để hiển thị.
        Emit nav2_status_signal dạng JSON {"level":..., "message":...}
        để ErrorHeader.update_from_ros() parse được.
        """
        if not msg.status_list:
            # Không có goal nào → xoá banner
            self.nav2_status_signal.emit(
                json.dumps({"level": "ok", "message": ""}))
            return

        # Lấy goal cuối cùng trong list
        last = msg.status_list[-1]
        code = last.status

        entry = _GOAL_STATUS.get(code)
        if entry is None:
            # SUCCEEDED, EXECUTING, hoặc UNKNOWN → xoá banner
            self.nav2_status_signal.emit(
                json.dumps({"level": "ok", "message": ""}))
            return

        level, message = entry
        self.nav2_status_signal.emit(
            json.dumps({"level": level, "message": message}))

    def _fleet_snapshot_cb(self, msg: String):
        """Validate Fleet Server snapshot and forward it safely to Qt."""
        payload = str(msg.data or "").strip()
        if not payload:
            self._fleet_snapshot_invalid_count += 1
            if self._fleet_snapshot_invalid_count <= 3:
                self.node.get_logger().warn(
                    "Received empty payload on /fleet/snapshot"
                )
            return

        try:
            snapshot = json.loads(payload)
            if not isinstance(snapshot, dict):
                raise ValueError("snapshot root must be a JSON object")

            robots = snapshot.get("robots", [])
            if robots is None:
                robots = []
            if not isinstance(robots, list):
                raise ValueError("field 'robots' must be a list")
        except Exception as exc:
            self._fleet_snapshot_invalid_count += 1
            if self._fleet_snapshot_invalid_count <= 5:
                self.node.get_logger().warn(
                    f"Invalid /fleet/snapshot payload: {exc}"
                )
            return

        self._fleet_snapshot_count += 1
        if self._fleet_snapshot_count == 1:
            self.node.get_logger().info(
                "Fleet snapshot connected: "
                f"schema={snapshot.get('schema', 'unknown')}, "
                f"robots={len(robots)}"
            )

        self.fleet_snapshot_signal.emit(payload)

    def _robot_status_cb(self, msg: String):
        self.robot_status_signal.emit(msg.data)

    def _battery_cb(self, msg: BatteryState):
        self.battery_state_signal.emit(_battery_view.battery_from_msg(msg))

    def _bms_cb(self, msg):
        self.bms_state_signal.emit(_battery_view.bms_from_msg(msg))

    def _connection_cb(self, msg: String):
        state = msg.data.lower().strip()
        if state not in ("offline", "idle", "online"):
            state = "offline"
        self.connection_signal.emit(state)

    def _agv_status_cb(self, msg: Bool):
        self.agv_moving_signal.emit(bool(msg.data))

    def _conveyor_cargo_cb(self, msg: String):
        try:
            d = json.loads(msg.data)
            self.conveyor_cargo_signal.emit(
                int(d["belt_id"]) - 1, bool(d["has_cargo"]))
        except Exception:
            pass

    def _sensor_cb(self, msg: String):
        try:
            d = json.loads(msg.data)
            self.sensor_signal.emit(int(d["sensor_id"]), bool(d["state"]))
        except Exception:
            pass

    def _plc_connection_cb(self, msg: String):
        state = msg.data.lower().strip()
        self.plc_connection_signal.emit("online" if state == "online" else "offline")

    def _estop_cb(self, msg: Bool):
        # 4.28.3: PLC phát 20 lần/s — đổi trạng thái báo ngay, còn lại nhắc 1 lần/s để giao diện không vẽ lại liên tục
        active, now = bool(msg.data), time.monotonic()
        last, t = getattr(self, "_estop_last", (None, 0.0))
        if active != last or now - t >= 1.0:
            self._estop_last = (active, now)
            self.emergency_stop_signal.emit(active)

    def _driver_status_cb(self, msg: String):
        self.driver_status_signal.emit(msg.data)

    def _bumper_cb(self, msg: String):
        try:
            d = json.loads(msg.data)
            self.bumper_signal.emit(str(d["side"]), bool(d["triggered"]))
        except Exception:
            pass

    # ── Publishers ────────────────────────────────────────────────

    def _ros_context_alive(self) -> bool:
        if self._is_shutdown:
            return False
        try:
            return bool(rclpy.ok())
        except Exception:
            return False

    def _safe_publish(self, publisher, msg) -> bool:
        if not self._ros_context_alive():
            return False
        try:
            publisher.publish(msg)
            return True
        except Exception as exc:
            # During application shutdown, Qt timers/signals may deliver one last
            # callback after the ROS context has already been invalidated.
            if not self._is_shutdown:
                try:
                    self.node.get_logger().warn(f"ROS publish failed: {exc}")
                except Exception:
                    pass
            return False

    def publish_velocity(self, linear: float, angular: float):
        if not self._ros_context_alive():
            return
        t = Twist()
        t.linear.x = float(linear)
        t.angular.z = float(angular)
        self._safe_publish(self._teleop_pub if self._has_mux() else self._cmd_pub, t)
        if linear or angular:                                # 5.1.2: người đang giữ joystick -> safety_monitor cho thoát kẹt chậm
            self._safe_publish(self._escape_pub, String(data='{"id": "hmi_teleop", "active": true, "ttl": 0.4}'))

    def publish_gamepad_config(self, cfg: dict):
        self._safe_publish(self._pad_cfg_pub, String(data=json.dumps(cfg)))

    def publish_gamepad_hold(self, why: str):
        self._safe_publish(self._pad_hold_pub, String(data=json.dumps({"why": why})))

    def request_mode(self, mode: str):
        """5.1.2: đổi AUTO / MANUAL thẳng với mode_manager; trả lời về mode_result_signal(mode, được?, lý do)."""
        try:
            from agv_interfaces.srv import SetMode
            if getattr(self, "_mode_cli", None) is None:
                self._mode_cli = self.node.create_client(SetMode, "/agv/mode/set")
            if not self._mode_cli.service_is_ready():
                self.mode_result_signal.emit(mode, False, "mode_manager"); return
            req = SetMode.Request(); req.mode = int(getattr(_ModeState, "MODE_" + mode)); req.requested_by = "hmi:teleop"

            def done(f):
                try:
                    r = f.result(); self.mode_result_signal.emit(mode, bool(r.accepted), str(r.reason))
                except Exception as exc:
                    self.mode_result_signal.emit(mode, False, str(exc))
            self._mode_cli.call_async(req).add_done_callback(done)
        except Exception as exc:
            self.mode_result_signal.emit(mode, False, str(exc))

    # ── 4.32: đang chạy với gì (Gazebo / xe thật, có bộ phân xử lệnh hay không) ──
    def _has_mux(self) -> bool:
        return nav_runtime.has_mode_manager(self.node)

    def _clock_publishers(self) -> int:
        try:
            return int(self.node.count_publishers("/clock"))
        except Exception:
            return 0

    def safety_monitors(self) -> int:
        """Số bộ safety_monitor đang chạy (5.1)."""
        try:
            return int(self.node.count_publishers("/safety_state"))
        except Exception:
            return 0

    def battery_readers(self) -> int:
        """Số node đọc pin đang chạy, kể cả bản HMI tự mở (5.4.1)."""
        try:
            return int(self.node.count_publishers("/agv/bms/state"))
        except Exception:
            return 0

    def acs_readers(self) -> int:
        """5.5.3: số chương trình nối ACS (agv_comm_mqtt) đang chạy."""
        try:
            return int(self.node.count_publishers("/agv/acs/link"))
        except Exception:
            return 0

    def dock_readers(self) -> int:
        """5.5: số chương trình vào giá (conveyor_dock) đang chạy."""
        try:
            return int(self.node.count_publishers("/agv/dock/status"))
        except Exception:
            return 0

    def time_args(self) -> list:
        return nav_runtime.time_args(self._clock_publishers())

    jobs_coming = staticmethod(lambda: False)          # 5.5.6: HMI sắp mở mode_manager (control_desk)

    def nav_runtime_args(self) -> list:
        return nav_runtime.nav_args(self._clock_publishers(), int(self._has_mux() or bool(self.jobs_coming())))

    def _count_pub(self, topic: str) -> int:
        try:
            return int(self.node.count_publishers(topic))
        except Exception:
            return 0

    def modes_readers(self) -> int: return self._count_pub("/agv/mode")

    def exec_readers(self) -> int: return self._count_pub("/agv/mission/state")

    def nav_kind(self) -> str:
        """5.5.6: Nav2 đang phát lệnh tốc độ vào đâu: "mux" qua mode_manager | "direct" thẳng /cmd_vel | "" Nav2 không chạy."""
        try:
            for topic, kind in (("/cmd_vel_auto", "mux"), ("/cmd_vel", "direct")):
                if any(i.node_name == "collision_monitor" for i in self.node.get_publishers_info_by_topic(topic)):
                    return kind
        except Exception:
            pass
        return ""

    def set_motor_enable(self, enable: bool):
        """Call std_srvs/SetBool /motor_enable on the KEYA bridge (non-blocking)."""
        if not self._ros_context_alive():
            return
        enable = bool(enable)
        if not self._motor_enable_cli.service_is_ready():
            self.motor_enable_result_signal.emit(enable, False, "__no_service__")
            return
        req = SetBool.Request()
        req.data = enable
        future = self._motor_enable_cli.call_async(req)

        def _done(fut):
            try:
                res = fut.result()
                self.motor_enable_result_signal.emit(
                    enable, bool(res.success), str(res.message))
            except Exception as exc:
                self.motor_enable_result_signal.emit(enable, False, str(exc))

        future.add_done_callback(_done)

    # ── 4.24.2: đặt tham số node khác (tốc độ Nav2) ─────────────────
    def _param_client(self, node: str):
        from rcl_interfaces.srv import SetParameters
        cli = self._param_clis.get(node)
        if cli is None:
            cli = self.node.create_client(SetParameters, node.rstrip("/") + "/set_parameters")
            self._param_clis[node] = cli
        return cli

    def publish_robot_model(self, payload: str):
        """4.26: model xe (factsheet) -> cầu MQTT -> ACS (retained)."""
        if self._ros_context_alive():
            self._robot_model_pub.publish(String(data=payload))

    def publish_motion_profile(self, payload: str):
        """4.27: hồ sơ gia tốc theo loại hàng -> safety_monitor (motion_shaper), latched."""
        if self._ros_context_alive():
            self._motion_profile_pub.publish(String(data=payload))

    def publish_incident(self, payload: str):
        """4.26: người vận hành báo sự cố -> cầu MQTT -> ACS."""
        if self._ros_context_alive():
            self._incident_pub.publish(String(data=payload))

    def node_params_ready(self, node: str) -> bool:
        """Dịch vụ <node>/set_parameters đang có (node đã chạy)."""
        if not self._ros_context_alive():
            return False
        try:
            return self._param_client(node).service_is_ready()
        except Exception:
            return False

    def set_node_parameters(self, node: str, params: list, tag: str = ""):
        """Gọi <node>/set_parameters (không chờ). params = [(tên, giá trị float | list[float])].
        Kết quả qua param_result_signal; ok chỉ khi node trả successful=True cho TẤT CẢ tham số."""
        def _emit(ok, reason):
            self.param_result_signal.emit(json.dumps({"node": node, "ok": bool(ok), "reason": reason, "tag": tag},
                                                     ensure_ascii=False))
        if not self._ros_context_alive():
            _emit(False, T("ROS chưa chạy"))
            return
        try:
            from rcl_interfaces.srv import SetParameters
            from rclpy.parameter import Parameter
            cli = self._param_client(node)
            if not cli.service_is_ready():
                _emit(False, T("node chưa chạy (không có dịch vụ set_parameters)"))
                return
            req = SetParameters.Request()
            req.parameters = [Parameter(n, value=(v if isinstance(v, (bool, str)) or type(v) is int else     # 5.0: giữ đúng kiểu
                                                  [float(x) for x in v] if isinstance(v, (list, tuple)) else float(v))).to_parameter_msg()
                              for n, v in params]
            fut = cli.call_async(req)
        except Exception as exc:
            _emit(False, str(exc))
            return

        def _done(f):
            try:
                res = f.result().results
                bad = [f"{params[i][0]}: {r.reason or T('bị từ chối')}" for i, r in enumerate(res) if not r.successful]
                _emit(not bad and len(res) == len(params), "; ".join(bad))
            except Exception as exc:
                _emit(False, str(exc))
        fut.add_done_callback(_done)

    def publish_initial_pose(self, x: float, y: float, yaw: float):
        if not self._ros_context_alive():
            return
        msg = PoseWithCovarianceStamped()
        msg.header.frame_id = "map"
        msg.header.stamp = self.node.get_clock().now().to_msg()
        msg.pose.pose.position.x = float(x)
        msg.pose.pose.position.y = float(y)
        msg.pose.pose.orientation.z = math.sin(yaw / 2.0)
        msg.pose.pose.orientation.w = math.cos(yaw / 2.0)
        cov = [0.0] * 36
        cov[0] = 0.25
        cov[7] = 0.25
        cov[35] = 0.0685
        msg.pose.covariance = cov
        self._safe_publish(self._init_pose_pub, msg)
        self._settle_pose()

    def _settle_pose(self, n: int = 12):
        """5.0: xe đứng yên thì AMCL không lọc lại, độ bất định kẹt ở mức vừa đặt (0,5 m) và hệ thống vẫn coi là mất định vị.
        Gọi /request_nomotion_update vài lần để AMCL khớp scan tại chỗ; đặt sai chỗ thì điểm khớp map thấp, vẫn báo mất định vị."""
        try:
            from std_srvs.srv import Empty
            if getattr(self, "_nomotion_cli", None) is None:
                self._nomotion_cli = self.node.create_client(Empty, "/request_nomotion_update")
            old = getattr(self, "_nomotion_t", None)
            if old is not None:
                self.node.destroy_timer(old)
            left = [n]

            def tick():
                left[0] -= 1
                if left[0] < 0:
                    t, self._nomotion_t = self._nomotion_t, None
                    if t is not None:
                        self.node.destroy_timer(t)
                elif self._nomotion_cli.service_is_ready():
                    self._nomotion_cli.call_async(Empty.Request())
            self._nomotion_t = self.node.create_timer(0.4, tick)
        except Exception as exc:
            self.node.get_logger().warning(f"nomotion update: {exc}")

    # ── 4.13: agv_executive ───────────────────────────────────────
    def _exec_mode_cb(self, m):
        modes = {getattr(_ModeState, n): n[5:] for n in dir(_ModeState) if n.startswith("MODE_")}
        auths = {getattr(_ModeState, n): n[10:] for n in dir(_ModeState) if n.startswith("AUTHORITY_")}
        self.exec_mode_signal.emit(modes.get(int(m.mode), "UNKNOWN"), auths.get(int(m.dispatch_authority), "NONE"))

    def _exec_mission_cb(self, m):
        self.exec_mission_signal.emit({
            "order_id": str(m.order_id), "order_type": str(m.order_type), "source": str(m.source),
            "state": int(m.state), "step": int(m.current_step_index), "total": int(m.total_steps),
            "station": str(m.current_station), "progress": float(m.progress_pct),
            "error_code": str(m.error_code), "detail": str(m.detail)})

    def _exec_ack_cb(self, m: String):
        self.exec_ack_signal.emit(m.data)

    def _acs_link_cb(self, m: String):
        self.acs_link_signal.emit(m.data)

    def _standalone_status_cb(self, m: String):
        self.standalone_status_signal.emit(m.data)

    def _charge_status_cb(self, m: String):
        self.charge_status_signal.emit(m.data)

    def _plc_io_cb(self, m):
        cur = (bool(getattr(m, "online", False)), int(getattr(m, "sensor_mask", 0)), int(getattr(m, "pio_in_mask", 0)))
        if cur != self._plc_io_last:
            self._plc_io_last = cur
            self.plc_io_signal.emit(*cur)

    def _plc_state_cb(self, m):
        self.plc_state_signal.emit(_plc_view.from_msg(m))

    def _plc_result_cb(self, m):
        self.plc_cmd_result_signal.emit({"command": m.command, "description": m.description, "ok": bool(m.ok),
                                         "reason": m.reason, "latency_ms": float(m.latency_ms)})

    def publish_plc_stop_all(self):
        if self._ros_context_alive():
            self._safe_publish(self._plc_stop_pub, Bool(data=True))

    def _make_map_probe(self):
        """5.5.4: hỏi map_server của Nav2 đang dùng tệp nào (3 s một lần). Đúng cả khi Nav2 do nơi khác mở hoặc HMI mở lại giữa chừng."""
        try:
            from rcl_interfaces.srv import GetParameters
            cli = self.node.create_client(GetParameters, "/map_server/get_parameters")
            self._map_req = GetParameters.Request(names=["yaml_filename"]); self._map_busy = 0
            self.node.create_timer(3.0, self._map_probe_tick)
            return cli
        except Exception:
            return None

    def _map_probe_tick(self):
        if self._map_srv is None or not self._ros_context_alive():
            return
        if not self._map_srv.service_is_ready():
            self._map_busy = 0; self.nav_map_signal.emit(""); return
        if self._map_busy > 0:                        # câu hỏi trước chưa trả lời: chờ tối đa 3 nhịp
            self._map_busy -= 1; return
        self._map_busy = 3

        def done(f):
            self._map_busy = 0
            try:
                v = f.result().values
                if v and v[0].string_value:
                    self.nav_map_signal.emit(v[0].string_value)
            except Exception:
                pass
        self._map_srv.call_async(self._map_req).add_done_callback(done)

    def publish_command_reply(self, payload: str):
        """5.5.4: đồng ý / không đồng ý lệnh của ACS."""
        if self._ros_context_alive():
            self._safe_publish(self._cmd_reply_pub, String(data=payload))

    def publish_acs_map_share(self, payload: str):
        """5.5.4: người dùng bấm Gửi lên ACS -> cầu MQTT."""
        if self._ros_context_alive():
            self._safe_publish(self._acs_share_pub, String(data=payload))

    def publish_acs_route_proposal(self, payload: str):
        """4.19: đề xuất route (JSON) -> cầu MQTT -> ACS."""
        if self._ros_context_alive():
            self._safe_publish(self._acs_proposal_pub, String(data=payload))

    def publish_dock_command(self, payload: str):
        """4.23: lệnh docking (hiện chỉ dùng "teach" từ HMI) -> agv_docking/conveyor_dock_node."""
        if self._ros_context_alive():
            self._safe_publish(self._dock_cmd_pub, String(data=payload))

    def publish_charge_config(self, payload: str):
        """Cấu hình tự về sạc (JSON, latched) — executive kiểm tra, lưu đĩa và áp dụng."""
        if self._ros_context_alive():
            self._safe_publish(self._charge_cfg_pub, String(data=payload))

    def publish_charge_stations(self, payload: str):
        """Danh sách trạm sạc của bản đồ đang dùng (JSON, latched)."""
        if self._ros_context_alive():
            self._safe_publish(self._charge_stations_pub, String(data=payload))

    def publish_charge_ctl(self, payload: str):
        """{"cmd": "cancel"|"reset"|"release"}"""
        if self._ros_context_alive():
            self._safe_publish(self._charge_ctl_pub, String(data=payload))

    def publish_hmi_order(self, payload: str):
        """Order JSON (xem agv_executive/order_schema.py) — executive chỉ nhận khi quyền LOCAL_HMI và robot ở AUTO."""
        if self._ros_context_alive():
            self._safe_publish(self._exec_order_pub, String(data=payload))

    def publish_hmi_action(self, action_type: str, **params):
        """Lệnh tức thời tới executive: PAUSE/RESUME/CANCEL/CONFIRM/RETRY_STEP/SKIP_STEP/SET_MODE/SET_AUTHORITY..."""
        if self._ros_context_alive():
            msg = {"action_type": action_type, "params": params, "requested_by": "hmi:local"}
            self._safe_publish(self._exec_action_pub, String(data=json.dumps(msg, ensure_ascii=False)))

    def publish_hmi_action_json(self, action_type: str, params_json: str):
        """Biến thể cho Qt signal (chỉ truyền str)."""
        try:
            params = json.loads(params_json) if params_json else {}
        except ValueError:
            params = {}
        self.publish_hmi_action(action_type, **(params if isinstance(params, dict) else {}))

    def publish_standalone_ctl_json(self, payload: str):
        if self._ros_context_alive():
            self._safe_publish(self._standalone_ctl_pub, String(data=payload))

    def publish_standalone_program(self, payload: str):
        """Chương trình tự chủ (JSON, latched) — executive lưu xuống đĩa để dùng khi mất ACS."""
        if self._ros_context_alive():
            self._safe_publish(self._standalone_prog_pub, String(data=payload))

    def publish_standalone_ctl(self, cmd: str, **kw):
        """{"cmd": start|stop|isolate|handback, ...}"""
        if self._ros_context_alive():
            self._safe_publish(self._standalone_ctl_pub, String(data=json.dumps({"cmd": cmd, **kw})))

    def publish_conveyor_cmd(self, payload: dict):
        if not self._ros_context_alive():
            return
        msg = String()
        msg.data = json.dumps(payload, ensure_ascii=False)
        if self._safe_publish(self._conveyor_pub, msg):
            try:
                self.node.get_logger().info(f"[HMI] /conveyor_cmd -> {msg.data}")
            except Exception:
                pass

    def publish_fleet_map_context(self, payload: dict) -> bool:
        """Publish the active route map for this local AGV.

        ``AGV_ROBOT_ID`` (or ``robot_id`` in ~/.agv_hmi/config.json) must
        match the ``robot_id`` used to start Fleet Agent.
        """
        if not self._ros_context_alive():
            return False
        try:
            data = dict(payload or {})
            robot_id = str(data.get("robot_id") or self._fleet_robot_id).strip().upper()
            if not _ROBOT_ID_RE.fullmatch(robot_id):
                raise ValueError(T("robot_id không hợp lệ: {!r}", robot_id))
            map_id = str(data.get("map_id", "")).strip().upper()
            if not _MAP_ID_RE.fullmatch(map_id):
                raise ValueError(T("map_id không hợp lệ: {!r}", map_id))
            data["robot_id"] = robot_id
            data["map_id"] = map_id
            data["map_version"] = max(1, int(data.get("map_version", 1)))
            data["frame_id"] = str(data.get("frame_id") or "map")
            data["stamp"] = float(data.get("stamp") or time.time())
            msg = String()
            msg.data = json.dumps(data, ensure_ascii=False, separators=(",", ":"))
            ok = self._safe_publish(self._fleet_map_context_pub, msg)
            if ok:
                try:
                    self.node.get_logger().info(
                        "[HMI] /fleet/map_context -> "
                        f"robot={robot_id}, map={map_id} v{data['map_version']}, "
                        f"route={data.get('route_name') or data.get('route_id') or '-'}"
                    )
                except Exception:
                    pass
            return ok
        except Exception as exc:
            try:
                self.node.get_logger().warn(f"Fleet map context publish failed: {exc}")
            except Exception:
                pass
            return False

    def spin_once(self):
        pass  # spin thread handles everything

    def _path_cb(self, msg: Path):
        pts = []
        for pose_stamped in msg.poses:
            x = float(pose_stamped.pose.position.x)
            y = float(pose_stamped.pose.position.y)
            pts.append((x, y))
        if pts:
            self.path_signal.emit(pts)

    # ── Shutdown ──────────────────────────────────────────────────
    def shutdown(self):
        if self._is_shutdown:
            return
        self._is_shutdown = True

        total = (self._scan_tf_exact_ok
                 + self._scan_tf_fallback + self._scan_tf_drop)
        if total > 0:
            try:
                pct_e = self._scan_tf_exact_ok * 100 // total
                pct_f = self._scan_tf_fallback * 100 // total
                pct_d = self._scan_tf_drop * 100 // total
                self.node.get_logger().info(
                    f"[HMI scan TF final] "
                    f"lookback={self._scan_tf_exact_ok}({pct_e}%), "
                    f"fallback={self._scan_tf_fallback}({pct_f}%), "
                    f"drop={self._scan_tf_drop}({pct_d}%)")
            except Exception:
                pass

        try:
            self.node.get_logger().info(
                "[HMI fleet final] "
                f"snapshots={self._fleet_snapshot_count}, "
                f"invalid={self._fleet_snapshot_invalid_count}"
            )
        except Exception:
            pass

        try: self._executor.shutdown(timeout_sec=1.0)
        except Exception: pass
        try: self.node.destroy_node()
        except Exception: pass
        try: rclpy.shutdown()
        except Exception: pass
