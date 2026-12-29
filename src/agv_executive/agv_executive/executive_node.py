#!/usr/bin/env python3
"""Bộ thực thi nhiệm vụ (agv_executive) cho Thái Bình Dương AMRA.

Bộ chạy mission DUY NHẤT trên robot. Mọi nguồn dùng chung một định dạng order (xem order_schema.py):
  ACS (MQTT)   /agv/acs/order_raw   — chỉ khi quyền ACS_AUTO, bị chặn khi ACS bị cô lập
  HMI cục bộ   /agv/hmi/order_raw   — chỉ khi quyền LOCAL_HMI
  STANDALONE   chương trình tự chủ chạy lặp khi mất ACS (failover_core.py)

4.13 — bổ sung:
  * action mới: CONFIRM, LOCAL_TASK, LOCAL_TASK_GROUP, FORK_LIFT/LOWER/INSERT/RETRACT (+ params cho FORK_*)
  * kênh lệnh tức thời của HMI /agv/hmi/instant_action_raw (PAUSE, RESUME, CANCEL, CONFIRM, RETRY_STEP, SKIP_STEP...)
  * lưu order đang chạy xuống đĩa; khởi động lại sẽ khôi phục ở trạng thái PAUSED chờ RESUME
  * phản hồi nhận/từ chối order tại /agv/mission/ack, lịch sử order tại /agv/mission/history (đối soát với ACS)
  * tự chủ khi mất ACS: theo dõi /agv/acs/link, tự chuyển quyền LOCAL_HMI, chạy chương trình tự chủ, trả quyền khi ACS ổn định
  * cô lập ACS (/agv/standalone/ctl {"cmd":"isolate"}): bỏ qua mọi order/lệnh từ ACS, không tự trả quyền

4.17 — tự về sạc (charge_core.py):
  * theo dõi /agv/battery; pin thấp -> xử lý nhiệm vụ dở theo cấu hình (hoàn tất điểm / hết lộ trình), đi tới trạm sạc
    gần nhất (danh sách trạm do HMI gửi /agv/charge/stations), xác nhận sạc bằng tín hiệu tiếp xúc PLC hoặc dòng BMS,
    đầy pin thì chạy lại phần đã bỏ hoặc rảnh chờ lệnh. Cấu hình nhận từ HMI qua /agv/charge/config (lưu đĩa).
  * trạng thái /agv/charge/status; lệnh /agv/charge/ctl {"cmd":"cancel"|"reset"}.

Tính năng đã có từ trước (giữ nguyên):
  - Phân xử quyền điều phối: ACS_AUTO vs LOCAL_HMI; tên service /agv/errors/acknowledge.
  - instant_actions từ ACS: PAUSE, RESUME, CANCEL, SPEED_ADVICE (5.4: nhường đường), SOFT_ESTOP, RELEASE_ESTOP, ACK_ERROR, SET_MODE, SET_AUTHORITY, GO_HOME, GO_CHARGE.
  - Khớp order_id cho trạng thái băng tải (/agv/transfer/status) và càng nâng (/forklift/status).
"""
from __future__ import annotations

import copy
import json
import math
import os
import time
import uuid

import rclpy
from rclpy.action import ActionClient
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy
from geometry_msgs.msg import PoseStamped
from std_msgs.msg import String
from agv_interfaces.msg import Heartbeat, MissionState, ModeState
from agv_interfaces.srv import AcknowledgeError, SetAuthority, SetMode, SoftEstop, TransferCommand

from agv_executive import charge_core as cc
from agv_executive import failover_core as fc
from agv_executive import order_schema as osch
from agv_executive import map_switch_core as msc            # 4.21
from agv_executive import lane_core as lane                  # 4.28
from agv_executive.order_store import OrderStore

try:
    from nav2_msgs.action import NavigateToPose
except ImportError:
    NavigateToPose = None
try:
    from nav2_msgs.msg import SpeedLimit
except ImportError:
    SpeedLimit = None
try:
    from rcl_interfaces.srv import GetParameters            # 4.32: đọc tốc độ hành trình của controller_server
except ImportError:
    GetParameters = None
# 4.17: nguồn dữ liệu cho tự về sạc — thiếu gói nào thì tính năng tương ứng suy giảm nhẹ nhàng (không làm hỏng executive)
try:
    from sensor_msgs.msg import BatteryState
except ImportError:
    BatteryState = None
try:
    from geometry_msgs.msg import PoseWithCovarianceStamped
except ImportError:
    PoseWithCovarianceStamped = None
try:
    from nav_msgs.msg import Odometry                       # 4.27.2: tốc độ xe cho điểm "đi qua"
except ImportError:
    Odometry = None
try:                                                         # 4.28: đi theo làn (follow_path của controller_server)
    from nav2_msgs.action import FollowPath
    from nav_msgs.msg import Path as NavPath
except ImportError:
    FollowPath = None
    NavPath = None
try:
    from agv_interfaces.msg import PlcIoState
except ImportError:
    PlcIoState = None
# 4.21: đổi map trong thang + lùi ra khỏi cabin — thiếu gói thì bước tương ứng báo lỗi rõ ràng
try:
    from nav2_msgs.srv import LoadMap
except ImportError:
    LoadMap = None
try:
    from nav2_msgs.action import BackUp
except ImportError:
    BackUp = None
try:
    from std_srvs.srv import Empty as EmptySrv
except ImportError:
    EmptySrv = None

# STATE_WAITING_CONFIRM mới thêm ở agv_interfaces 4.13; nếu gói interfaces cũ chưa build lại thì dùng PAUSED + detail "confirm: ..."
LOST_TEXT = "mất định vị (localization lost): đặt lại vị trí xe trên bản đồ rồi bấm Tiếp tục"
ST_CONFIRM = getattr(MissionState, "STATE_WAITING_CONFIRM", MissionState.STATE_PAUSED)

# HMI cục bộ luôn được dùng các lệnh an toàn này dù quyền đang ở ACS (người đứng cạnh xe)
# 5.5.6: người ở xe cao hơn ACS. Quyền đang ở ACS thì tại xe vẫn dừng, huỷ, chạy tiếp, thử lại được ngay; muốn giao việc khác thì lấy quyền trước
HMI_ALWAYS = frozenset({"PAUSE", "RESUME", "CANCEL", "RETRY_STEP", "SOFT_ESTOP", "RELEASE_ESTOP", "ACK_ERROR", "SET_AUTHORITY", "SET_MODE"})
# quyền đang ở xe thì ACS chỉ được những lệnh này (dừng, và những lệnh đã hỏi người ở xe)
ACS_WHEN_LOCAL = frozenset({"PAUSE", "SOFT_ESTOP", "RELEASE_ESTOP", "SPEED_ADVICE", "ACK_ERROR", "SET_AUTHORITY", "SET_MODE"})
TAKEOVER_S = 10.0
STATE_NAMES = {
    MissionState.STATE_IDLE: "IDLE", MissionState.STATE_EXECUTING: "EXECUTING", MissionState.STATE_PAUSED: "PAUSED",
    MissionState.STATE_WAITING_TRANSFER: "WAITING_TRANSFER", MissionState.STATE_CHARGING: "CHARGING",
    MissionState.STATE_COMPLETED: "COMPLETED", MissionState.STATE_FAILED: "FAILED",
    MissionState.STATE_CANCELLED: "CANCELLED",
}

MODE_MAP = {
    "AUTO": ModeState.MODE_AUTO,
    "MANUAL": ModeState.MODE_MANUAL,
    "MAINTENANCE": ModeState.MODE_MAINTENANCE,
}
AUTH_MAP = {
    "LOCAL_HMI": ModeState.AUTHORITY_LOCAL_HMI,
    "ACS_AUTO": ModeState.AUTHORITY_ACS_AUTO,
}


class ExecutiveNode(Node):
    def __init__(self) -> None:
        super().__init__("agv_executive")
        for name, val in (
            ("sim_mode", False), ("map_frame", "map"),
            ("home_x", 2.0), ("home_y", 2.0), ("home_yaw", 0.0),
            ("charger_x", 2.0), ("charger_y", 5.5), ("charger_yaw", 0.0),
            ("robot_id", ""),
            ("state_dir", "~/.agv/executive"),
            ("conveyor_topic", "/conveyor_cmd"),
            ("failover_enabled", True),          # tự chủ khi mất ACS
            ("acs_lost_after_s", 10.0),          # mất ACS bao lâu thì chuyển tự chủ
            ("acs_restore_hold_s", 10.0),        # ACS phải ổn định bao lâu mới tính là đã trở lại
            ("handback_mode", "auto_idle"),      # auto_idle | operator
            ("acs_link_stale_s", 5.0),           # quá lâu không có /agv/acs/link => coi như mất (cầu nối MQTT chết)
            ("unreleased_timeout_s", 20.0),      # chờ ACS mở khóa bước bao lâu (khi ACS đã mất) thì huỷ order
            ("battery_topic", "/agv/battery"),   # 4.17: sensor_msgs/BatteryState (percentage 0..1)
            ("pose_topic", "/amcl_pose"),
            ("plc_io_topic", "/agv/plc/io_state"),
            ("battery_stale_s", 10.0),           # dữ liệu pin cũ hơn mức này => coi như không biết
            ("plc_stale_s", 3.0),                # dữ liệu PLC cũ hơn mức này => bỏ qua tín hiệu tiếp xúc
            ("charger_fallback", False),         # cho tự về sạc dùng charger_x/y khi HMI chưa gửi trạm sạc nào
            # 4.21: thang máy / nhiều tầng
            ("fleet_map_root", "~/.agv_hmi/fleet_maps"),   # kho map nhận từ ACS/Fleet (<root>/<map_id>/active.yaml)
            ("map_library_dir", "~/maps"),                 # thư viện map HMI
            ("load_map_service", "/map_server/load_map"),
            ("nomotion_service", "/request_nomotion_update"),
            ("map_switch_timeout_s", 15.0),
            ("backup_action", "backup"),                   # Nav2 behavior BackUp: lùi ra khỏi cabin
            ("backup_speed", 0.10),
            # 4.23: docking băng tải + đi qua điểm không dừng
            ("dock_timeout_s", 120.0),
            ("pass_through_radius_m", 0.6),          # còn cách điểm "đi qua" bao nhiêu thì gửi luôn goal kế tiếp
            # 4.27.2: đổi goal SỚM theo tầm nhìn trước (lookahead) của RPP = tốc độ × lookahead_time, kẹp ≤ max.
            # Đổi muộn (0.6 m cố định) làm điểm nhìn của RPP nhảy sang nhánh mới đã rẽ -> góc lệch > rotate_to_heading_min_angle
            # -> xe dừng xoay tại chỗ ở giao lộ (ở 1.5-2 m/s còn trượt quá góc rồi xoay vòng). Giữ khớp navigation_diff.yaml.
            ("pass_through_lookahead_time_s", 1.5),
            ("pass_through_max_m", 2.5),
            ("odom_topic", "/odom"),
            # 4.28: đi theo làn — đường thẳng giữa hai điểm liên tiếp, gửi thẳng cho controller (không planner)
            ("lane_follow_default", True),            # bước không ghi params.lane -> dùng giá trị này (cả order ACS)
            ("lane_join_tol_m", 0.5),                 # xe lệch làn hơn mức này -> vào làn bằng navigate_to_pose
            ("nav_retry_max", 3), ("nav_retry_s", 3.0),   # 4.31: goal navigate_to_pose lỗi thì thử lại mấy lần, cách nhau bao lâu
            ("lane_retry_s", 2.0),                    # vật cản trên làn: thử đi tiếp mỗi chừng này giây
            ("lane_bypass_after_s", 0.0),             # chờ bao lâu thì cho lách (planner vòng qua); 0 = không lách
            ("lane_give_up_s", 0.0),                  # chờ bao lâu thì báo kẹt E043; 0 = chờ mãi
            ("follow_path_action", "follow_path"),
            ("lane_controller_id", "FollowPath"),
            ("lane_goal_checker_id", "general_goal_checker"),
            # 4.28.1: qua giao lộ không dừng khi đi theo làn (bước NAVIGATE có pass_through) — một đường liền bo góc
            ("lane_junction_fillet_m", 0.5),          # bán kính bo cung tại giao lộ
            ("lane_corner_speed_mps", 0.3),           # tốc độ khi qua giao lộ (giới hạn gửi /speed_limit)
            ("lane_corner_decel_mps2", 0.3),          # giảm tốc trước giao lộ
            ("stop_decel_mps2", 0.2), ("stop_speed_mps", 0.10),    # 4.32: giảm tốc tới điểm dừng (nhỏ hơn phanh thật 0,3 vì có trễ)
            ("start_node_tol_m", 0.4),                # 4.32: đứng cách nút đầu của order không quá mức này -> vào làn luôn
            ("cruise_speed_mps", 0.0),                # 4.32: tốc độ hành trình; 0 = hỏi controller_server (desired_linear_vel)
        ):
            self.declare_parameter(name, val)

        gp = lambda n: self.get_parameter(n).value  # noqa: E731
        self.sim_mode = bool(gp("sim_mode"))
        self.map_frame = str(gp("map_frame"))
        self.robot_id = str(gp("robot_id"))
        self.home_pose = (float(gp("home_x")), float(gp("home_y")), float(gp("home_yaw")))
        self.charger_pose = (float(gp("charger_x")), float(gp("charger_y")), float(gp("charger_yaw")))
        self.acs_link_stale_s = float(gp("acs_link_stale_s"))
        self.unreleased_timeout_s = float(gp("unreleased_timeout_s"))

        self._mode = ModeState.MODE_MANUAL
        self._authority = ModeState.AUTHORITY_LOCAL_HMI
        self._order: dict | None = None
        self._last_order_id = ""
        self._last_order_type = ""
        self._order_source = ""
        self._step_idx = 0
        self._step_started = False
        self._step_started_s = 0.0
        self._step_deadline = 0.0            # LOCAL_TASK / LOCAL_TASK_GROUP: thời điểm xong
        self._unreleased_since: float | None = None
        self._state = MissionState.STATE_IDLE
        self._detail = "ready"
        self._error_code = ""
        self._logged_terminal = ""           # chống ghi lịch sử trùng
        self._saved_key = None

        # Trạng thái bước con: Nav2 / Conveyor / Forklift
        self._nav_goal_handle = None
        self._nav_status = "IDLE"          # IDLE | RUNNING | DONE | FAILED
        self._transfer_status = ("", "IDLE", "")  # (order_id, state, error_code)
        self._fork_status = ("", "idle", "")      # (task_id, state, message)
        self._active_fork_id = ""
        self._hb_last = 0.0

        # Tự chủ khi mất ACS
        self._store = OrderStore(str(gp("state_dir")))
        self._failover = fc.FailoverController(fc.FailoverConfig(
            enabled=bool(gp("failover_enabled")),
            lost_after_s=float(gp("acs_lost_after_s")),
            restore_hold_s=float(gp("acs_restore_hold_s")),
            handback_mode=str(gp("handback_mode")),
        ))
        self._program = fc.StandaloneProgram()
        self._isolated = bool(self._store.load_flags().get("acs_isolated", False))
        self._takeover: list | None = None       # 5.5.6: người ở xe đang lấy quyền [ai, hạn chót, lần hỏi kế]
        self._acs_link_state: str | None = None
        self._acs_link_rx: float | None = None
        self._handback_ready = False
        self._speed_limited = False
        self._status_last = 0.0
        self._status_key = None

        # Tự về sạc (4.17)
        flags = self._store.load_flags()
        cfg0, _w = cc.config_from_dict(flags.get("charge_cfg") or {})
        self._charge = cc.ChargeController(cfg0)
        self._charge_warns: list[str] = list(_w)
        self._charge_stations: list[dict] = self._sanitize_stations(flags.get("charge_stations"))
        self._charge_fallback = bool(gp("charger_fallback"))
        self.battery_stale_s = float(gp("battery_stale_s"))
        self.plc_stale_s = float(gp("plc_stale_s"))
        self._batt: tuple[float | None, float | None, float] | None = None   # (pct, current_a, t)
        self._plc: tuple[bool, int, int, float] | None = None                # (online, sensor_mask, pio_in, t)
        self._pose: tuple[float, float] | None = None
        self._last_goal_xy: tuple[float, float] | None = None
        self._saved_mission: dict | None = None
        self._standalone_hold = False       # đã gác chương trình tự chủ để đi sạc: không tự chạy lại trừ khi được lệnh
        self._charge_target = ""            # tên (nếu có) hoặc id trạm sạc đang đi tới — để HMI hiển thị
        self._charge_key = None
        self._charge_last = 0.0

        latched = QoSProfile(
            depth=1,
            reliability=ReliabilityPolicy.RELIABLE,
            durability=DurabilityPolicy.TRANSIENT_LOCAL,
        )
        self.create_subscription(ModeState, "/agv/mode", self._on_mode, latched)
        self.create_subscription(String, "/agv/acs/order_raw", lambda m: self._accept_order(m.data, "ACS"), 10)
        self.create_subscription(String, "/agv/hmi/order_raw", lambda m: self._accept_order(m.data, "LOCAL_HMI"), 10)
        self.create_subscription(String, "/agv/acs/instant_action_raw", lambda m: self._on_instant_action(m, "ACS"), 10)
        self.action_result_pub = self.create_publisher(String, "/agv/acs/action_result", 10)      # 5.5.4: kết quả thật của lệnh ACS
        self.create_subscription(String, "/agv/hmi/instant_action_raw", lambda m: self._on_instant_action(m, "LOCAL_HMI"), 10)
        self.create_subscription(String, "/agv/acs/link", self._on_acs_link, 10)
        self.create_subscription(String, "/agv/standalone/program", self._on_program, latched)
        self.create_subscription(String, "/agv/standalone/ctl", self._on_standalone_ctl, 10)
        self.create_subscription(String, "/agv/transfer/status", self._on_transfer_status, 10)
        self.create_subscription(String, "/forklift/status", self._on_forklift_status, 10)
        self.create_subscription(String, "/agv/charge/config", self._on_charge_config, latched)
        self.create_subscription(String, "/agv/charge/stations", self._on_charge_stations, latched)
        self.create_subscription(String, "/agv/charge/ctl", self._on_charge_ctl, 10)
        sensor_qos = QoSProfile(depth=5, reliability=ReliabilityPolicy.BEST_EFFORT)   # khớp được cả publisher reliable lẫn best-effort
        if BatteryState is not None:
            self.create_subscription(BatteryState, str(gp("battery_topic")), self._on_battery, sensor_qos)
        if PoseWithCovarianceStamped is not None:
            self.create_subscription(PoseWithCovarianceStamped, str(gp("pose_topic")), self._on_pose, sensor_qos)
        if PlcIoState is not None:
            self.create_subscription(PlcIoState, str(gp("plc_io_topic")), self._on_plc, sensor_qos)
        if Odometry is not None and str(gp("odom_topic")).strip():                  # 4.27.2
            self.create_subscription(Odometry, str(gp("odom_topic")).strip(), self._on_odom, sensor_qos)

        self.mission_pub = self.create_publisher(MissionState, "/agv/mission/state", 10)
        self.ack_pub = self.create_publisher(String, "/agv/mission/ack", 10)
        self.history_pub = self.create_publisher(String, "/agv/mission/history", latched)
        self.status_pub = self.create_publisher(String, "/agv/standalone/status", latched)
        self.charge_pub = self.create_publisher(String, "/agv/charge/status", latched)
        self.fork_pub = self.create_publisher(String, "/forklift/command", 10)
        # 4.23: docking băng tải (agv_docking/conveyor_dock_node)
        self.dock_pub = self.create_publisher(String, "/agv/dock/command", 10)
        self.create_subscription(String, "/agv/dock/status", self._on_dock_status, 10)
        # 4.25: mất định vị khi đang chạy -> tự PAUSE (người vận hành đặt lại vị trí rồi RESUME)
        self._loc_state = "unknown"
        self._paused_by = ""
        self.create_subscription(String, "/localization/quality", self._on_loc_quality, 10)
        self._dock_status: dict = {}
        self._in_rack: dict | None = None                    # 5.5.1: hồ sơ điểm nhận hàng mà xe đã bắt đầu vào và chưa ra xong
        self._leave_job = ""
        self._dock_job = ""
        self.dock_timeout_s = float(gp("dock_timeout_s"))
        self.pass_radius = float(gp("pass_through_radius_m"))
        self.pass_look_t = max(0.0, float(gp("pass_through_lookahead_time_s")))
        self.pass_max = max(self.pass_radius, float(gp("pass_through_max_m")))
        self._pose_t = 0.0                    # 4.27.2: lúc nhận /amcl_pose (AMCL chỉ phát mỗi ~0.25 m xe đi)
        self._speed = 0.0                     # |v| từ odom
        self._speed_t = 0.0
        self._nav_seq = 0
        self._nav_tries, self._nav_retry_t = 0, 0.0                 # 4.31
        self.nav_retry_max, self.nav_retry_s = max(0, int(gp("nav_retry_max"))), max(0.5, float(gp("nav_retry_s")))
        self._nav_cancel_seq = 0          # 4.27.3: goal gửi trước lần huỷ/tạm dừng này mà Nav2 nhận MUỘN -> huỷ ngay
        self.conveyor_pub = self.create_publisher(String, str(gp("conveyor_topic")), 10)
        self.speed_pub = self.create_publisher(SpeedLimit, "/speed_limit", 10) if SpeedLimit is not None else None
        self.hb_pub = self.create_publisher(Heartbeat, "/agv/heartbeat/agv_executive", 10)

        # Service clients khớp 100% tên service của agv_control, agv_diagnostics, agv_conveyor_opcua
        self.transfer_cli = self.create_client(TransferCommand, "/agv/transfer/command")
        self.mode_cli = self.create_client(SetMode, "/agv/mode/set")
        self.auth_cli = self.create_client(SetAuthority, "/agv/authority/set")
        self.estop_cli = self.create_client(SoftEstop, "/agv/estop/soft")
        self.ack_cli = self.create_client(AcknowledgeError, "/agv/errors/acknowledge")

        self.nav_cli = (
            ActionClient(self, NavigateToPose, "navigate_to_pose")
            if (NavigateToPose is not None and not self.sim_mode)
            else None
        )

        # 4.21: đổi map trong cabin thang máy + lùi ra
        self._map_switch = msc.MapSwitch([gp("fleet_map_root"), gp("map_library_dir")],
                                         timeout_s=float(gp("map_switch_timeout_s")), sim=self.sim_mode)
        self.backup_speed = float(gp("backup_speed"))
        self.load_map_cli = self.create_client(LoadMap, str(gp("load_map_service"))) if LoadMap is not None else None
        self.nomotion_cli = self.create_client(EmptySrv, str(gp("nomotion_service"))) if EmptySrv is not None else None
        self.lane_default = bool(gp("lane_follow_default"))
        self.lane_join_tol = max(0.05, float(gp("lane_join_tol_m")))
        self.lane_defaults = (max(0.5, float(gp("lane_retry_s"))), max(0.0, float(gp("lane_bypass_after_s"))),
                              max(0.0, float(gp("lane_give_up_s"))))
        self.lane_ctl_id = str(gp("lane_controller_id"))
        self.lane_gc_id = str(gp("lane_goal_checker_id"))
        self.follow_cli = (ActionClient(self, FollowPath, str(gp("follow_path_action")))
                           if (FollowPath is not None and NavPath is not None and not self.sim_mode) else None)
        self._bk = None                         # 5.5.5: quãng lùi ra khỏi thang
        self._nav_mode = "free"                 # "lane" (follow_path) | "free" (navigate_to_pose)
        self.lane_fillet = max(0.0, float(gp("lane_junction_fillet_m")))
        self.corner_speed = max(0.05, float(gp("lane_corner_speed_mps")))
        self.corner_decel = max(0.05, float(gp("lane_corner_decel_mps2")))
        self._chain = None                      # 4.28.1: {"steps": [i..k], "corners": {idx: (c, u_in, u_out)}}
        self._chain_alive = False               # goal follow_path của chuỗi còn chạy
        self._chain_done = False                # goal của chuỗi đã tới điểm cuối
        self._chain_failed = False              # goal của chuỗi thất bại (vật cản)
        self.stop_decel = max(0.05, float(gp("stop_decel_mps2")))
        self.stop_speed = max(0.03, float(gp("stop_speed_mps")))
        self.start_tol = float(gp("start_node_tol_m"))
        self.cruise = float(gp("cruise_speed_mps"))
        self._cruise_fixed = self.cruise > 0.0
        self._cruise_cli = (self.create_client(GetParameters, "/controller_server/get_parameters")
                            if (GetParameters is not None and not self._cruise_fixed and not self.sim_mode) else None)
        self._acs_cap = None                    # 5.4: (m/s, hết hạn, vì xe nào) ACS bảo chạy chậm để nhường / theo xe trước
        self._corner_limit = None               # giới hạn tốc độ tuyệt đối đang áp ở giao lộ (m/s)
        self._speed_pct = None                  # % đang áp bởi _set_speed_limit (tự chủ / pin yếu)
        self._lane_wait = lane.BlockWait(*self.lane_defaults)
        self._lane_bypass = False
        self.backup_cli = (ActionClient(self, BackUp, str(gp("backup_action")))
                           if (BackUp is not None and not self.sim_mode) else None)
        self.initpose_pub = (self.create_publisher(PoseWithCovarianceStamped, "/initialpose", 10)
                             if PoseWithCovarianceStamped is not None else None)
        self.map_ctx_pub = self.create_publisher(String, "/fleet/map_context", latched)

        self._restore_from_disk()
        if hasattr(self, "add_on_set_parameters_callback"):              # 5.0: HMI -> Cài đặt đổi ngay, không cần khởi động lại
            self.add_on_set_parameters_callback(self._on_set_params)
        self.create_timer(0.2, self._tick)
        self.create_timer(1.0, self._failover_tick)
        self.get_logger().info(
            f"agv_executive ready (sim={self.sim_mode}, nav2_action={'ON' if self.nav_cli else 'SIM/OFF'}, "
            f"failover={'ON' if self._failover.cfg.enabled else 'OFF'}, isolated={self._isolated}, "
            f"program={'yes' if self._program.has_program() else 'no'})"
        )

    # ------------------------------------------------------------------
    # Khôi phục sau khi khởi động lại
    # ------------------------------------------------------------------
    def _restore_from_disk(self) -> None:
        prog = self._store.load_program()
        if prog:
            self._program.set_program(prog)
        self._publish_history()
        saved = self._store.load_active()
        if not saved:
            return
        try:
            order = osch.parse_order(saved["order"])
        except osch.OrderError:
            self._store.clear_active()
            return
        self._order = order
        self._last_order_id = str(order["order_id"])
        self._last_order_type = str(order.get("order_type", ""))
        self._order_source = str(saved.get("source", ""))
        self._step_idx = max(0, min(int(saved.get("step_idx", 0)), len(order["steps"]) - 1))
        self._step_started = False
        self._state = MissionState.STATE_PAUSED          # không tự chạy lại: vị trí robot có thể đã đổi
        self._detail = (f"restored after restart ({self._order_source}) at step {self._step_idx}: "
                        "kiểm tra vị trí rồi RESUME")
        self.get_logger().warning(f"Khôi phục order {self._last_order_id} bước {self._step_idx} (PAUSED, chờ RESUME)")

    # ------------------------------------------------------------------
    # Subscriptions
    # ------------------------------------------------------------------
    def _on_mode(self, m: ModeState) -> None:
        self._mode = int(m.mode)
        self._authority = int(m.dispatch_authority)
        if self._mode in (ModeState.MODE_ESTOP, ModeState.MODE_FAULT):
            if self._state in (MissionState.STATE_EXECUTING, MissionState.STATE_WAITING_TRANSFER):
                self._cancel_active_subactions()
                self._state = MissionState.STATE_PAUSED
                self._detail = "paused due to FAULT/ESTOP"
        # 5.1.2: người chuyển sang lái tay giữa chừng -> mode_manager bỏ lệnh Nav2, để chạy tiếp thì bước đang làm sẽ báo hỏng
        elif self._mode in (ModeState.MODE_MANUAL, ModeState.MODE_MAINTENANCE) and not self.sim_mode \
                and self._state == MissionState.STATE_EXECUTING:
            self._cancel_active_subactions()
            self._step_started = False
            self._paused_by = "hmi:manual"
            self._state = MissionState.STATE_PAUSED
            self._detail = "paused: manual driving"
        # ACS giành lại quyền khi chương trình tự chủ đang chạy -> dừng chương trình, nhường ACS
        if self._authority != ModeState.AUTHORITY_LOCAL_HMI and self._order_source == "STANDALONE" \
                and self._order is not None:
            self._cancel_active_subactions()
            self._finish_order(MissionState.STATE_CANCELLED, "standalone cancelled: authority taken by ACS")
        if self._authority != ModeState.AUTHORITY_LOCAL_HMI and self._program.running:
            self._stop_standalone("authority changed")
        if self._authority != ModeState.AUTHORITY_LOCAL_HMI:
            self._standalone_hold = False

    def _on_transfer_status(self, m: String) -> None:
        try:
            d = json.loads(m.data)
            self._transfer_status = (
                str(d.get("order_id", "")),
                str(d.get("state", "IDLE")).upper(),
                str(d.get("error_code", "")),
            )
        except ValueError:
            pass

    def _on_forklift_status(self, m: String) -> None:
        try:
            d = json.loads(m.data)
            self._fork_status = (
                str(d.get("id", "")),
                str(d.get("state", "idle")).lower(),
                str(d.get("message", "")),
            )
        except ValueError:
            pass

    def _on_acs_link(self, m: String) -> None:
        try:
            d = json.loads(m.data)
        except ValueError:
            return
        self._acs_link_state = "online" if str(d.get("state", "")).lower() == "online" else "lost"
        self._acs_link_rx = time.monotonic()

    def _acs_state(self, now: float) -> str | None:
        """online | lost | None. Cầu nối MQTT chết (không còn /agv/acs/link) cũng tính là mất ACS."""
        if self._acs_link_rx is None:
            return None
        if now - self._acs_link_rx > self.acs_link_stale_s:
            return "lost"
        return self._acs_link_state

    # ------------------------------------------------------------------
    # Order acceptance
    # ------------------------------------------------------------------
    def _ack(self, order_id: str, accepted: bool, reason: str, source: str) -> None:
        self.ack_pub.publish(String(data=json.dumps(
            {"order_id": order_id, "accepted": accepted, "reason": reason, "source": source,
             "robot_id": self.robot_id}, ensure_ascii=False)))

    def _accept_order(self, raw_json: str, source: str) -> None:
        oid = ""
        try:
            oid = str(json.loads(raw_json).get("order_id", "")) if isinstance(raw_json, str) else ""
        except (ValueError, AttributeError):
            pass

        def reject(reason: str) -> None:
            self.get_logger().warning(f"Từ chối đơn {oid or '?'} từ {source}: {reason}")
            self._ack(oid, False, reason, source)

        # source "CHARGE" = order do chính executive tạo khi pin thấp: không phụ thuộc quyền điều phối (an toàn cho robot)
        if source == "ACS" and self._isolated:
            return reject("acs_isolated")
        if source == "ACS" and self._takeover is not None:
            return reject("local_control")
        if source == "ACS" and self._authority != ModeState.AUTHORITY_ACS_AUTO:
            return reject("authority=LOCAL_HMI")
        if source in ("LOCAL_HMI", "STANDALONE") and self._authority != ModeState.AUTHORITY_LOCAL_HMI:
            return reject("authority=ACS_AUTO")
        if self._mode != ModeState.MODE_AUTO and not self.sim_mode:
            return reject("mode_not_auto")
        try:
            order = osch.parse_order(raw_json)
        except osch.OrderError as exc:
            return reject(f"invalid_order: {exc}")
        # Đang về trạm sạc / đang sạc: không nhận việc mới (ACS biết robot bận sạc). Người vận hành bấm Huỷ sạc để làm việc.
        if source != "CHARGE" and str(order.get("order_type", "")) != "CHARGE" and self._charge.cfg.enabled \
                and self._charge.state in (cc.GOING, cc.CHARGING):
            return reject("charging: robot đang về/đang sạc — huỷ sạc trước khi giao việc")

        # 5.5.5: thiếu bản đồ tầng đến thì từ chối ngay ở đây, không để xe vào cabin rồi mới biết và giữ luôn thang
        if not self.sim_mode and not (self._order is not None and self._order.get("order_id") == order["order_id"]):
            miss = [m for m in (str((s.get("params") or {}).get("map_id") or "") for s in order["steps"]
                             if s.get("action") == "SWITCH_MAP" and not (s.get("params") or {}).get("map_yaml"))
                    if msc.find_map_yaml(m, self._map_switch.roots) is None]
            if miss and any(osch.elevator_phase(s) == "ENTER" for s in order["steps"]):
                return reject(f"no_map: xe chưa có bản đồ {', '.join(miss)}")

        # Hỗ trợ cập nhật horizon (cùng order_id, cùng nguồn, mở thêm cờ released=true)
        if self._order is not None and self._order.get("order_id") == order["order_id"] and self._order_source == source:
            self._order["steps"] = order["steps"]
            self._unreleased_since = None
            self._extend_lane()                      # 4.31: ACS vừa mở thêm đường -> nối dài ngay, không dừng ở nút cũ
            self.get_logger().info(f"Updated order horizon {order['order_id']} ({len(order['steps'])} steps)")
            self._ack(order["order_id"], True, "horizon_updated", source)
            return

        self._cancel_active_subactions()
        self._order = order
        self._last_order_id = str(order["order_id"])
        self._last_order_type = str(order.get("order_type", ""))
        self._order_source = source
        self._step_idx = 0
        self._step_started = False
        self._unreleased_since = None
        self._state = MissionState.STATE_EXECUTING
        self._error_code = ""
        self._logged_terminal = ""
        self._detail = f"accepted {self._last_order_id} ({len(order['steps'])} steps)"
        self.get_logger().info(f"Accepted order {self._last_order_id} from {source} ({len(order['steps'])} steps)")
        self._ack(self._last_order_id, True, "accepted", source)
        if self._loc_state == "lost" and not self.sim_mode:                 # 4.32: trước đây chỉ dừng khi lạc GIỮA nhiệm vụ
            self.get_logger().error("Nhận nhiệm vụ khi đang mất định vị -> PAUSE")
            self._pause_lost()
        self._persist(force=True)

    # ------------------------------------------------------------------
    # 5.0: đổi tham số khi đang chạy (từ HMI). Tham số ngoài LIVE vẫn nhận nhưng chỉ có tác dụng ở lần chạy sau.
    # ------------------------------------------------------------------
    LIVE = {"failover_enabled": bool, "acs_lost_after_s": (1.0, 3600.0), "acs_restore_hold_s": (0.0, 3600.0), "handback_mode": ("auto_idle", "operator"),
            "nav_retry_max": (0, 50), "nav_retry_s": (0.5, 60.0), "lane_follow_default": bool, "lane_retry_s": (0.5, 60.0),
            "lane_bypass_after_s": (0.0, 3600.0), "lane_give_up_s": (0.0, 7200.0), "lane_corner_speed_mps": (0.05, 2.0),
            "lane_junction_fillet_m": (0.0, 3.0), "dock_timeout_s": (5.0, 900.0)}

    def _on_set_params(self, params):
        from rcl_interfaces.msg import SetParametersResult
        for p in params:
            rule = self.LIVE.get(p.name)
            if rule is None:
                continue
            v = p.value
            if rule is bool:
                ok = isinstance(v, bool)
            elif isinstance(rule[0], str):
                ok = v in rule
            else:
                ok = isinstance(v, (int, float)) and not isinstance(v, bool) and rule[0] <= v <= rule[1]
            if not ok:
                return SetParametersResult(successful=False, reason=f"{p.name}={v!r} ngoài khoảng cho phép")
        for p in params:
            if p.name in self.LIVE:
                self._apply_live(p.name, p.value)
        return SetParametersResult(successful=True)

    def _apply_live(self, n: str, v) -> None:
        c = self._failover.cfg
        r, b, g = self.lane_defaults
        if n == "failover_enabled":
            c.enabled = bool(v)                                          # FailoverController tự chuyển DISABLED / UNKNOWN ở nhịp sau
        elif n == "acs_lost_after_s":
            c.lost_after_s = float(v)
        elif n == "acs_restore_hold_s":
            c.restore_hold_s = float(v)
        elif n == "handback_mode":
            c.handback_mode = str(v)
        elif n == "nav_retry_max":
            self.nav_retry_max = int(v)
        elif n == "nav_retry_s":
            self.nav_retry_s = float(v)
        elif n == "lane_follow_default":
            self.lane_default = bool(v)
        elif n == "lane_retry_s":
            self.lane_defaults = (float(v), b, g)                        # áp cho bước kế tiếp
        elif n == "lane_bypass_after_s":
            self.lane_defaults = (r, float(v), g)
        elif n == "lane_give_up_s":
            self.lane_defaults = (r, b, float(v))
        elif n == "lane_corner_speed_mps":
            self.corner_speed = float(v)
        elif n == "lane_junction_fillet_m":
            self.lane_fillet = float(v)
        elif n == "dock_timeout_s":
            self.dock_timeout_s = float(v)
        self.get_logger().info(f"Đổi tham số {n} = {v}")

    # ------------------------------------------------------------------
    # Instant actions
    # ------------------------------------------------------------------
    def _hmi_at_robot_ok(self, atype: str) -> bool:
        """4.26: người đứng tại xe được làm khi quyền đang là ACS_AUTO:
        - CONFIRM khi xe đang chờ xác nhận bốc/dỡ hàng tay (chỉ người tại xe biết hàng đã lên/xuống chưa);
        - RESUME khi chính HMI hoặc lớp an toàn đã tạm dừng (không mở được lần tạm dừng do ACS ra lệnh)."""
        if atype == "CONFIRM":
            return self._state == ST_CONFIRM and self._cur_action() == "CONFIRM"
        if atype == "BYPASS_LANE":                       # 5.0: người tại xe nhìn thấy vật cản và chỗ trống để vòng
            return self._lane_wait.since is not None
        if atype == "RESUME":
            by = str(getattr(self, "_paused_by", ""))
            return self._state == MissionState.STATE_PAUSED and (by.startswith("hmi") or by.startswith("safety"))
        return False

    def _on_loc_quality(self, m: String) -> None:
        try:
            st = str(json.loads(m.data).get("state", "unknown"))
        except (ValueError, AttributeError):
            return
        prev, self._loc_state = self._loc_state, st
        if st == "lost" and prev != "lost":
            busy = (MissionState.STATE_EXECUTING, MissionState.STATE_WAITING_TRANSFER, ST_CONFIRM)
            if self._state in busy:
                self.get_logger().error("Mất định vị khi đang chạy nhiệm vụ -> PAUSE")
                self._pause_lost()

    def _pause_lost(self) -> None:
        self._on_instant_action(String(data=json.dumps(
            {"action_type": "PAUSE", "requested_by": "safety:localization_lost"})), "LOCAL_HMI")
        self._detail = LOST_TEXT

    def _on_instant_action(self, m: String, source: str = "ACS") -> None:
        try:
            act = json.loads(m.data)
        except ValueError:
            return
        if not isinstance(act, dict):
            return
        atype = str(act.get("action_type", "")).upper().strip()
        who = str(act.get("requested_by", "acs:auto" if source == "ACS" else "hmi:local"))
        params = act.get("params") if isinstance(act.get("params"), dict) else {}

        if source == "ACS" and self._isolated:
            self.get_logger().warning(f"Bỏ qua instant action {atype} từ ACS (đang cô lập)")
            self._acs_result(act, False, "isolated")
            return
        if source == "ACS":
            if atype != "SET_MODE":                       # SET_MODE: mode_manager cần đúng chữ "engineer:" cho chế độ bảo trì
                who = f"acs:{who.removeprefix('acs:')}"
            local = self._authority == ModeState.AUTHORITY_LOCAL_HMI or self._takeover is not None
            own = atype == "CANCEL" and self._order_source == "ACS"          # việc cũ của chính ACS còn dở: huỷ được
            if local and atype not in ACS_WHEN_LOCAL and not own:
                self.get_logger().warning(f"Bỏ qua {atype} từ ACS: xe đang chạy theo lệnh tại xe")
                self._acs_result(act, False, "local_control")
                return
            if atype == "RESUME" and self._state == MissionState.STATE_PAUSED and str(self._paused_by).startswith("hmi"):
                self._acs_result(act, False, "held_local")                    # người ở xe tạm dừng thì người ở xe cho chạy tiếp
                return
        if source == "LOCAL_HMI" and atype not in HMI_ALWAYS and self._authority != ModeState.AUTHORITY_LOCAL_HMI \
                and not self._hmi_at_robot_ok(atype):
            self.get_logger().warning(f"Từ chối {atype} từ HMI vì quyền đang là ACS_AUTO")
            self._ack(self._last_order_id, False, f"authority=ACS_AUTO ({atype})", source)
            return

        if atype in ("RESUME", "RETRY_STEP", "SKIP_STEP") and self._mode != ModeState.MODE_AUTO and not self.sim_mode:
            self.get_logger().warning(f"Từ chối {atype}: xe chưa ở chế độ tự động")
            self._ack(self._last_order_id, False, "mode_not_auto", source)
            return

        busy = (MissionState.STATE_EXECUTING, MissionState.STATE_WAITING_TRANSFER, ST_CONFIRM)
        if atype == "PAUSE" and self._state in busy:
            self._paused_by = who                                          # 4.26: ai tạm dừng (cho RESUME tại xe)
            self._cancel_active_subactions()
            self._step_started = False
            self._state = MissionState.STATE_PAUSED
            self._detail = f"paused by {who}"

        elif atype == "RESUME" and self._state == MissionState.STATE_PAUSED:
            if self._loc_state == "lost" and not self.sim_mode:             # 4.32: tiếp tục khi chưa biết mình ở đâu là chạy mù
                self.get_logger().warning("Không tiếp tục được: xe đang mất định vị")
                self._detail = LOST_TEXT
            elif self._order is not None:
                self._state = MissionState.STATE_EXECUTING
                self._step_started = False
                self._detail = f"resumed by {who}"

        elif atype == "CANCEL" and params.get("order_id") and self._order is not None \
                and str(params["order_id"]) != str(self._order.get("order_id", "")):
            # 4.31: lệnh huỷ gửi lại tới muộn, xe đã chạy order khác -> không được huỷ nhầm order mới
            self.get_logger().warning(f"Bỏ qua CANCEL {params['order_id']}: đang chạy {self._order.get('order_id')}")

        elif atype == "CANCEL":
            self._cancel_active_subactions()
            if self._order_source == "STANDALONE":
                self._program.stop()
            if self._charge.state in (cc.GOING, cc.CHARGING):        # huỷ phiên sạc: ngừng tự về sạc tới khi pin hồi
                self._charge_exec(self._charge.user_cancel(time.monotonic()))
                self._set_speed_limit(None)
                self._publish_charge(force=True)
            self._finish_order(MissionState.STATE_CANCELLED, f"cancelled by {who}")

        elif atype == "CONFIRM" and self._order is not None and self._state == ST_CONFIRM \
                and self._cur_action() == "CONFIRM":
            self._complete_step(f"confirmed by {who}")

        elif atype == "BYPASS_LANE" and self._order is not None and self._state == MissionState.STATE_EXECUTING \
                and self._lane_wait.since is not None and not self._lane_bypass:
            # 5.0: không đợi lane_bypass_after_s; planner tìm đường vòng quanh vật cản cho riêng bước này
            self.get_logger().warning(f"Cho phép lách vật cản trên làn theo yêu cầu của {who}")
            self._lane_wait.bypass_after_s = 0.001           # _lane_blocked_tick lần tới sẽ gửi goal cho planner
            self._lane_wait.give_up_s = 0.0

        elif atype == "RETRY_STEP" and self._order is not None and self._state == MissionState.STATE_FAILED:
            self._cancel_active_subactions()
            self._state = MissionState.STATE_EXECUTING
            self._step_started = False
            self._error_code = ""
            self._logged_terminal = ""
            if self._cur_action() == "DOCK_CONVEYOR" and self._station_profile(self._order["steps"][self._step_idx]):
                # 5.5.1: vào giá hỏng thì phải làm lại từ điểm chờ: lùi về bước NAVIGATE ngay trước (bước đó tự cho xe ra khỏi giá trước)
                k = self._step_idx - 1
                if k >= 0 and str(self._order["steps"][k].get("action", "")).upper() in osch.NAV_ACTIONS:
                    self._step_idx = k
            self._detail = f"retry step {self._step_idx} by {who}"

        elif atype == "SPEED_ADVICE" and source == "ACS":
            self._on_speed_advice(params)

        elif atype == "SKIP_STEP" and self._order is not None and self._state in (
                MissionState.STATE_FAILED, MissionState.STATE_PAUSED, ST_CONFIRM):
            self._cancel_active_subactions()
            self._error_code = ""
            self._logged_terminal = ""
            try:
                count = max(1, min(int(params.get("count", 1)), 200))     # HMI bỏ qua trọn một waypoint = nhiều step
            except (TypeError, ValueError):
                count = 1
            first = self._step_idx
            for _ in range(count):
                if self._order is None:
                    break
                self._complete_step(f"steps {first}..{self._step_idx} skipped by {who}")

        elif atype in ("SOFT_ESTOP", "RELEASE_ESTOP"):
            if atype == "SOFT_ESTOP":
                self._cancel_active_subactions()
            if self.estop_cli.service_is_ready():
                req = SoftEstop.Request()
                req.engage = atype == "SOFT_ESTOP"
                req.requested_by = who
                self._watch_result(self.estop_cli.call_async(req), act)
            else:
                self._acs_result(act, False, "mode_manager_off")

        elif atype == "ACK_ERROR":
            if self.ack_cli.service_is_ready():
                req = AcknowledgeError.Request()
                req.code = str(params.get("code", "")).upper()
                req.operator_name = who
                self.ack_cli.call_async(req)

        elif atype == "SET_MODE":
            mode_val = MODE_MAP.get(str(params.get("mode", "")).upper())
            if mode_val is None or not self.mode_cli.service_is_ready():
                self._acs_result(act, False, "bad_value" if mode_val is None else "mode_manager_off")
            else:
                req = SetMode.Request()
                req.mode = int(mode_val)
                req.requested_by = who
                self._watch_result(self.mode_cli.call_async(req), act)

        elif atype == "SET_AUTHORITY":
            auth_val = AUTH_MAP.get(str(params.get("authority", "")).upper())
            if auth_val is None or not self.auth_cli.service_is_ready():
                self._acs_result(act, False, "bad_value" if auth_val is None else "mode_manager_off")
            else:
                if source == "LOCAL_HMI" and int(auth_val) == ModeState.AUTHORITY_LOCAL_HMI:
                    self._take_over(who)
                else:
                    self._watch_result(self._request_authority(int(auth_val), who), act)

        elif atype in ("GO_HOME", "GO_CHARGE") and self._in_elevator():
            # 4.21: đang trong thang — toạ độ home/sạc có thể thuộc map tầng khác: không chạy
            self.get_logger().warning(f"Bỏ qua {atype}: robot đang ở thang máy")
            self._ack(str(self._order["order_id"]) if self._order else "", False, "in_elevator", source)

        elif atype in ("GO_HOME", "GO_CHARGE"):
            if atype == "GO_HOME":
                px, py, pyaw = self.home_pose
                st_id = str(params.get("station_id") or "ST_HOME_01")
            else:
                px, py, pyaw, st_id = self._charge_target_pose(params)
                self._charge_target = next((s["name"] for s in self._charge_stations if s["id"] == st_id and s.get("name")), st_id)   # 5.1
            steps = [{"step_id": "S1", "action": "NAVIGATE", "station_id": st_id, "pose": {"x": px, "y": py, "yaw": pyaw}, "released": True}]
            if atype == "GO_CHARGE":
                steps.append({"step_id": "S2", "action": "CHARGE_START", "station_id": st_id, "released": True})
            quick = {
                "order_id": f"{atype}-{uuid.uuid4().hex[:6].upper()}",
                "order_type": "CHARGE" if atype == "GO_CHARGE" else "MOVE",
                "steps": steps,
            }
            self._accept_order(json.dumps(quick), source)

    def _take_over(self, who: str) -> None:
        """5.5.6: người ở xe lấy quyền. Đang chạy việc của ACS thì bỏ việc đó và dừng xe, rồi hỏi mode_manager tới khi được (nó chỉ nhận khi xe đã đứng)."""
        if self._authority == ModeState.AUTHORITY_LOCAL_HMI:
            return
        if self._order is not None:
            self._cancel_active_subactions()
            self._finish_order(MissionState.STATE_CANCELLED, f"local_takeover: {who}")
        now = time.monotonic()
        self._takeover = [who, now + TAKEOVER_S, now]
        self._takeover_tick(now)

    def _takeover_tick(self, now: float) -> None:
        t = self._takeover
        if t is None:
            return
        if self._authority == ModeState.AUTHORITY_LOCAL_HMI:
            self._takeover = None
        elif now > t[1]:
            self._takeover = None
            self._ack("", False, "takeover_timeout", "LOCAL_HMI")
        elif now >= t[2]:
            t[2] = now + 0.4
            self._request_authority(int(ModeState.AUTHORITY_LOCAL_HMI), t[0])

    def _acs_result(self, act: dict, ok: bool, reason: str = "") -> None:
        """5.5.4: báo cho cầu MQTT kết quả một lệnh có action_id (cầu báo lại ACS và HMI)."""
        if act.get("action_id"):
            self.action_result_pub.publish(String(data=json.dumps({"action_id": act["action_id"], "ok": ok, "reason": reason}, ensure_ascii=False)))

    def _watch_result(self, future, act: dict) -> None:
        if future is None or not act.get("action_id"):
            return

        def done(f):
            try:
                r = f.result()
                self._acs_result(act, bool(getattr(r, "accepted", True)), str(getattr(r, "reason", "") or ""))
            except Exception as exc:                                       # service bị tắt giữa chừng
                self._acs_result(act, False, str(exc)[:120])
        future.add_done_callback(done)

    def _request_authority(self, auth_val: int, who: str):
        if self.auth_cli.service_is_ready():
            req = SetAuthority.Request()
            req.authority = int(auth_val)
            req.requested_by = who
            return self.auth_cli.call_async(req)
        return None

    # ------------------------------------------------------------------
    # Tự chủ: chương trình, điều khiển từ HMI, cô lập
    # ------------------------------------------------------------------
    def _on_program(self, m: String) -> None:
        try:
            prog = json.loads(m.data)
            if prog in (None, {}) or not prog.get("order"):          # xoá chương trình
                self._program.set_program(None)
                self._store.clear_program()
                self.get_logger().info("Đã xoá chương trình tự chủ")
                return
            prog["order"] = osch.parse_order(prog["order"])
        except (ValueError, AttributeError, TypeError, osch.OrderError) as exc:
            self.get_logger().warning(f"Chương trình tự chủ không hợp lệ: {exc}")
            return
        if self._program.program == prog:
            return
        self._program.set_program(prog)
        self._store.save_program(prog)
        self._standalone_hold = False
        self.get_logger().info(f"Đã nhận chương trình tự chủ '{prog.get('name', '')}' ({len(prog['order']['steps'])} bước)")

    def _on_standalone_ctl(self, m: String) -> None:
        try:
            d = json.loads(m.data)
        except ValueError:
            return
        cmd = str(d.get("cmd", "")).lower()
        if cmd == "start":
            self._start_standalone(manual=True)
        elif cmd == "stop":
            self._cancel_active_subactions()
            if self._order_source == "STANDALONE" and self._order is not None:
                self._finish_order(MissionState.STATE_CANCELLED, "standalone stopped by operator")
            self._stop_standalone("operator stop")
        elif cmd == "isolate":
            self._isolated = bool(d.get("on", True))
            self._store.set_flag("acs_isolated", self._isolated)
            self.get_logger().warning(f"Cô lập ACS = {self._isolated}")
            if self._isolated and self._order is not None and self._order_source == "ACS":
                self._cancel_active_subactions()
                self._finish_order(MissionState.STATE_CANCELLED, "acs isolated by operator")
        elif cmd == "handback":
            self._failover.operator_handback()
        self._publish_status(force=True)

    def _start_standalone(self, manual: bool = False) -> bool:
        if not self._program.has_program():
            self.get_logger().warning("Không có chương trình tự chủ")
            return False
        if self._order is not None or self._authority != ModeState.AUTHORITY_LOCAL_HMI:
            return False
        if manual:
            self._standalone_hold = False
        elif self._standalone_hold or self._charge.blocks_new_work():    # đang đi sạc / đã gác để sạc: không tự chạy lại
            return False
        order = self._program.start(time.monotonic())
        if order is None:
            return False
        self._set_speed_limit(self._program.speed_pct)
        self._accept_order(json.dumps(order), "STANDALONE")
        if self._order is None or self._order_source != "STANDALONE":        # bị từ chối (vd mode != AUTO)
            self._program.stop()
            self._set_speed_limit(None)
            return False
        self.get_logger().info(f"Bắt đầu chương trình tự chủ '{self._program.name}' ({'thủ công' if manual else 'failover'})")
        return True

    def _stop_standalone(self, why: str) -> None:
        if self._program.running:
            self.get_logger().info(f"Dừng chương trình tự chủ: {why}")
        self._program.stop()
        self._set_speed_limit(None)

    def _set_speed_limit(self, pct) -> None:
        """Giảm tốc khi tự chủ (Nav2 controller_server nghe /speed_limit, chế độ phần trăm). None = khôi phục 100%."""
        if self.speed_pub is None:
            return
        if pct is None and not self._speed_limited:
            return
        msg = SpeedLimit()
        msg.percentage = True
        msg.speed_limit = float(pct if pct is not None else 100.0)
        self.speed_pub.publish(msg)
        self._speed_limited = pct is not None
        self._speed_pct = pct

    def _refresh_cruise(self) -> None:
        """4.32: tốc độ hành trình đang dùng của controller (HMI / agv_config có thể đổi)."""
        if self._cruise_cli is None or not self._cruise_cli.service_is_ready():
            return
        req = GetParameters.Request()
        req.names = [f"{self.lane_ctl_id}.desired_linear_vel"]

        def done(f):
            try:
                v = float(f.result().values[0].double_value)
            except Exception:
                return
            if v > 0.05:
                self.cruise = v
        fut = self._cruise_cli.call_async(req)
        if fut is not None:
            fut.add_done_callback(done)

    def _set_corner_limit(self, v) -> None:
        """4.28.1: giới hạn tuyệt đối (m/s) khi qua giao lộ; None = trả lại giới hạn % đang có (hoặc bỏ)."""
        if self.speed_pub is None:
            return
        if v is None:
            if self._corner_limit is None:
                return
            self._corner_limit = None
            msg = SpeedLimit()
            msg.percentage = True
            msg.speed_limit = float(self._speed_pct if self._speed_pct is not None else 100.0)
            self.speed_pub.publish(msg)
            return
        if self._corner_limit is not None and abs(self._corner_limit - v) < 0.05:
            return
        self._corner_limit = v
        msg = SpeedLimit()
        msg.percentage = False
        msg.speed_limit = float(v)
        self.speed_pub.publish(msg)

    def _failover_tick(self) -> None:
        now = time.monotonic()
        cmds = self._failover.update(
            now,
            acs=self._acs_state(now),
            authority="LOCAL_HMI" if self._authority == ModeState.AUTHORITY_LOCAL_HMI else (
                "ACS_AUTO" if self._authority == ModeState.AUTHORITY_ACS_AUTO else "NONE"),
            mode_auto=(self._mode == ModeState.MODE_AUTO) or self.sim_mode,
            mission_idle=self._order is None,
            has_program=self._program.has_program(),
            standalone_running=self._program.running,
            isolated=self._isolated,
        )
        for c in cmds:
            self.get_logger().warning(f"failover[{self._failover.state}] -> {c}")
            if c == fc.REQUEST_LOCAL_AUTHORITY:
                self._request_authority(ModeState.AUTHORITY_LOCAL_HMI, "failover:acs_lost")
            elif c == fc.REQUEST_ACS_AUTHORITY:
                self._request_authority(ModeState.AUTHORITY_ACS_AUTO, "failover:acs_restored")
            elif c == fc.START_STANDALONE:
                self._start_standalone()
            elif c == fc.STOP_STANDALONE_AFTER_CYCLE:
                self._program.request_stop_after_cycle()
            elif c == fc.HANDBACK_READY:
                self._handback_ready = True
        if self._failover.state != fc.RESTORING:
            self._handback_ready = False
        self._publish_status()

    def _publish_status(self, force: bool = False) -> None:
        now = time.monotonic()
        acs = self._acs_state(now)
        st = {
            "failover": self._failover.state,
            "reason": self._failover.reason,
            "acs": acs if acs else "unknown",
            "isolated": self._isolated,
            "has_program": self._program.has_program(),
            "program": self._program.name,
            "running": self._program.running,
            "cycles": self._program.cycles,
            "speed_pct": self._program.speed_pct if self._program.has_program() else None,
            "handback_ready": self._handback_ready,
            "handback_mode": self._failover.cfg.handback_mode,
            "robot_id": self.robot_id,
        }
        key = json.dumps(st, sort_keys=True)
        if force or key != self._status_key or (now - self._status_last) >= 5.0:
            self._status_key, self._status_last = key, now
            self.status_pub.publish(String(data=key))

    def _publish_history(self) -> None:
        self.history_pub.publish(String(data=json.dumps(
            {"robot_id": self.robot_id, "orders": self._store.load_history()}, ensure_ascii=False)))

    # ------------------------------------------------------------------
    # Tự về sạc (4.17) — lõi quyết định nằm ở charge_core.py, ở đây chỉ nối vào executive
    # ------------------------------------------------------------------
    @staticmethod
    def _sanitize_stations(raw) -> list[dict]:
        if isinstance(raw, dict):
            raw = raw.get("stations")
        out: list[dict] = []
        for s in raw if isinstance(raw, list) else []:
            try:
                out.append({"id": str(s.get("id", ""))[:64], "name": str(s.get("name", ""))[:64],
                            "x": float(s["x"]), "y": float(s["y"]), "yaw": float(s.get("yaw", 0.0) or 0.0)})
            except (AttributeError, KeyError, TypeError, ValueError):
                continue
            if not all(math.isfinite(out[-1][k]) for k in ("x", "y", "yaw")):
                out.pop()
            if len(out) >= 32:
                break
        return out

    def _on_charge_config(self, m: String) -> None:
        try:
            d = json.loads(m.data)
        except ValueError:
            return
        cfg, warns = cc.config_from_dict(d, base=self._charge.cfg)
        self._charge_warns = warns
        for w in warns:
            self.get_logger().warning(f"Cấu hình sạc: {w}")
        if cfg == self._charge.cfg:
            return
        self._charge.set_config(cfg)
        self._store.set_flag("charge_cfg", cfg.to_dict())
        self.get_logger().info(
            f"Cấu hình tự về sạc: bật={cfg.enabled} bắt đầu≤{cfg.low_pct:g}% khẩn cấp≤{cfg.emergency_pct:g}% "
            f"đầy≥{cfg.full_pct:g}% nhiệm vụ={cfg.mission_policy} sau sạc={cfg.resume_policy} tiếp xúc={cfg.contact_source}")
        self._publish_charge(force=True)

    def _on_charge_stations(self, m: String) -> None:
        try:
            sts = self._sanitize_stations(json.loads(m.data))
        except ValueError:
            return
        if sts == self._charge_stations:
            return
        self._charge_stations = sts
        self._store.set_flag("charge_stations", sts)
        self.get_logger().info(f"Danh sách trạm sạc: {[s['id'] for s in sts]}")

    def _on_charge_ctl(self, m: String) -> None:
        try:
            d = json.loads(m.data)
        except ValueError:
            return
        cmd = str(d.get("cmd", "")).lower() if isinstance(d, dict) else ""
        now = time.monotonic()
        if cmd == "cancel":
            was_charge_order = self._order is not None and self._last_order_type == "CHARGE"
            self._charge_exec(self._charge.user_cancel(now))
            if was_charge_order and self._order is not None:
                self._cancel_active_subactions()
                self._finish_order(MissionState.STATE_CANCELLED, "charge cancelled by operator")
            self._set_speed_limit(None)
        elif cmd == "reset":                                   # thoát FAULT/SUPPRESSED, cho phép tự về sạc lại
            self._charge.reset(now)
        elif cmd == "release":                                 # bỏ gác chương trình tự chủ (chạy lại tay)
            self._standalone_hold = False
        self._publish_charge(force=True)

    def _on_battery(self, m) -> None:
        try:
            p = float(m.percentage)
        except (TypeError, ValueError):
            p = float("nan")
        pct = None if (math.isnan(p) or p < 0.0) else max(0.0, min(100.0, p * 100.0))
        try:
            cur = float(m.current)
            cur = None if math.isnan(cur) else cur
        except (TypeError, ValueError):
            cur = None
        # 4.30: dòng dương vài giây khi hãm (tái sinh) không phải là đang sạc; node đọc pin đã lọc trong power_supply_status
        if cur is not None and cur > 0.0 and getattr(m, "power_supply_status", 0) == 2:      # 2 = DISCHARGING
            cur = 0.0
        self._batt = (pct, cur, time.monotonic())

    def _on_odom(self, m) -> None:
        try:
            self._speed = abs(float(m.twist.twist.linear.x))
            self._speed_t = time.monotonic()
        except (AttributeError, TypeError, ValueError):
            pass

    def _on_pose(self, m) -> None:
        try:
            self._pose = (float(m.pose.pose.position.x), float(m.pose.pose.position.y))
        except (AttributeError, TypeError, ValueError):
            return
        self._pose_t = time.monotonic()
        if self._map_switch.state == msc.LOCALIZING:          # 4.21: đang định vị lại sau khi đổi map
            try:
                q = m.pose.pose.orientation
                yaw = math.atan2(2.0 * (q.w * q.z + q.x * q.y), 1.0 - 2.0 * (q.y * q.y + q.z * q.z))
                c = list(m.pose.covariance)
                self._map_switch.on_pose(self._pose[0], self._pose[1], yaw, float(c[0]), float(c[7]), float(c[35]),
                                         time.monotonic())
            except (AttributeError, TypeError, ValueError, IndexError):
                pass

    def _on_plc(self, m) -> None:
        self._plc = (bool(getattr(m, "online", True)), int(getattr(m, "sensor_mask", 0)),
                     int(getattr(m, "pio_in_mask", 0)), time.monotonic())

    def _battery_now(self, now: float) -> tuple[float | None, float | None]:
        if self._batt is None or now - self._batt[2] > self.battery_stale_s:
            return None, None
        return self._batt[0], self._batt[1]

    def _contact_now(self, now: float) -> bool | None:
        if self._plc is None or not self._plc[0] or now - self._plc[3] > self.plc_stale_s:
            return None
        return cc.read_contact(self._charge.cfg, self._plc[1], self._plc[2])

    def _robot_xy(self) -> tuple[float, float] | None:
        return self._pose or self._last_goal_xy

    def _at_boundary(self) -> bool:
        """Đang ở ranh giới waypoint: chưa bắt đầu bước kế tiếp và bước kế là điểm đầu của một waypoint mới."""
        o = self._order
        if o is None or self._state != MissionState.STATE_EXECUTING or self._step_started:
            return False
        if self._in_elevator():                  # 4.21: trong/đang vào/ra thang máy: không bỏ order để đi sạc
            return False
        steps = o["steps"]
        i = self._step_idx
        if i <= 0 or i >= len(steps):
            return i == 0 and bool(steps)          # chưa làm gì: bỏ được ngay
        a, b = osch.step_wp_index(steps[i - 1]), osch.step_wp_index(steps[i])
        if a >= 0 and b >= 0:
            return a != b
        # order không gắn waypoint (ACS): chỉ bỏ ở chỗ chuẩn bị di chuyển sang điểm mới, không bỏ giữa chừng bốc/dỡ
        return str(steps[i].get("action", "NAVIGATE")).upper() in osch.NAV_ACTIONS

    def _charge_tick(self, now: float) -> None:
        pct, cur = self._battery_now(now)
        is_charge = self._order is not None and self._last_order_type == "CHARGE"
        inp = cc.ChargeInputs(
            now=now, pct=pct, current_a=cur, contact=self._contact_now(now),
            can_act=(self._mode == ModeState.MODE_AUTO) or self.sim_mode,
            has_order=self._order is not None, order_is_charge=is_charge,
            in_charge_step=is_charge and self._state == MissionState.STATE_CHARGING,
            at_boundary=self._at_boundary(),
            stations_available=bool(self._charge_stations) or self._charge_fallback,
            acs_manages=self._authority == ModeState.AUTHORITY_ACS_AUTO and not self._isolated,
        )
        cmds = self._charge.update(inp)
        if cmds:
            self._charge_exec(cmds)
        if self._charge.state == cc.CHARGING and self._speed_limited:      # đã vào trạm: bỏ giới hạn tốc độ khẩn cấp
            self._set_speed_limit(None)
        self._publish_charge(pct=pct, cur=cur)

    def _charge_exec(self, cmds: list) -> None:
        for c in cmds:
            self.get_logger().warning(f"charge[{self._charge.state}] -> {c} (pin={self._battery_now(time.monotonic())[0]})")
            if c in (cc.ABANDON, cc.ABANDON_EMERGENCY):
                self._charge_abandon(emergency=(c == cc.ABANDON_EMERGENCY))
            elif c == cc.GO_CHARGE:
                self._charge_go()
            elif c in (cc.CHARGE_DONE, cc.REDOCK, cc.CHARGE_FAULT):
                self._charge_end_order(c)
            elif c == cc.RESUME_MISSION:
                self._charge_resume()
            elif c == cc.DROP_MISSION:
                self._saved_mission = None

    def _charge_park_standalone(self) -> None:
        """Gác chương trình tự chủ (nếu đang chạy) để robot đi sạc; chạy lại sau khi đầy nếu cấu hình là 'resume'."""
        if self._program.running or self._order_source == "STANDALONE":
            self._saved_mission = {"standalone": True}
            self._standalone_hold = True
            self._charge.has_saved = True
            self._program.stop()
            self._set_speed_limit(None)

    def _charge_abandon(self, emergency: bool) -> None:
        o = self._order
        if o is None or self._last_order_type == "CHARGE":
            return
        src = self._order_source
        pct = self._battery_now(time.monotonic())[0]
        if src == "LOCAL_HMI":
            # khẩn cấp: làm lại từ bước đang dở (không lặp các bước đã xong, vd nâng/hạ càng); ranh giới: bước kế
            self._saved_mission = {"order": copy.deepcopy(o), "step_idx": int(self._step_idx), "source": src}
        elif src == "STANDALONE":
            self._charge_park_standalone()
        else:                                                   # ACS: ACS tự giao lại (điều phối thuộc ACS)
            self._saved_mission = None
            self._charge.has_saved = False
        self._cancel_active_subactions()
        why = "khẩn cấp" if emergency else "pin thấp"
        self._finish_order(MissionState.STATE_CANCELLED,
                           f"battery_low: bỏ nhiệm vụ ({why}, pin={'?' if pct is None else f'{pct:.0f}%'}) tại bước {self._step_idx}")

    def _charge_target_pose(self, params: dict | None = None) -> tuple[float, float, float, str]:
        """(x, y, yaw, station_id): theo params (ACS chỉ định) > trạm sạc gần nhất > charger_x/y (nếu cho phép)."""
        params = params or {}
        pose = params.get("pose") if isinstance(params.get("pose"), dict) else None
        want = str(params.get("station_id") or "")
        if pose is not None:
            try:
                return (float(pose["x"]), float(pose["y"]), float(pose.get("yaw", 0.0)), want or "ST_CHG_01")
            except (KeyError, TypeError, ValueError):
                pass
        st = None
        if want:
            st = next((s for s in self._charge_stations if s["id"] == want), None)
        if st is None:
            st = cc.pick_station(self._charge_stations, self._robot_xy())
        if st is not None:
            return st["x"], st["y"], st["yaw"], st["id"] or "ST_CHG_01"
        return (*self.charger_pose, want or "ST_CHG_01")

    def _charge_target_name(self) -> str:
        """5.1: tên trạm đang tới, lấy từ chính lệnh đang chạy (lệnh tay từ HMI, lệnh ACS, lệnh khôi phục sau khởi động lại)."""
        o = self._order if self._last_order_type == "CHARGE" else None
        sid = next((str(s.get("station_id") or "") for s in (o or {}).get("steps", []) if s.get("station_id")), "") or self._charge_target
        return next((s["name"] for s in self._charge_stations if s["id"] == sid and s.get("name")), sid)

    def _charge_go(self) -> None:
        if self._program.running and self._order is None:       # chế độ "hết lộ trình": chu kỳ tự chủ đã xong
            self._charge_park_standalone()
        px, py, pyaw, st_id = self._charge_target_pose()
        self._charge_target = next((s["name"] for s in self._charge_stations if s["id"] == st_id and s.get("name")), st_id)
        order = {
            "order_id": f"AUTOCHG-{uuid.uuid4().hex[:6].upper()}", "order_type": "CHARGE",
            "steps": [
                {"step_id": "S1", "action": "NAVIGATE", "station_id": st_id,
                 "pose": {"x": px, "y": py, "yaw": pyaw}, "released": True},
                {"step_id": "S2", "action": "CHARGE_START", "station_id": st_id, "released": True},
            ],
        }
        self._accept_order(json.dumps(order), "CHARGE")
        if self._order is not None and self._last_order_type == "CHARGE":
            if self._charge.emergency:
                self._set_speed_limit(self._charge.cfg.emergency_speed_pct)
        else:
            self.get_logger().warning("Không tạo được order về sạc (xem /agv/mission/ack)")

    def _charge_end_order(self, why: str) -> None:
        if self._order is not None and self._last_order_type == "CHARGE":
            if why == cc.CHARGE_DONE:
                self._finish_order(MissionState.STATE_COMPLETED, "charged: đủ pin")
            else:
                self._cancel_active_subactions()
                self._error_code = ""
                self._finish_order(MissionState.STATE_CANCELLED,
                                   "charge_failed: không vào sạc được" if why == cc.CHARGE_FAULT
                                   else "charge_redock: mất tiếp xúc, đậu lại")
        if why != cc.REDOCK:
            self._set_speed_limit(None)

    def _charge_resume(self) -> None:
        sv, self._saved_mission = self._saved_mission, None
        if not sv:
            return
        if sv.get("standalone"):
            self._standalone_hold = False
            if not self._start_standalone():
                self.get_logger().warning("Không chạy lại được chương trình tự chủ sau khi sạc")
            return
        order = copy.deepcopy(sv["order"])
        idx = max(0, min(int(sv.get("step_idx", 0)), len(order["steps"]) - 1))
        order["steps"] = order["steps"][idx:]
        order["order_id"] = f"{str(order.get('order_id', 'ORD'))[:40]}-R{uuid.uuid4().hex[:4]}"
        self._accept_order(json.dumps(order), str(sv.get("source", "LOCAL_HMI")))
        if self._order is None or self._last_order_id != order["order_id"]:
            self.get_logger().warning("Không chạy lại được nhiệm vụ đã bỏ sau khi sạc (xem /agv/mission/ack)")
        else:
            self.get_logger().info(f"Chạy lại nhiệm vụ đã bỏ từ bước {idx}: {order['order_id']}")

    def _publish_charge(self, pct=None, cur=None, force: bool = False) -> None:
        now = time.monotonic()
        c = self._charge
        if pct is None and cur is None and not force:
            pct, cur = self._battery_now(now)
        sv = self._saved_mission
        saved = None
        if sv:
            o = sv.get("order") or {}
            saved = {"kind": "standalone" if sv.get("standalone") else "route",
                     "order_id": str(o.get("order_id", "")), "from_step": int(sv.get("step_idx", 0)),
                     "total": len(o.get("steps", []))}
        cfg = c.cfg
        blocked = c.blocked
        st = {
            "robot_id": self.robot_id, "enabled": cfg.enabled, "state": c.state, "level": c.level, "reason": c.reason,
            "emergency": c.emergency, "attempts": c.attempts, "blocked": blocked,
            "charging": c.charging, "contact": c.contact, "contact_source": cfg.contact_source,
            "pct": None if pct is None else round(pct, 1), "current_a": None if cur is None else round(cur, 2),
            "target": self._charge_target_name() if c.state in (cc.GOING, cc.CHARGING) else "",
            "stations": len(self._charge_stations), "saved": saved, "standalone_hold": self._standalone_hold,
            "warnings": list(self._charge_warns),
            "cfg": cfg.to_dict(),
        }
        key = json.dumps({k: v for k, v in st.items() if k not in ("pct", "current_a")}, sort_keys=True)
        if force or key != self._charge_key or (now - self._charge_last) >= 2.0:
            self._charge_key, self._charge_last = key, now
            self.charge_pub.publish(String(data=json.dumps(st, ensure_ascii=False)))

    # ------------------------------------------------------------------
    # Hoàn tất / lưu trữ
    # ------------------------------------------------------------------
    def _cur_action(self) -> str:
        if self._order is None or not (0 <= self._step_idx < len(self._order["steps"])):
            return ""
        return str(self._order["steps"][self._step_idx].get("action", "NAVIGATE")).upper()

    def _record_terminal(self, state: int, detail: str) -> bool:
        """Ghi lịch sử order một lần cho mỗi trạng thái kết thúc. True nếu vừa ghi mới."""
        key = f"{self._last_order_id}:{state}"
        if key == self._logged_terminal:
            return False
        self._logged_terminal = key
        total = len(self._order["steps"]) if self._order else 0
        self._store.append_history({
            "order_id": self._last_order_id, "order_type": self._last_order_type, "source": self._order_source,
            "state": STATE_NAMES.get(state, str(state)), "step_index": self._step_idx, "total_steps": total,
            "error_code": self._error_code, "detail": detail,
        })
        self._publish_history()
        return True

    def _finish_order(self, state: int, detail: str) -> None:
        """Kết thúc order (COMPLETED / CANCELLED): ghi lịch sử, xoá order đang chạy, báo chương trình tự chủ."""
        if self._order is None and state == MissionState.STATE_CANCELLED and self._state == MissionState.STATE_IDLE:
            return
        self._detail = detail
        self._state = state
        self._record_terminal(state, detail)
        was_standalone = self._order_source == "STANDALONE"
        self._chain, self._chain_alive, self._chain_done = None, False, False      # 4.28.1
        self._chain_failed = False
        self._set_corner_limit(None)
        self._order = None
        self._step_started = False
        self._unreleased_since = None
        self._store.clear_active()
        if was_standalone and self._program.running:
            self._program.on_order_finished(time.monotonic(), ok=(state == MissionState.STATE_COMPLETED))
            if not self._program.running:
                self._set_speed_limit(None)

    def _complete_step(self, detail: str = "") -> None:
        steps = self._order["steps"]
        self._step_idx += 1
        self._step_started = False
        self._unreleased_since = None
        if self._step_idx >= len(steps):
            self._finish_order(MissionState.STATE_COMPLETED, "order completed")
        else:
            self._state = MissionState.STATE_EXECUTING
            if detail:
                self._detail = detail

    def _persist(self, force: bool = False) -> None:
        """Lưu order đang chạy khi (bước, trạng thái) đổi — để khôi phục sau mất điện."""
        if self._order is None:
            self._saved_key = None
            return
        key = (self._last_order_id, self._step_idx, self._state)
        if force or key != self._saved_key:
            self._saved_key = key
            self._store.save_active(self._order, self._step_idx, self._order_source,
                                    STATE_NAMES.get(self._state, str(self._state)))

    # ------------------------------------------------------------------
    # Sub-actions: Nav2 / Conveyor OPC UA / Forklift
    # ------------------------------------------------------------------
    def _cancel_active_subactions(self) -> None:
        self._nav_cancel_seq = self._nav_seq      # 4.27.3: goal đang chờ Nav2 chấp nhận cũng phải bị huỷ khi tới
        self._chain, self._chain_alive, self._chain_done = None, False, False      # 4.28.1
        self._chain_failed = False
        self._set_corner_limit(None)
        if self._nav_goal_handle is not None:
            try:
                self._nav_goal_handle.cancel_goal_async()
            except Exception:
                pass
            self._nav_goal_handle = None
        self._nav_status = "IDLE"

        if self._state == MissionState.STATE_WAITING_TRANSFER and self.transfer_cli.service_is_ready():
            req = TransferCommand.Request()
            req.order_id = self._last_order_id
            req.action = "ABORT"
            self.transfer_cli.call_async(req)

        if self._active_fork_id:
            self.fork_pub.publish(String(data=json.dumps({"id": self._active_fork_id, "cmd": "stop"})))
            self._active_fork_id = ""

        if self._dock_job:                                   # 4.23
            self.dock_pub.publish(String(data=json.dumps({"id": self._dock_job, "cmd": "cancel"})))
            self._dock_job = ""
        self._leave_job = ""

    @staticmethod
    def _station_profile(step: dict) -> bool:
        """5.5.1: bước docking dùng hồ sơ điểm nhận hàng (agv_docking 5.5) chứ không phải docking cũ."""
        p = (step.get("params") or {}).get("profile") if isinstance(step.get("params"), dict) else None
        return isinstance(p, dict) and isinstance(p.get("station"), dict)

    def _tick_leave(self, now: float) -> None:
        """Chờ xe ra khỏi giá rồi mới bắt đầu bước NAVIGATE."""
        ds = self._dock_status
        st = ds.get("state") if ds.get("id") == self._leave_job else ""
        if st == "DONE":
            self._leave_job = self._dock_job = ""
            self._in_rack = None
            self._step_started = False                       # vòng sau gửi Nav2 như thường
        elif st in ("FAILED", "CANCELLED") or now - self._step_started_s > self.dock_timeout_s:
            why = f"{ds.get('error_code', '')}: {ds.get('detail', '')}" if st else "node agv_docking không trả lời"
            if not st:
                self.dock_pub.publish(String(data=json.dumps({"id": self._leave_job, "cmd": "cancel"})))
            self._leave_job = self._dock_job = ""
            self._state = MissionState.STATE_FAILED
            self._error_code = "E040"
            self._detail = f"docking ra khỏi giá {why}"
        else:
            self._detail = f"step {self._step_idx}: ra khỏi giá {ds.get('detail', '')}"

    def _lane_enabled(self, step: dict) -> bool:
        params = step.get("params") if isinstance(step.get("params"), dict) else {}
        return bool(params.get("lane", self.lane_default)) and not self._lane_bypass

    def _send_lane_goal(self, step: dict, x: float, y: float, yaw: float) -> bool:
        """4.28: gửi đường làn thẳng cho controller. False nếu không dùng được làn (bước đầu, xe lệch làn...)."""
        if self.follow_cli is None or self._pose is None or not self._order:
            return False
        a = lane.lane_start(self._order["steps"], self._step_idx, osch.NAV_ACTIONS)
        if a is None:
            return False
        start = lane.join_point(self._pose, a, (x, y), self.lane_join_tol)
        if start is None:
            self.get_logger().info(f"Xe lệch làn ({self._pose[0]:.2f}, {self._pose[1]:.2f}) -> vào làn bằng planner")
            return False
        if not self.follow_cli.server_is_ready():
            return False
        self._refresh_cruise()
        pts, end_yaw = self._lane_chain_points(start, (x, y), yaw)
        path = NavPath()
        path.header.frame_id = self.map_frame
        path.header.stamp = self.get_clock().now().to_msg()
        poses = []
        for px, py, pyaw in lane.polyline_path(pts, end_yaw, self.lane_fillet):
            ps = PoseStamped()
            ps.header.frame_id = self.map_frame
            ps.header.stamp = path.header.stamp
            ps.pose.position.x = px
            ps.pose.position.y = py
            ps.pose.orientation.z = math.sin(pyaw * 0.5)
            ps.pose.orientation.w = math.cos(pyaw * 0.5)
            poses.append(ps)
        path.poses = poses
        goal = FollowPath.Goal()
        goal.path = path
        if hasattr(goal, "controller_id"):
            goal.controller_id = self.lane_ctl_id
        if hasattr(goal, "goal_checker_id"):
            goal.goal_checker_id = self.lane_gc_id
        self._nav_mode = "lane"
        self._nav_status = "RUNNING"
        self._last_goal_xy = (x, y)
        self._chain_alive = self._chain is not None
        self._chain_done = False
        self._chain_failed = False
        self._nav_seq += 1
        seq = self._nav_seq
        fut = self.follow_cli.send_goal_async(goal)
        fut.add_done_callback(lambda f, q=seq: self._on_nav_goal_response(f, q))
        return True

    @staticmethod
    def _step_xy(step: dict):
        p = step.get("pose") if isinstance(step.get("pose"), dict) else step
        return float(p.get("x", 0.0)), float(p.get("y", 0.0)), float(p.get("yaw", 0.0))

    def _lane_chain_points(self, start, target, yaw):
        """4.28.1: nối các bước pass_through liên tiếp thành một đường; đặt self._chain. Trả (điểm, hướng cuối)."""
        self._chain = None
        steps, i = self._order["steps"], self._step_idx
        pts, prev, k, corners = [start, target], start, i, {}
        while True:
            cur = steps[k]
            params = cur.get("params") if isinstance(cur.get("params"), dict) else {}
            if not params.get("pass_through") or k + 1 >= len(steps):
                break
            nxt = steps[k + 1]
            if not nxt.get("released", True):
                break                                     # 4.31: không bao giờ vẽ đường vào nút ACS chưa mở khoá
            nparams = nxt.get("params") if isinstance(nxt.get("params"), dict) else {}
            if (str(nxt.get("action", "NAVIGATE")).upper() not in osch.NAV_ACTIONS or nparams.get("reverse")
                    or not bool(nparams.get("lane", self.lane_default))):
                break
            c = self._step_xy(cur)[:2]
            b = self._step_xy(nxt)[:2]
            if lane.turn_deg(prev, c, b) > lane.MAX_PASS_TURN_DEG or math.hypot(b[0] - c[0], b[1] - c[1]) < 0.1:
                break                                     # quay đầu / điểm trùng: dừng tại tâm như thường
            corners[k] = lane.corner_info(prev, c, b)
            prev = c
            k += 1
            pts.append(b)
        yaw = self._step_xy(steps[k])[2] if k > i else yaw
        if k > i:
            self._chain = {"steps": list(range(i, k + 1)), "corners": corners}
        return pts, yaw

    def _extend_lane(self) -> None:
        """4.31: đang chạy theo làn mà ACS mở thêm bước nối tiếp -> gửi đường dài hơn thay goal cũ (controller_server
        nhận goal follow_path mới mà không dừng xe). Không nối được thì giữ nguyên goal đang chạy."""
        if self._state != MissionState.STATE_EXECUTING or not self._step_started or self._nav_mode != "lane" \
                or self._nav_status != "RUNNING" or not self._order:
            return
        steps = self._order["steps"]
        if not (0 <= self._step_idx < len(steps)):
            return
        end = self._chain["steps"][-1] if self._chain else self._step_idx
        if end + 1 >= len(steps) or not steps[end + 1].get("released", True) \
                or not (steps[end].get("params") or {}).get("pass_through"):
            return
        keep = self._chain
        x, y, yaw = self._step_xy(steps[self._step_idx])
        if not self._send_lane_goal(steps[self._step_idx], x, y, yaw):
            self._chain = keep

    def _chain_tick(self, step: dict, now: float) -> bool:
        """4.28.1: đang trong chuỗi qua giao lộ: giảm tốc trước giao lộ, báo bước xong khi xe đã qua góc."""
        ch = self._chain
        if not ch or self._step_idx not in ch["corners"] or self._pose is None:
            self._apply_cap(self._stop_cap())
            return False
        c, u_in, u_out = ch["corners"][self._step_idx]
        d = math.hypot(self._pose[0] - c[0], self._pose[1] - c[1])
        v_cap = lane.corner_speed(d, self._corner_speed_for(step), self.corner_decel)
        if u_in[0] * u_out[0] + u_in[1] * u_out[1] > lane.STRAIGHT_COS:      # 4.31: nút trên đường thẳng, không phải cua
            v_cap = 9.9
        self._apply_cap(min(v_cap, self._stop_cap()))
        if lane.passed_corner(self._pose, c, u_in, u_out):
            self._apply_cap(9.9)                                             # 5.4: còn đang nhường thì giữ tốc độ nhường
            return True
        return False

    def _stop_cap(self) -> float:
        """4.32: tốc độ cho phép để dừng ĐÚNG điểm cuối với gia tốc phanh thật. RPP chỉ giảm tốc trong
        approach_velocity_scaling_dist (0,6 m), trong khi xe cần v²/2a = 1,1 m ở 0,8 m/s -> trôi quá đích 0,3 m."""
        if self._pose is None or not self._order or not (0 <= self._step_idx < len(self._order["steps"])):
            return 9.9
        steps = self._order["steps"]
        end = self._chain["steps"][-1] if (self._chain and self._nav_mode == "lane"
                                           and self._step_idx in self._chain["steps"]) else self._step_idx
        d, p = 0.0, self._pose
        for k in range(self._step_idx, end + 1):
            q = self._step_xy(steps[k])[:2]
            d += math.hypot(q[0] - p[0], q[1] - p[1])
            p = q
        now = time.monotonic()
        if self._pose_t > 0 and now - self._speed_t <= 1.0:             # AMCL phát thưa: trừ phần xe đã đi thêm
            d -= self._speed * min(0.5, max(0.0, now - self._pose_t))
        return lane.corner_speed(max(0.0, d), self.stop_speed, self.stop_decel, 0.20)

    def _on_speed_advice(self, p: dict) -> None:
        """5.4: ACS điều phối nhường đường. Chỉ được làm xe CHẬM lại, tự hết hạn khi ACS ngừng gửi (mất mạng)."""
        try:
            v = p.get("v_mps")
            v = None if v is None else float(v)
            ttl = min(10.0, max(0.5, float(p.get("ttl_s", 3.0))))
        except (TypeError, ValueError):
            return
        if v is None or not math.isfinite(v):
            self._acs_cap = None
        else:
            self._acs_cap = (max(0.05, v), time.monotonic() + ttl, str(p.get("for", ""))[:40])

    def _apply_cap(self, v_cap: float) -> None:
        if self._acs_cap is not None:
            if time.monotonic() < self._acs_cap[1]:
                v_cap = min(v_cap, self._acs_cap[0])
            else:
                self._acs_cap = None
        # 4.32: /speed_limit tuyệt đối THAY tốc độ hành trình của RPP chứ không chỉ chặn trên. Gửi số lớn hơn tốc độ hành trình
        # là xe TĂNG tốc trước khúc cua (đo được 1,16 m/s thay vì 0,8) -> chỉ gửi khi thực sự thấp hơn.
        top = (self.cruise or 0.8) * (self._speed_pct if self._speed_pct is not None else 100.0) / 100.0
        self._set_corner_limit(v_cap if v_cap < top - 0.02 else None)

    def _corner_speed_for(self, step: dict) -> float:
        params = step.get("params") if isinstance(step.get("params"), dict) else {}
        try:
            return max(0.05, float(params.get("corner_speed_mps", self.corner_speed)))
        except (TypeError, ValueError):
            return self.corner_speed

    def _send_nav2_goal(self, step: dict) -> None:
        if (step.get("params") or {}).get("reverse"):
            # 5.5.5: gửi lại bước lùi ra khỏi thang cũng phải là LÙI. Trước đây gửi goal thường: Nav2 xoay gỡ kẹt ngay trong cabin
            self._send_backup(step)
            return
        if (self._chain and self._step_idx in self._chain["steps"] and self._step_idx != self._chain["steps"][0]
                and self._chain_failed):
            # 4.28.1: goal của chuỗi vừa thất bại (vật cản) đúng lúc chuyển bước -> vào dừng chờ như thường
            self._chain_failed = False
            self._nav_mode = "lane"
            self._nav_status = "FAILED"
            self._last_goal_xy = self._step_xy(step)[:2]
            return
        if (self._chain and self._step_idx in self._chain["steps"] and self._step_idx != self._chain["steps"][0]
                and (self._chain_alive or self._chain_done)):
            # 4.28.1: bước kế trong chuỗi qua giao lộ — goal follow_path đang chạy tiếp, không gửi lại
            self._nav_mode = "lane"
            self._nav_status = "DONE" if (self._chain_done and self._step_idx == self._chain["steps"][-1]) \
                else ("RUNNING" if self._chain_alive else "DONE")
            self._last_goal_xy = self._step_xy(step)[:2]
            return
        pose_d = step.get("pose") if isinstance(step.get("pose"), dict) else step
        x = float(pose_d.get("x", 0.0))
        y = float(pose_d.get("y", 0.0))
        yaw = float(pose_d.get("yaw", 0.0))

        if self.sim_mode or self.nav_cli is None:
            self._nav_status = "RUNNING"
            self._last_goal_xy = (x, y)
            return
        if self._at_start_node(step, x, y):
            self._nav_mode, self._nav_status, self._last_goal_xy = "lane", "DONE", (x, y)
            return
        if self._lane_enabled(step) and self._send_lane_goal(step, x, y, yaw):     # 4.28: đi theo làn
            return
        self._nav_mode = "free"

        if not self.nav_cli.server_is_ready():
            self._nav_status = "FAILED"
            self._error_code = "E004"
            self._detail = "Nav2 action server navigate_to_pose chưa sẵn sàng"
            return

        goal = NavigateToPose.Goal()
        goal.pose = PoseStamped()
        goal.pose.header.frame_id = self.map_frame
        goal.pose.header.stamp = self.get_clock().now().to_msg()
        goal.pose.pose.position.x = x
        goal.pose.pose.position.y = y
        goal.pose.pose.orientation.z = math.sin(yaw * 0.5)
        goal.pose.pose.orientation.w = math.cos(yaw * 0.5)

        self._nav_status = "RUNNING"
        self._last_goal_xy = (x, y)
        self._nav_seq += 1                    # 4.23: goal mới thay goal cũ (đi qua điểm) -> bỏ kết quả của goal cũ
        seq = self._nav_seq
        fut = self.nav_cli.send_goal_async(goal)
        fut.add_done_callback(lambda f, q=seq: self._on_nav_goal_response(f, q))

    def _dock_wait_pose(self):
        """4.32: điểm chờ = điểm NAVIGATE ngay trước bước docking, để agv_docking bù phần xe dừng lệch."""
        prev = self._order["steps"][self._step_idx - 1] if self._order and self._step_idx > 0 else None
        if not prev or str(prev.get("action", "NAVIGATE")).upper() not in osch.NAV_ACTIONS or not isinstance(prev.get("pose"), dict):
            return None
        return [round(v, 4) for v in self._step_xy(prev)]

    def _at_start_node(self, step: dict, x: float, y: float) -> bool:
        """4.32: order ACS bắt đầu bằng nút xe đang đứng. Lệch nút vài cm mà gửi goal thì Nav2 quay xe một vòng để nhích lại.
        Nút đi qua (bước sau đã mở và theo làn) -> coi như đã tới, vào làn đi tiếp."""
        if self._step_idx != 0 or self._pose is None or not (step.get("params") or {}).get("pass_through") \
                or not self._lane_enabled(step) or len(self._order["steps"]) < 2:
            return False
        nxt = self._order["steps"][1]
        return (str(nxt.get("action", "NAVIGATE")).upper() in osch.NAV_ACTIONS and nxt.get("released", True)
                and not (nxt.get("params") or {}).get("reverse") and self._lane_enabled(nxt)
                and math.hypot(self._pose[0] - x, self._pose[1] - y) <= self.start_tol)

    # ------------------------------------------------------------------
    # 4.21: thang máy — lùi ra khỏi cabin, đổi map
    # ------------------------------------------------------------------
    def _in_elevator(self) -> bool:
        """Đang vào cabin (bước ENTER đã bắt đầu), đi thang (RIDE) hoặc đang lùi ra (EXIT)."""
        o = self._order
        if o is None or not (0 <= self._step_idx < len(o["steps"])):
            return False
        ph = osch.elevator_phase(o["steps"][self._step_idx])
        return ph in ("RIDE", "EXIT") or (ph == "ENTER" and self._step_started)

    # ------------------------------------------------------------------
    # 4.23: docking + đi qua điểm không dừng
    # ------------------------------------------------------------------
    def _on_dock_status(self, m: String) -> None:
        try:
            d = json.loads(m.data)
        except ValueError:
            return
        if isinstance(d, dict):
            self._dock_status = d

    def _lane_blocked_tick(self, step: dict, now: float) -> None:
        w = self._lane_wait
        decision = w.decide(now)
        waited = int(w.waited(now))
        if decision == "bypass" and osch.elevator_phase(step):     # 5.5.5: vào / ra thang thì không lách: planner sẽ xoay xe trong cửa cabin
            decision = "retry" if now - w.last_try >= w.retry_s else "wait"
        if decision == "give_up":
            self._state = MissionState.STATE_FAILED
            self._error_code = "E043"
            self._detail = f"lane blocked {waited}s at step {self._step_idx} — kẹt trên làn"
            self.get_logger().error(self._detail)
        elif decision == "bypass":
            self.get_logger().warning(f"Vật cản trên làn {waited}s -> cho phép lách (planner)")
            self._lane_bypass = True
            self._detail = f"lane blocked {waited}s -> bypass (planner)"
            self._send_nav2_goal(step)
        elif decision == "retry":
            w.tries += 1
            w.last_try = now
            self._detail = f"lane blocked {waited}s — waiting (try {w.tries})"
            self._send_nav2_goal(step)
        else:
            self._detail = f"lane blocked {waited}s — waiting"

    def _pass_through_ready(self, step: dict) -> bool:
        """Điểm "đi qua" (params.pass_through): khi robot đã tới gần, coi bước xong để gửi ngay goal kế tiếp
        (Nav2 thay goal mà không dừng xe). Chỉ khi bước sau cũng là NAVIGATE đã được mở khoá."""
        if self.sim_mode or not (step.get("params") or {}).get("pass_through") or self._pose is None:
            return False
        if self._nav_mode == "lane" or self._lane_enabled(step):
            # 4.28 / 4.28.1: bước theo làn (kể cả đoạn "vào làn" bằng planner) không dùng kiểu cua sớm tự do;
            # qua giao lộ theo làn là đường liền bo góc (_chain_tick)
            return False
        o = self._order
        nxt = o["steps"][self._step_idx + 1] if o and self._step_idx + 1 < len(o["steps"]) else None
        if not nxt or nxt.get("action") not in osch.NAV_ACTIONS or not nxt.get("released", True) \
                or (nxt.get("params") or {}).get("reverse"):
            return False
        gx, gy = self._last_goal_xy if self._last_goal_xy else (None, None)
        if gx is None:
            return False
        return self._pass_dist_left(gx, gy) <= self._pass_switch_m()

    def _pass_switch_m(self) -> float:
        """4.27.2: khoảng cách đổi goal = tầm nhìn trước của RPP ở tốc độ hiện tại (≥ pass_through_radius_m)."""
        now = time.monotonic()
        v = self._speed if now - self._speed_t <= 1.0 else 0.0
        return max(self.pass_radius, min(self.pass_max, v * self.pass_look_t))

    def _pass_dist_left(self, gx: float, gy: float) -> float:
        """Khoảng cách còn lại tới điểm đi qua; bù phần xe đã đi kể từ /amcl_pose cuối (AMCL phát thưa)."""
        d = math.hypot(self._pose[0] - gx, self._pose[1] - gy)
        now = time.monotonic()
        if self._pose_t > 0 and now - self._speed_t <= 1.0:
            d -= self._speed * min(1.0, max(0.0, now - self._pose_t))
        return max(0.0, d)

    def _backup_left(self, step: dict) -> float:
        """5.5.5: còn phải lùi bao xa. Lần đầu tính từ vị trí thật trong cabin; tạm dừng / vật cản rồi gửi lại thì trừ phần đã lùi
        (trước đây gửi lại nguyên quãng: xe lùi quá nút cửa ra giữa đường)."""
        key = (self._order["order_id"] if self._order else "", self._step_idx)
        if self._bk is None or self._bk[0] != key:
            nominal = max(0.0, float((step.get("params") or {}).get("backup_m", 1.0)))
            d = nominal
            if self._pose is not None and not self.sim_mode:
                x, y, yaw = self._step_xy(step)
                along = (self._pose[0] - x) * math.cos(yaw) + (self._pose[1] - y) * math.sin(yaw)
                if abs(along - nominal) <= 0.5:              # lệch nhiều hơn: vị trí chưa đáng tin, theo số ACS
                    d = along
            self._bk = [key, d, 0.0, 0.0]                    # khoá, tổng, đã lùi ở các lần trước, đang lùi ở lần này
        self._bk[2] += self._bk[3]
        self._bk[3] = 0.0
        return self._bk[1] - self._bk[2]

    def _on_backup_feedback(self, fb, bk: list) -> None:
        if bk is self._bk:
            bk[3] = max(0.0, float(getattr(fb.feedback, "distance_traveled", 0.0)))

    def _send_backup(self, step: dict) -> None:
        self._nav_mode = "free"
        dist = self._backup_left(step)
        if self.sim_mode:
            self._nav_status = "RUNNING"
            return
        if dist < 0.05:
            self._nav_status = "DONE"
            return
        if self.backup_cli is None or not self.backup_cli.server_is_ready():
            self._nav_status = "FAILED"
            self._error_code = "E004"
            self._detail = "Nav2 behavior 'backup' chưa sẵn sàng — không lùi ra khỏi cabin được"
            return
        goal = BackUp.Goal()
        goal.target.x = dist
        goal.speed = self.backup_speed
        try:
            goal.time_allowance.sec = int(dist / max(self.backup_speed, 0.02) * 3) + 10
        except AttributeError:
            pass
        self._nav_status = "RUNNING"
        self._nav_seq += 1
        seq = self._nav_seq
        fut = self.backup_cli.send_goal_async(goal, feedback_callback=lambda fb, bk=self._bk: self._on_backup_feedback(fb, bk))
        fut.add_done_callback(lambda f, q=seq: self._on_nav_goal_response(f, q))

    def _run_map_cmds(self, cmds: list) -> None:
        for c in cmds:
            if c[0] == "load_map":
                if self.sim_mode:
                    self._run_map_cmds(self._map_switch.on_load_result(True, "sim", time.monotonic()))
                elif self.load_map_cli is None or not self.load_map_cli.service_is_ready():
                    self._map_switch.on_load_result(False, "service load_map chưa sẵn sàng", time.monotonic())
                else:
                    req = LoadMap.Request()
                    req.map_url = c[1]
                    self.load_map_cli.call_async(req).add_done_callback(self._on_load_map_done)
            elif c[0] == "initial_pose" and self.initpose_pub is not None:
                _, x, y, yaw = c
                m = PoseWithCovarianceStamped()
                m.header.frame_id = self.map_frame
                m.header.stamp = self.get_clock().now().to_msg()
                m.pose.pose.position.x = float(x)
                m.pose.pose.position.y = float(y)
                m.pose.pose.orientation.z = math.sin(float(yaw) * 0.5)
                m.pose.pose.orientation.w = math.cos(float(yaw) * 0.5)
                cov = [0.0] * 36
                cov[0] = cov[7] = 0.05
                cov[35] = 0.03
                m.pose.covariance = cov
                self.initpose_pub.publish(m)
            elif c[0] == "map_context":
                self.map_ctx_pub.publish(String(data=json.dumps(c[1], ensure_ascii=False)))
            elif c[0] == "nomotion_update" and self.nomotion_cli is not None and self.nomotion_cli.service_is_ready():
                self.nomotion_cli.call_async(EmptySrv.Request())

    def _on_load_map_done(self, fut) -> None:
        now = time.monotonic()
        try:
            res = fut.result()
            ok = int(getattr(res, "result", 1)) == 0          # nav2 LoadMap: RESULT_SUCCESS = 0
            cmds = self._map_switch.on_load_result(ok, f"result={getattr(res, 'result', '?')}", now)
        except Exception as exc:
            cmds = self._map_switch.on_load_result(False, str(exc), now)
        self._run_map_cmds(cmds)

    def _on_nav_goal_response(self, fut, seq=None) -> None:
        if seq is not None and seq != self._nav_seq or seq is not None and seq <= self._nav_cancel_seq:
            # 4.27.3: phản hồi tới muộn. Goal này gửi TRƯỚC một lần tạm dừng / huỷ -> huỷ ngay, không để xe chạy tiếp.
            # (Goal cũ chỉ bị goal mới hơn thay thế khi đi qua điểm -> Nav2 tự thay, không cần huỷ.)
            if seq <= self._nav_cancel_seq:
                try:
                    gh = fut.result()
                    if gh and gh.accepted:
                        gh.cancel_goal_async()
                        self.get_logger().warning("Huỷ goal Nav2 được chấp nhận sau khi đã tạm dừng / huỷ")
                except Exception:
                    pass
            return
        try:
            gh = fut.result()
        except Exception as exc:
            self._nav_status = "FAILED"
            self._error_code = "E004"
            self._detail = f"Nav2 send_goal error: {exc}"
            return
        if not gh or not gh.accepted:
            self._nav_status = "FAILED"
            self._error_code = "E004"
            self._detail = "Nav2 từ chối goal"
            return
        self._nav_goal_handle = gh
        seq = self._nav_seq
        gh.get_result_async().add_done_callback(lambda f, q=seq: self._on_nav_result(f) if q == self._nav_seq else None)

    def _on_nav_result(self, fut) -> None:
        self._nav_goal_handle = None
        was_chain = self._chain_alive
        self._chain_alive = False
        if self._state != MissionState.STATE_EXECUTING:
            return
        try:
            status = int(fut.result().status)
            # GoalStatus.STATUS_SUCCEEDED == 4
            if status == 4:
                self._chain_done = was_chain
                self._nav_status = "DONE"
            elif was_chain:
                self._chain_failed = True
                self._nav_status = "FAILED"
                self._error_code = "E004"
                self._detail = f"Nav2 kết thúc với status={status}"
            else:
                self._nav_status = "FAILED"
                self._error_code = "E004"
                self._detail = f"Nav2 kết thúc với status={status}"
        except Exception as exc:
            self._nav_status = "FAILED"
            self._error_code = "E004"
            self._detail = f"Nav2 result error: {exc}"

    def _fire_local_tasks(self, tasks: list) -> float:
        """Gửi lệnh cho các task cục bộ (conveyor/buzzer/io) cùng lúc; trả về thời gian (s) task dài nhất."""
        longest = 0.0
        for t in tasks:
            for payload in osch.conveyor_payloads(t):
                self.conveyor_pub.publish(String(data=json.dumps(payload)))
            longest = max(longest, osch.local_task_delay_s(t))
        return longest

    def _start_step(self, step: dict) -> None:
        action = str(step.get("action", "NAVIGATE")).upper()
        station = str(step.get("station_id", ""))
        params = step.get("params") if isinstance(step.get("params"), dict) else {}
        now = time.monotonic()
        self._step_started = True
        self._step_started_s = now
        self._nav_status = "IDLE"
        self._nav_tries = 0                                         # 4.31
        self._active_fork_id = ""
        r, b, g = self.lane_defaults                                # 4.28: chờ vật cản — cấu hình theo bước / mặc định
        self._lane_wait = lane.BlockWait(r, float(params.get("lane_bypass_after_s", b) or 0.0),
                                         float(params.get("lane_give_up_s", g) or 0.0))
        self._lane_bypass = False

        if action in osch.NAV_ACTIONS and params.get("reverse"):
            self._state = MissionState.STATE_EXECUTING
            self._send_backup(step)                 # 4.21: lùi ra khỏi cabin thang

        elif action in osch.NAV_ACTIONS and self._in_rack and not self.sim_mode:
            self._state = MissionState.STATE_EXECUTING        # 5.5.1: xe còn nằm trong giá, Nav2 không quay đầu được ở đó
            self._leave_job = self._dock_job = f"{self._order['order_id']}:{self._step_idx}:out"
            self._dock_status = {}
            self.dock_pub.publish(String(data=json.dumps({"id": self._leave_job, "cmd": "leave", "profile": self._in_rack}, ensure_ascii=False)))

        elif action in osch.NAV_ACTIONS:
            self._state = MissionState.STATE_EXECUTING
            self._send_nav2_goal(step)

        elif action == "SWITCH_MAP":
            self._state = MissionState.STATE_EXECUTING
            self._run_map_cmds(self._map_switch.start(step, now, self.robot_id))

        elif action in ("DOCK_CONVEYOR", "UNDOCK_CONVEYOR"):     # 4.23
            self._state = MissionState.STATE_EXECUTING
            self._dock_job = f"{self._order['order_id']}:{self._step_idx}"
            self._dock_status = {}
            if action == "DOCK_CONVEYOR" and self._station_profile(step):
                self._in_rack = params.get("profile")
            self.dock_pub.publish(String(data=json.dumps({
                "id": self._dock_job, "cmd": "dock" if action == "DOCK_CONVEYOR" else "undock",
                "profile": params.get("profile") or {}, "wait_pose": self._dock_wait_pose()}, ensure_ascii=False)))

        elif action in osch.CONVEYOR_ACTIONS:
            self._state = MissionState.STATE_WAITING_TRANSFER
            if self.transfer_cli.service_is_ready():
                req = TransferCommand.Request()
                req.order_id = str(self._order["order_id"])
                req.station_id = station
                req.action = "LOAD" if action == "CONVEYOR_LOAD" else "UNLOAD"
                req.pallet_id = str(self._order.get("pallet_id", ""))
                req.timeout_s = float(params.get("timeout_s", 30.0))
                self.transfer_cli.call_async(req)
            elif not self.sim_mode:
                self._state = MissionState.STATE_FAILED
                self._error_code = "E013"
                self._detail = "service /agv/transfer/command chưa sẵn sàng"
                return

        elif action in osch.FORK_ACTIONS:
            self._state = MissionState.STATE_EXECUTING
            # id duy nhất mỗi lần chạy: thử lại không bị nhầm với trạng thái 'error' cũ của cùng bước
            self._active_fork_id = f"{self._order['order_id']}-S{self._step_idx}-{uuid.uuid4().hex[:4]}"
            self.fork_pub.publish(String(data=json.dumps(osch.fork_command(step, self._active_fork_id))))

        elif action == "CHARGE_START":
            self._state = MissionState.STATE_CHARGING

        elif action == "CONFIRM":
            self._state = ST_CONFIRM
            self._detail = "confirm: " + str(params.get("prompt", "") or f"step {self._step_idx}")
            return

        elif action == "LOCAL_TASK":
            self._state = MissionState.STATE_EXECUTING
            self._step_deadline = now + self._fire_local_tasks([params["task"]])

        elif action == "LOCAL_TASK_GROUP":
            self._state = MissionState.STATE_EXECUTING
            self._step_deadline = now + self._fire_local_tasks(list(params["tasks"]))

        self._detail = f"step {self._step_idx}: {action} @ {station}"

    # ------------------------------------------------------------------
    # Main 5 Hz state machine loop
    # ------------------------------------------------------------------
    def _tick(self) -> None:
        now = time.monotonic()
        stamp = self.get_clock().now().to_msg()

        self._takeover_tick(now)
        self._charge_tick(now)

        # Chương trình tự chủ: tới giờ chạy vòng kế tiếp
        if (self._program.running and self._order is None and self._program.due(now)
                and self._authority == ModeState.AUTHORITY_LOCAL_HMI
                and not self._standalone_hold and not self._charge.blocks_new_work()):
            order = self._program.build_order()
            if order is not None:
                self._accept_order(json.dumps(order), "STANDALONE")
            if self._order is None:
                self._stop_standalone("cannot start next cycle")

        if self._order is not None and self._state in (
            MissionState.STATE_EXECUTING,
            MissionState.STATE_WAITING_TRANSFER,
        ):
            steps = self._order["steps"]
            if self._step_idx >= len(steps):             # horizon bị cắt ngắn
                self._finish_order(MissionState.STATE_COMPLETED, "order completed")
                steps = []
            if steps:
                cur = steps[self._step_idx]
                action = str(cur.get("action", "NAVIGATE")).upper()

                if not cur.get("released", True):
                    if self._unreleased_since is None:
                        self._unreleased_since = now
                    self._detail = f"waiting ACS horizon lock at {cur.get('station_id', '')}"
                    # ACS đã mất mà bước vẫn chưa được mở khóa: không đứng chờ vô hạn -> huỷ gọn để chuyển tự chủ
                    if (now - self._unreleased_since) > self.unreleased_timeout_s and self._acs_state(now) != "online":
                        self._cancel_active_subactions()
                        self._error_code = "E015"
                        self._finish_order(MissionState.STATE_CANCELLED,
                                           f"acs_lost: horizon not released at step {self._step_idx}")
                else:
                    self._unreleased_since = None
                    if not self._step_started:
                        self._start_step(cur)

                    step_done = False
                    if self._leave_job:
                        self._tick_leave(now)                # 5.5.1
                    elif self._state == MissionState.STATE_WAITING_TRANSFER:
                        t_oid, t_state, t_err = self._transfer_status
                        if t_oid == self._order["order_id"] and t_state == "DONE":
                            step_done = True
                        elif t_oid == self._order["order_id"] and t_state == "FAILED":
                            self._state = MissionState.STATE_FAILED
                            self._error_code = t_err or "E014"
                            self._detail = f"transfer failed ({self._error_code})"
                        elif self.sim_mode and (now - self._step_started_s) >= 2.5:
                            step_done = True

                    elif self._state != MissionState.STATE_EXECUTING or not self._step_started:
                        pass                      # _start_step vừa đổi trạng thái (FAILED / CHARGING / CONFIRM)

                    elif action in osch.NAV_ACTIONS:
                        if self.sim_mode and (now - self._step_started_s) >= 2.0:
                            step_done = True
                        elif self._nav_status == "DONE":
                            step_done = True
                        elif self._nav_status == "FAILED" and (self._nav_mode == "lane" or (cur.get("params") or {}).get("reverse")):      # 5.5.5: có người đứng trước cửa thang: chờ rồi lùi tiếp
                            # 4.28: vật cản trên làn -> DỪNG CHỜ (không lách, không xoay gỡ kẹt), thử lại định kỳ
                            self._lane_wait.on_fail(now)
                            self._nav_status = "BLOCKED"
                            self._error_code = ""
                            self._detail = f"lane blocked {int(self._lane_wait.waited(now))}s — waiting"
                        elif self._nav_status == "BLOCKED":
                            self._lane_blocked_tick(cur, now)
                        elif self._nav_status == "FAILED" and self._nav_tries < self.nav_retry_max:
                            # 4.31: lỗi thoáng qua của Nav2 không làm hỏng cả nhiệm vụ: chờ rồi gửi lại goal
                            self._nav_tries += 1
                            self._nav_status, self._nav_retry_t = "RETRY", now + self.nav_retry_s
                            self.get_logger().warning(f"Nav2 lỗi ({self._detail}) -> thử lại {self._nav_tries}/{self.nav_retry_max}")
                        elif self._nav_status == "RETRY":
                            self._detail = f"nav retry {self._nav_tries}/{self.nav_retry_max} at step {self._step_idx}"
                            if now >= self._nav_retry_t:
                                self._error_code = ""
                                self._send_nav2_goal(cur)
                        elif self._nav_status == "FAILED":
                            self._state = MissionState.STATE_FAILED
                        elif self._pass_through_ready(cur):      # 4.23: đi qua không dừng
                            step_done = True
                        elif self._nav_mode == "lane" and self._chain_tick(cur, now):   # 4.28.1: qua giao lộ
                            step_done = True
                        else:
                            if self._nav_mode == "free":         # 4.32: vào điểm bằng planner cũng phanh kịp
                                self._apply_cap(self._stop_cap())
                            self._extend_lane()                  # 4.31: lúc ACS mở đường xe đang giữa góc cua -> thử lại

                    elif action in ("DOCK_CONVEYOR", "UNDOCK_CONVEYOR"):      # 4.23
                        ds = self._dock_status
                        limit = float((cur.get("params") or {}).get("timeout_s", self.dock_timeout_s))
                        if self.sim_mode and (now - self._step_started_s) >= 2.0:
                            step_done = True
                        elif ds.get("id") == self._dock_job and ds.get("state") == "DONE":
                            step_done = True
                            self._dock_job = ""
                            if action == "UNDOCK_CONVEYOR":
                                self._in_rack = None
                        elif ds.get("id") == self._dock_job and ds.get("state") in ("FAILED", "CANCELLED"):
                            self._state = MissionState.STATE_FAILED
                            self._error_code = "E040"
                            self._detail = f"docking {ds.get('error_code', '')}: {ds.get('detail', '')}"
                            self._dock_job = ""
                        elif now - self._step_started_s > limit:
                            self.dock_pub.publish(String(data=json.dumps({"id": self._dock_job, "cmd": "cancel"})))
                            self._state = MissionState.STATE_FAILED
                            self._error_code = "E041"
                            self._detail = f"docking quá {limit:.0f} s (node agv_docking có chạy không?)"
                            self._dock_job = ""
                        else:
                            self._detail = f"step {self._step_idx}: {action} {ds.get('phase', '')} {ds.get('detail', '')}"

                    elif action in osch.FORK_ACTIONS:
                        f_id, f_state, f_msg = self._fork_status
                        if f_id == self._active_fork_id and f_state == "done":
                            step_done = True
                        elif f_id == self._active_fork_id and f_state == "error":
                            self._state = MissionState.STATE_FAILED
                            self._error_code = "E023"
                            self._detail = f"forklift error: {f_msg}"
                        elif self.sim_mode and (now - self._step_started_s) >= 2.0:
                            step_done = True

                    elif action == "SWITCH_MAP":
                        self._run_map_cmds(self._map_switch.tick(now))
                        if self._map_switch.state == msc.DONE:
                            step_done = True
                        elif self._map_switch.state == msc.FAILED:
                            self._state = MissionState.STATE_FAILED
                            self._error_code = self._map_switch.error_code
                            self._detail = self._map_switch.detail
                        else:
                            self._detail = f"step {self._step_idx}: SWITCH_MAP — {self._map_switch.detail}"

                    elif action == "WAIT":
                        wait_s = float((cur.get("params") or {}).get("seconds", 2.0))
                        if (now - self._step_started_s) >= wait_s:
                            step_done = True

                    elif action in ("LOCAL_TASK", "LOCAL_TASK_GROUP"):
                        if now >= self._step_deadline:
                            step_done = True

                    if step_done and self._order is not None:
                        self._complete_step()

        # Order thất bại (giữ lại order để HMI/ACS chọn RETRY_STEP / SKIP_STEP / CANCEL) -> ghi lịch sử một lần
        if self._order is not None and self._state == MissionState.STATE_FAILED:
            if self._record_terminal(MissionState.STATE_FAILED, self._detail) and self._order_source == "STANDALONE":
                self._program.on_order_finished(now, ok=False)
                if not self._program.running:
                    self._set_speed_limit(None)

        self._persist()

        # Publish MissionState (giữ lại order_id vừa hoàn tất để ACS đồng bộ trạng thái COMPLETED/FAILED)
        ms = MissionState()
        ms.header.stamp = stamp
        ms.order_id = str(self._order["order_id"]) if self._order else self._last_order_id
        ms.order_type = str(self._order.get("order_type", "")) if self._order else self._last_order_type
        ms.source = self._order_source
        ms.state = self._state
        total = len(self._order["steps"]) if self._order else 0
        ms.current_step_index = min(self._step_idx, max(0, total - 1))
        ms.total_steps = total
        ms.current_station = (
            str(self._order["steps"][ms.current_step_index].get("station_id", ""))
            if self._order and total
            else ""
        )
        ms.progress_pct = (
            100.0
            if self._state == MissionState.STATE_COMPLETED
            else (100.0 * self._step_idx / total if total else 0.0)
        )
        ms.error_code = self._error_code
        ms.detail = self._detail
        self.mission_pub.publish(ms)

        if (now - self._hb_last) >= 0.5:
            self._hb_last = now
            hb = Heartbeat()
            hb.header.stamp = stamp
            hb.node = "agv_executive"
            hb.state = Heartbeat.STATE_OK
            hb.detail = self._detail
            self.hb_pub.publish(hb)


def main(args=None) -> None:
    rclpy.init(args=args)
    node = ExecutiveNode()
    if os.environ.get("AGV_JOBS_CHILD"):                       # 5.5.6: HMI mở; HMI đóng hoặc chết thì tự thoát, xe dừng
        from rclpy.clock import Clock                          # giờ thật: Gazebo tắt thì /clock đứng, đồng hồ mô phỏng không gọi nữa
        parent = os.getppid()

        def watch():
            if os.getppid() != parent:
                raise SystemExit(0)
        node.create_timer(1.0, watch, clock=Clock())
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, SystemExit):
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == "__main__":
    main()