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
  - instant_actions từ ACS: PAUSE, RESUME, CANCEL, SOFT_ESTOP, RELEASE_ESTOP, ACK_ERROR, SET_MODE, SET_AUTHORITY, GO_HOME, GO_CHARGE.
  - Khớp order_id cho trạng thái băng tải (/agv/transfer/status) và càng nâng (/forklift/status).
"""
from __future__ import annotations

import copy
import json
import math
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
from agv_executive.order_store import OrderStore

try:
    from nav2_msgs.action import NavigateToPose
except ImportError:
    NavigateToPose = None
try:
    from nav2_msgs.msg import SpeedLimit
except ImportError:
    SpeedLimit = None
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
ST_CONFIRM = getattr(MissionState, "STATE_WAITING_CONFIRM", MissionState.STATE_PAUSED)

# HMI cục bộ luôn được dùng các lệnh an toàn này dù quyền đang ở ACS (người đứng cạnh xe)
HMI_ALWAYS = frozenset({"PAUSE", "SOFT_ESTOP", "RELEASE_ESTOP", "ACK_ERROR", "SET_AUTHORITY"})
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
        self._dock_job = ""
        self.dock_timeout_s = float(gp("dock_timeout_s"))
        self.pass_radius = float(gp("pass_through_radius_m"))
        self._nav_seq = 0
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
        self.backup_cli = (ActionClient(self, BackUp, str(gp("backup_action")))
                           if (BackUp is not None and not self.sim_mode) else None)
        self.initpose_pub = (self.create_publisher(PoseWithCovarianceStamped, "/initialpose", 10)
                             if PoseWithCovarianceStamped is not None else None)
        self.map_ctx_pub = self.create_publisher(String, "/fleet/map_context", latched)

        self._restore_from_disk()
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

        # Hỗ trợ cập nhật horizon (cùng order_id, cùng nguồn, mở thêm cờ released=true)
        if self._order is not None and self._order.get("order_id") == order["order_id"] and self._order_source == source:
            self._order["steps"] = order["steps"]
            self._unreleased_since = None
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
        self._persist(force=True)

    # ------------------------------------------------------------------
    # Instant actions
    # ------------------------------------------------------------------
    def _hmi_at_robot_ok(self, atype: str) -> bool:
        """4.26: người đứng tại xe được làm khi quyền đang là ACS_AUTO:
        - CONFIRM khi xe đang chờ xác nhận bốc/dỡ hàng tay (chỉ người tại xe biết hàng đã lên/xuống chưa);
        - RESUME khi chính HMI hoặc lớp an toàn đã tạm dừng (không mở được lần tạm dừng do ACS ra lệnh)."""
        if atype == "CONFIRM":
            return self._state == ST_CONFIRM and self._cur_action() == "CONFIRM"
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
                self._on_instant_action(String(data=json.dumps(
                    {"action_type": "PAUSE", "requested_by": "safety:localization_lost"})), "LOCAL_HMI")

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
            return
        if source == "LOCAL_HMI" and atype not in HMI_ALWAYS and self._authority != ModeState.AUTHORITY_LOCAL_HMI \
                and not self._hmi_at_robot_ok(atype):
            self.get_logger().warning(f"Từ chối {atype} từ HMI vì quyền đang là ACS_AUTO")
            self._ack(self._last_order_id, False, f"authority=ACS_AUTO ({atype})", source)
            return

        busy = (MissionState.STATE_EXECUTING, MissionState.STATE_WAITING_TRANSFER, ST_CONFIRM)
        if atype == "PAUSE" and self._state in busy:
            self._paused_by = who                                          # 4.26: ai tạm dừng (cho RESUME tại xe)
            self._cancel_active_subactions()
            self._step_started = False
            self._state = MissionState.STATE_PAUSED
            self._detail = f"paused by {who}"

        elif atype == "RESUME" and self._state == MissionState.STATE_PAUSED:
            if self._order is not None:
                self._state = MissionState.STATE_EXECUTING
                self._step_started = False
                self._detail = f"resumed by {who}"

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

        elif atype == "RETRY_STEP" and self._order is not None and self._state == MissionState.STATE_FAILED:
            self._cancel_active_subactions()
            self._state = MissionState.STATE_EXECUTING
            self._step_started = False
            self._error_code = ""
            self._logged_terminal = ""
            self._detail = f"retry step {self._step_idx} by {who}"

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
                self.estop_cli.call_async(req)

        elif atype == "ACK_ERROR":
            if self.ack_cli.service_is_ready():
                req = AcknowledgeError.Request()
                req.code = str(params.get("code", "")).upper()
                req.operator_name = who
                self.ack_cli.call_async(req)

        elif atype == "SET_MODE":
            mode_val = MODE_MAP.get(str(params.get("mode", "")).upper())
            if mode_val is not None and self.mode_cli.service_is_ready():
                req = SetMode.Request()
                req.mode = int(mode_val)
                req.requested_by = who
                self.mode_cli.call_async(req)

        elif atype == "SET_AUTHORITY":
            auth_val = AUTH_MAP.get(str(params.get("authority", "")).upper())
            if auth_val is not None:
                self._request_authority(int(auth_val), who)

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
            steps = [{"step_id": "S1", "action": "NAVIGATE", "station_id": st_id, "pose": {"x": px, "y": py, "yaw": pyaw}, "released": True}]
            if atype == "GO_CHARGE":
                steps.append({"step_id": "S2", "action": "CHARGE_START", "station_id": st_id, "released": True})
            quick = {
                "order_id": f"{atype}-{uuid.uuid4().hex[:6].upper()}",
                "order_type": "CHARGE" if atype == "GO_CHARGE" else "MOVE",
                "steps": steps,
            }
            self._accept_order(json.dumps(quick), source)

    def _request_authority(self, auth_val: int, who: str) -> None:
        if self.auth_cli.service_is_ready():
            req = SetAuthority.Request()
            req.authority = int(auth_val)
            req.requested_by = who
            self.auth_cli.call_async(req)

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
        self._batt = (pct, cur, time.monotonic())

    def _on_pose(self, m) -> None:
        try:
            self._pose = (float(m.pose.pose.position.x), float(m.pose.pose.position.y))
        except (AttributeError, TypeError, ValueError):
            return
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
            "target": self._charge_target if c.state in (cc.GOING, cc.CHARGING) else "",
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

    def _send_nav2_goal(self, step: dict) -> None:
        pose_d = step.get("pose") if isinstance(step.get("pose"), dict) else step
        x = float(pose_d.get("x", 0.0))
        y = float(pose_d.get("y", 0.0))
        yaw = float(pose_d.get("yaw", 0.0))

        if self.sim_mode or self.nav_cli is None:
            self._nav_status = "RUNNING"
            self._last_goal_xy = (x, y)
            return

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
        fut.add_done_callback(lambda f, q=seq: self._on_nav_goal_response(f) if q == self._nav_seq else None)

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

    def _pass_through_ready(self, step: dict) -> bool:
        """Điểm "đi qua" (params.pass_through): khi robot đã tới gần, coi bước xong để gửi ngay goal kế tiếp
        (Nav2 thay goal mà không dừng xe). Chỉ khi bước sau cũng là NAVIGATE đã được mở khoá."""
        if self.sim_mode or not (step.get("params") or {}).get("pass_through") or self._pose is None:
            return False
        o = self._order
        nxt = o["steps"][self._step_idx + 1] if o and self._step_idx + 1 < len(o["steps"]) else None
        if not nxt or nxt.get("action") not in osch.NAV_ACTIONS or not nxt.get("released", True) \
                or (nxt.get("params") or {}).get("reverse"):
            return False
        gx, gy = self._last_goal_xy if self._last_goal_xy else (None, None)
        if gx is None:
            return False
        return math.hypot(self._pose[0] - gx, self._pose[1] - gy) <= self.pass_radius

    def _send_backup(self, step: dict) -> None:
        params = step.get("params") or {}
        dist = float(params.get("backup_m", 1.0))
        if self.sim_mode:
            self._nav_status = "RUNNING"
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
        fut = self.backup_cli.send_goal_async(goal)
        fut.add_done_callback(self._on_nav_goal_response)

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

    def _on_nav_goal_response(self, fut) -> None:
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
        if self._state != MissionState.STATE_EXECUTING:
            return
        try:
            status = int(fut.result().status)
            # GoalStatus.STATUS_SUCCEEDED == 4
            if status == 4:
                self._nav_status = "DONE"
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
        self._active_fork_id = ""

        if action in osch.NAV_ACTIONS and params.get("reverse"):
            self._state = MissionState.STATE_EXECUTING
            self._send_backup(step)                 # 4.21: lùi ra khỏi cabin thang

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
            self.dock_pub.publish(String(data=json.dumps({
                "id": self._dock_job, "cmd": "dock" if action == "DOCK_CONVEYOR" else "undock",
                "profile": params.get("profile") or {}}, ensure_ascii=False)))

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
                    if self._state == MissionState.STATE_WAITING_TRANSFER:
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
                        elif self._nav_status == "FAILED":
                            self._state = MissionState.STATE_FAILED
                        elif self._pass_through_ready(cur):      # 4.23: đi qua không dừng
                            step_done = True

                    elif action in ("DOCK_CONVEYOR", "UNDOCK_CONVEYOR"):      # 4.23
                        ds = self._dock_status
                        limit = float((cur.get("params") or {}).get("timeout_s", self.dock_timeout_s))
                        if self.sim_mode and (now - self._step_started_s) >= 2.0:
                            step_done = True
                        elif ds.get("id") == self._dock_job and ds.get("state") == "DONE":
                            step_done = True
                            self._dock_job = ""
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
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == "__main__":
    main()