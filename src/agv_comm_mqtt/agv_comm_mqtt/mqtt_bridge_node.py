#!/usr/bin/env python3
"""Cầu nối MQTT 5.0 TLS (8883, RSA-2048 + LWT) <-> ROS 2 cho Thái Bình Dương AMRA."""
from __future__ import annotations

from datetime import datetime, timezone
import json
import math
import os
import ssl
import time

import rclpy
from geometry_msgs.msg import PoseWithCovarianceStamped, Twist
from nav_msgs.msg import Odometry
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy
from sensor_msgs.msg import BatteryState
from std_msgs.msg import String
from agv_interfaces.msg import (
    ActiveErrors, CommLink, ConfigInfo, ErrorEvent, Heartbeat, MissionState, ModeState, PioState, PlcIoState,
)

from agv_comm_mqtt import msg_check as MC
from agv_comm_mqtt.acs_link_core import AcsLinkTracker
from agv_comm_mqtt.command_desk import CommandDesk, load                       # 5.5.4

MODE_STR = {
    ModeState.MODE_AUTO: "AUTO",
    ModeState.MODE_MANUAL: "MANUAL",
    ModeState.MODE_MAINTENANCE: "MAINTENANCE",
    ModeState.MODE_FAULT: "FAULT",
    ModeState.MODE_ESTOP: "ESTOP",
}
AUTH_STR = {
    ModeState.AUTHORITY_NONE: "NONE",
    ModeState.AUTHORITY_LOCAL_HMI: "LOCAL_HMI",
    ModeState.AUTHORITY_ACS_AUTO: "ACS_AUTO",
}
MISSION_STR = {
    MissionState.STATE_IDLE: "IDLE",
    MissionState.STATE_EXECUTING: "EXECUTING",
    MissionState.STATE_PAUSED: "PAUSED",
    MissionState.STATE_WAITING_TRANSFER: "WAITING_TRANSFER",
    MissionState.STATE_CHARGING: "CHARGING",
    MissionState.STATE_COMPLETED: "COMPLETED",
    MissionState.STATE_FAILED: "FAILED",
    MissionState.STATE_CANCELLED: "CANCELLED",
    getattr(MissionState, "STATE_WAITING_CONFIRM", 8): "WAITING_CONFIRM",
}
ERR_CLASS_STR = {
    ErrorEvent.CLASS_WARNING: "warning",
    ErrorEvent.CLASS_STOP: "stop",
    ErrorEvent.CLASS_SAFETY: "safety",
}


def _iso_now() -> str:
    return datetime.now(timezone.utc).isoformat()


def _yaw(q) -> float:
    return math.atan2(2.0 * (q.w * q.z + q.x * q.y), 1.0 - 2.0 * (q.y * q.y + q.z * q.z))


def _make_mqtt_client(client_id: str, mqtt_mod):
    if hasattr(mqtt_mod, "CallbackAPIVersion"):
        return mqtt_mod.Client(mqtt_mod.CallbackAPIVersion.VERSION2, client_id=client_id, protocol=mqtt_mod.MQTTv5)
    return mqtt_mod.Client(client_id=client_id, protocol=mqtt_mod.MQTTv5)


class MqttBridgeNode(Node):
    def __init__(self) -> None:
        super().__init__("agv_comm_mqtt")
        for name, val in (
            ("robot_id", "TBD_AMR_01_RSA"),
            ("broker_host", "192.168.1.20"),
            ("broker_port", 8883),
            ("use_tls", True),
            ("ca_cert", "~/.agv/gateway/certs/ca.crt"),
            ("client_cert", ""),
            ("client_key", ""),
            ("username", ""),
            ("password", ""),
            ("state_rate_hz", 3.0),
            ("map_id", "factory_main"),
            ("teleop_topic", "/cmd_vel_teleop"),
            ("teleop_timeout_s", 0.30),
            ("max_teleop_linear_mps", 0.50),
            ("max_teleop_angular_rps", 0.60),
            ("acs_heartbeat_topic", "acs/v1/server/heartbeat"),   # ACS server gửi định kỳ; robot dùng để biết ACS còn sống
            ("acs_heartbeat_timeout_s", 15.0),
            ("acs_heartbeat_required", False),                     # True: không có heartbeat = coi như mất ACS
            # --- 4.18: đồng bộ map với ACS qua MQTT (map_sync_mqtt.py) ---
            ("map_sync_enabled", True),
            ("map_upload_enabled", True),        # ACS được xin robot tải map lên
            ("map_download_enabled", True),      # robot nhận map ACS phát (không tự kích hoạt cho Nav2)
            ("fleet_map_root", ""),              # mặc định ~/.agv_hmi/fleet_maps (chung kho với Fleet DDS)
            ("map_library_dir", ""),             # mặc định ~/maps (thư viện map của HMI)
            ("map_chunks_per_tick", 2),          # mảnh 24 KB mỗi 0,1 s (~480 KB/s)
            ("command_consent", "ask"),          # 5.5.4: lệnh đổi quyền / chế độ từ ACS: ask = hỏi người ở xe | auto = làm luôn
            ("fleet_robot_id", ""),              # lọc /fleet/map_context theo robot_id Fleet; rỗng = nhận mọi
            # --- 4.19: đề xuất route lên ACS + đồ thị làn chung ---
            ("acs_routes_enabled", True),
            ("acs_outbox_path", ""),             # mặc định ~/.agv_hmi/acs_outbox.json
            ("acs_graph_dir", ""),               # mặc định ~/.agv_hmi/acs_graph
        ):
            self.declare_parameter(name, val)

        gp = lambda n: self.get_parameter(n).value  # noqa: E731
        self.robot_id = str(gp("robot_id"))
        self.broker_host = str(gp("broker_host"))
        self.broker_port = int(gp("broker_port"))
        self.use_tls = bool(gp("use_tls"))
        self.map_id = str(gp("map_id"))
        self.teleop_timeout_s = float(gp("teleop_timeout_s"))
        self.max_teleop_lin = float(gp("max_teleop_linear_mps"))
        self.max_teleop_ang = float(gp("max_teleop_angular_rps"))

        self.topic_order = f"acs/v1/{self.robot_id}/order"
        self.topic_actions = f"acs/v1/{self.robot_id}/instant_actions"
        self.topic_teleop = f"acs/v1/{self.robot_id}/teleop"
        self.topic_state = f"acs/v1/{self.robot_id}/state"
        self.topic_conn = f"acs/v1/{self.robot_id}/connection"
        self.topic_history = f"acs/v1/{self.robot_id}/history"
        self.topic_factsheet = f"acs/v1/{self.robot_id}/factsheet"     # 4.26: model xe (retained)
        self.topic_incident = f"acs/v1/{self.robot_id}/incident"       # 4.26: người vận hành báo sự cố
        self.topic_acs_hb = str(gp("acs_heartbeat_topic"))
        self._acs_link = AcsLinkTracker(float(gp("acs_heartbeat_timeout_s")), bool(gp("acs_heartbeat_required")))

        # ROS Publishers
        self.order_pub = self.create_publisher(String, "/agv/acs/order_raw", 10)
        self.action_pub = self.create_publisher(String, "/agv/acs/instant_action_raw", 10)
        self.teleop_pub = self.create_publisher(Twist, str(gp("teleop_topic")), 10)
        self.link_pub = self.create_publisher(CommLink, "/agv/comm/link", 10)
        self.hb_pub = self.create_publisher(Heartbeat, "/agv/heartbeat/agv_comm_mqtt", 10)
        self.acs_link_pub = self.create_publisher(String, "/agv/acs/link", 10)   # executive/HMI dùng để quyết định tự chủ

        # Caches trạng thái ROS -> MQTT
        self._mode = "MANUAL"
        self._authority = "LOCAL_HMI"
        self._config_hash = ""
        self._pose = {"map_id": self.map_id, "x": 0.0, "y": 0.0, "yaw": 0.0, "localized": False}     # localized: 5.5.4, chưa có /amcl_pose thì (0; 0) không phải vị trí thật
        self._vel = {"vx": 0.0, "wz": 0.0}
        self._battery = {"percentage": None, "voltage_v": None, "current_a": None, "charging": False}
        self._mission = {"order_id": "", "state": "IDLE", "current_station": "", "step_index": 0, "progress_pct": 0.0}
        self._errors: list[dict] = []
        self._estop_hw = False
        self._carrying = False
        self._plc_io = {
            "online": False, "estop_hw": False, "bumper_left": False, "bumper_right": False,
            "cargo_present": False, "sensor_mask": 0, "tower_light_mask": 0,
        }
        self._pio = {
            "valid": False, "es_ok": False, "ho_avbl": False,
            "l_req": False, "u_req": False, "ready": False,
            "tr_req": False, "busy": False, "compt": False, "state": "IDLE",
        }
        self._transfer_state = "IDLE"
        self._history_json = ""          # lịch sử order gần nhất từ executive, gửi ACS khi nối lại để đối soát
        self._autonomy: dict = {}
        self._active_map_id = ""         # 4.18: map thật đang chạy (từ /fleet/map_context), thay cho param map_id
        self._fleet_robot_id = str(gp("fleet_robot_id")).strip().upper()

        # Teleop Engineer watchdog state
        self._teleop_active = False
        self._teleop_last_rx = 0.0
        self._teleop_last_session = ""
        self._teleop_last_seq = -1

        latched = QoSProfile(depth=1, reliability=ReliabilityPolicy.RELIABLE, durability=DurabilityPolicy.TRANSIENT_LOCAL)
        self.create_subscription(ModeState, "/agv/mode", self._on_mode, latched)
        self.create_subscription(ConfigInfo, "/agv/config_info", self._on_cfg, latched)
        self.create_subscription(ActiveErrors, "/agv/errors/active", self._on_errors, latched)
        self.create_subscription(MissionState, "/agv/mission/state", self._on_mission, 10)
        self.create_subscription(PoseWithCovarianceStamped, "/amcl_pose", self._on_pose, 10)
        self.create_subscription(PoseWithCovarianceStamped, "/amcl_pose", self._on_pose, latched)   # 5.5.4: AMCL chỉ phát khi xe chạy; cầu mở sau vẫn lấy được vị trí cuối
        self.create_subscription(Odometry, "/odometry/filtered", self._on_odom, 10)
        self.create_subscription(BatteryState, "/agv/battery", self._on_battery, 10)
        self.create_subscription(PlcIoState, "/agv/plc/io_state", self._on_plc_io, 10)
        self.create_subscription(PioState, "/agv/pio/state", self._on_pio, 10)
        self.create_subscription(String, "/agv/transfer/status", self._on_transfer_status, 10)
        self.create_subscription(String, "/agv/mission/history", self._on_history, latched)
        self.create_subscription(String, "/agv/standalone/status", self._on_autonomy, latched)
        ctx_qos = QoSProfile(depth=20, reliability=ReliabilityPolicy.RELIABLE, durability=DurabilityPolicy.TRANSIENT_LOCAL)
        self.create_subscription(String, "/fleet/map_context", self._on_map_context, ctx_qos)
        # 4.26: HMI phát model xe (latched) và sự cố người vận hành báo
        self._factsheet = ""
        self.create_subscription(String, "/agv/robot_model", self._on_robot_model, latched)
        self.create_subscription(String, "/agv/hmi/incident", self._on_hmi_incident, 10)

        self._mqtt_connected = False
        self._last_rx: float | None = None
        self._rx_count = 0
        self._tx_count = 0
        self._err_count = 0
        self._last_conn_state = ""
        self._client = None
        self._map_sync = self._make_map_sync(gp) if bool(gp("map_sync_enabled")) else None
        self._routes = self._make_routes(gp, latched) if bool(gp("acs_routes_enabled")) else None

        # 5.5.4: lệnh của ACS: hỏi người ở xe, báo lại ACS từng lệnh (command_desk.py)
        self.topic_action_ack = f"acs/v1/{self.robot_id}/instant_actions/ack"
        self.topic_order_ack = f"acs/v1/{self.robot_id}/order/ack"
        self.cmd_pub = self.create_publisher(String, "/agv/acs/commands", latched)
        self._holding = {"own": False, "paused_by_hmi": False}        # 5.5.6
        self._desk = CommandDesk(self.robot_id, lambda a: self.action_pub.publish(String(data=json.dumps(a, ensure_ascii=False))),
                                 lambda a: self._mqtt_publish(self.topic_action_ack, json.dumps(a, ensure_ascii=False, separators=(",", ":")), 1, False),
                                 self._publish_commands, consent=str(gp("command_consent")), state=lambda: {"mode": self._mode, "authority": self._authority, **self._holding})
        self.create_subscription(String, "/agv/hmi/command_reply", lambda m: self._desk.on_reply(load(m.data) or {}), 10)
        self.create_subscription(String, "/agv/acs/action_result", lambda m: self._desk.on_result(load(m.data) or {}), 10)
        # 5.5.4: HMI bấm Gửi lên ACS; trả tình trạng bản đồ + lộ trình trong một bản tin latched
        self._share_sig = ""
        self.share_pub = self.create_publisher(String, "/agv/acs/share_status", latched)
        self.create_subscription(String, "/agv/acs/map_share", self._on_map_share, 10)
        self._setup_mqtt(
            os.path.expanduser(str(gp("ca_cert"))),
            os.path.expanduser(str(gp("client_cert"))) if str(gp("client_cert")) else "",
            os.path.expanduser(str(gp("client_key"))) if str(gp("client_key")) else "",
            str(gp("username")),
            str(gp("password")),
        )
        self.create_timer(1.0 / max(1.0, float(gp("state_rate_hz"))), self._publish_state)
        self._reconnect_at = None                                          # 5.0
        if hasattr(self, "add_on_set_parameters_callback"):
            self.add_on_set_parameters_callback(self._on_set_params)
        self.create_timer(0.2, self._reconnect_tick)
        self.create_timer(0.05, self._teleop_watchdog)
        self.create_timer(1.0, self._publish_health)
        self.create_timer(0.5, self._publish_share)
        self.create_timer(0.2, self._desk.tick)
        self._publish_commands()
        if self._map_sync is not None:
            self.create_timer(0.1, self._map_sync.tick)
        if self._routes is not None:
            self.create_timer(1.0, self._routes.tick)

    # 5.0: HMI -> Cài đặt đổi địa chỉ ACS khi đang chạy: ngắt kết nối cũ, nối lại theo giá trị mới
    LINK_PARAMS = ("broker_host", "broker_port", "use_tls", "ca_cert", "client_cert", "client_key", "username", "password")

    def _on_set_params(self, params):
        from rcl_interfaces.msg import SetParametersResult
        for p in params:
            if p.name == "broker_port" and not 1 <= int(p.value) <= 65535:
                return SetParametersResult(successful=False, reason="broker_port 1..65535")
            if p.name == "command_consent":
                if str(p.value) not in ("ask", "auto"):
                    return SetParametersResult(successful=False, reason="command_consent: ask | auto")
                self._desk.consent = str(p.value); self._publish_commands()
            if p.name == "broker_host" and not str(p.value).strip():
                return SetParametersResult(successful=False, reason="broker_host trống")
        if any(p.name in self.LINK_PARAMS for p in params):
            self._reconnect_at = time.monotonic() + 0.4               # chờ giá trị mới được ghi rồi mới nối lại
        return SetParametersResult(successful=True)

    def _reconnect_tick(self) -> None:
        if self._reconnect_at is None or time.monotonic() < self._reconnect_at:
            return
        self._reconnect_at = None
        gp = lambda n: self.get_parameter(n).value  # noqa: E731
        self.broker_host, self.broker_port, self.use_tls = str(gp("broker_host")).strip(), int(gp("broker_port")), bool(gp("use_tls"))
        old, self._client = self._client, None
        if old is not None:
            old.on_connect = old.on_disconnect = old.on_message = None
            try:
                old.disconnect(); old.loop_stop()
            except Exception as exc:
                self.get_logger().warning(f"MQTT đóng kết nối cũ: {exc}")
        self._mqtt_connected = False
        self._setup_mqtt(os.path.expanduser(str(gp("ca_cert"))), os.path.expanduser(str(gp("client_cert"))),
                         os.path.expanduser(str(gp("client_key"))), str(gp("username")), str(gp("password")))

    def _make_routes(self, gp, latched):
        from agv_comm_mqtt.acs_routes import AcsRouteSync
        self.route_ack_pub = self.create_publisher(String, "/agv/acs/route_ack", 10)
        self.graph_pub = self.create_publisher(String, "/agv/acs/graph", latched)
        kw = {}
        if str(gp("acs_outbox_path")):
            kw["outbox_path"] = os.path.expanduser(str(gp("acs_outbox_path")))
        if str(gp("acs_graph_dir")):
            kw["graph_dir"] = os.path.expanduser(str(gp("acs_graph_dir")))
        sync = AcsRouteSync(
            self.robot_id, self._mqtt_publish,
            on_ack=lambda a: self.route_ack_pub.publish(String(data=json.dumps(a, ensure_ascii=False))),
            on_graph=lambda g: self.graph_pub.publish(String(data=json.dumps(g, ensure_ascii=False))),
            log=lambda m: self.get_logger().info(f"[acs_routes] {m}"), **kw)
        self.create_subscription(String, "/agv/acs/route_proposal", self._on_route_proposal, 10)
        self.graph_pub.publish(String(data=json.dumps(sync.summary(), ensure_ascii=False)))   # đồ thị cache khi khởi động
        return sync

    def _on_route_proposal(self, m: String) -> None:
        res = self._routes.submit(m.data)
        if not res.get("ok"):
            self.route_ack_pub.publish(String(data=json.dumps(
                {"schema": "acs_route_ack_v1", "status": "invalid", "detail": res.get("error", "")}, ensure_ascii=False)))
        elif res.get("queued"):
            self.route_ack_pub.publish(String(data=json.dumps(
                {"schema": "acs_route_ack_v1", "proposal_id": res["proposal_id"], "status": "queued"})))

    def _publish_commands(self) -> None:
        self.cmd_pub.publish(String(data=json.dumps(self._desk.view(), ensure_ascii=False)))

    def _on_order_text(self, text: str) -> None:
        """5.5.4: order hỏng (checksum sai) thì bỏ và báo lại, ACS tự gửi lại."""
        d = load(text)
        if d is None:
            self.order_pub.publish(String(data=text)); return            # executive tự báo lỗi như trước
        ok = MC.verify(d)
        if ok is not None:
            self._mqtt_publish(self.topic_order_ack, json.dumps(MC.seal({"schema": "acs_order_ack_v1", "robot_id": self.robot_id, "order_id": str(d.get("order_id", ""))[:80],
                               "status": "BAD_CHECKSUM" if ok is False else "RECEIVED", "command_checksum": str(d.get("checksum", "")), "at": round(time.time(), 3)}), ensure_ascii=False), 1, False)
        if ok is False:
            self.get_logger().error(f"Bỏ order {d.get('order_id')}: checksum không khớp")
            return
        d.pop(MC.KEY, None)
        self.order_pub.publish(String(data=json.dumps(d, ensure_ascii=False)))

    def _on_action_text(self, text: str) -> None:
        d = load(text)
        if d is None or not self._desk.on_command(d):
            self.action_pub.publish(String(data=text))

    def _on_map_share(self, m: String) -> None:
        try:
            d = json.loads(m.data)
            err = self._map_sync.share(d.get("map_id", ""), str(d.get("name", "")), str(d.get("share_id", ""))) if self._map_sync is not None else "map_sync_off"
        except (ValueError, AttributeError, OSError) as exc:
            err = str(exc)
        self._share_error = err
        self._publish_share()

    def _publish_share(self) -> None:
        d = {"connected": self._mqtt_connected, "error": getattr(self, "_share_error", ""), "robot_id": self.robot_id,
             "maps": self._map_sync.share_view() if self._map_sync is not None else None,
             **(self._routes.share_view() if self._routes is not None else {"routes": None, "outbox": []})}
        text = json.dumps(d, ensure_ascii=False, sort_keys=True, separators=(",", ":"))
        if text != self._share_sig:
            self._share_sig = text
            self.share_pub.publish(String(data=text))

    def _make_map_sync(self, gp):
        try:
            from agv_comm_mqtt.map_sync_mqtt import RobotMapSync
        except ImportError as exc:
            self.get_logger().warning(f"Tắt đồng bộ map (thiếu agv_fleet?): {exc}")
            return None
        kw = {}
        if str(gp("fleet_map_root")):
            kw["root"] = os.path.expanduser(str(gp("fleet_map_root")))
        if str(gp("map_library_dir")):
            kw["library_dir"] = os.path.expanduser(str(gp("map_library_dir")))
        return RobotMapSync(
            self.robot_id, self._mqtt_publish,
            upload_enabled=bool(gp("map_upload_enabled")),
            download_enabled=bool(gp("map_download_enabled")),
            chunks_per_tick=int(gp("map_chunks_per_tick")),
            log=lambda m: self.get_logger().info(f"[map_sync] {m}"),
            **kw,
        )

    def _mqtt_publish(self, topic: str, payload: str, qos: int, retain: bool) -> None:
        if self._mqtt_connected and self._client is not None:
            self._client.publish(topic, MC.seal_text(payload), qos=qos, retain=retain)      # 5.5.4: mọi bản tin lên ACS đều có checksum
            self._tx_count += 1

    def _current_map_id(self) -> str:
        return self._active_map_id or self.map_id

    def _setup_mqtt(self, ca_cert: str, client_cert: str, client_key: str, user: str, pwd: str) -> None:
        try:
            import paho.mqtt.client as mqtt
        except ImportError:
            self.get_logger().error("Thiếu paho-mqtt (pip install paho-mqtt)")
            return

        client = _make_mqtt_client(f"agv_{self.robot_id}", mqtt)
        if user:
            client.username_pw_set(user, pwd)
        if self.use_tls and os.path.exists(ca_cert):
            client.tls_set(
                ca_certs=ca_cert,
                certfile=client_cert or None,
                keyfile=client_key or None,
                tls_version=ssl.PROTOCOL_TLS_CLIENT,
            )
            client.tls_insecure_set(False)

        lwt_payload = json.dumps({
            "schema_version": "1.0",
            "robot_id": self.robot_id,
            "timestamp": _iso_now(),
            "connection_state": "OFFLINE",
            "config_hash": self._config_hash,
        })
        client.will_set(self.topic_conn, payload=lwt_payload, qos=1, retain=True)
        client.on_connect = self._on_mqtt_connect
        client.on_disconnect = self._on_mqtt_disconnect
        client.on_message = self._on_mqtt_message
        client.reconnect_delay_set(min_delay=1, max_delay=15)
        self._client = client
        try:
            client.connect_async(self.broker_host, self.broker_port, keepalive=15)
            client.loop_start()
            self.get_logger().info(f"MQTT connecting to {self.broker_host}:{self.broker_port} (TLS={self.use_tls})")
        except Exception as exc:
            self._err_count += 1
            self.get_logger().warning(f"MQTT connect error: {exc}")

    def _on_mqtt_connect(self, client, userdata, flags, reason_code, properties=None):
        ok = (reason_code == 0) or (getattr(reason_code, "is_failure", True) is False)
        self._mqtt_connected = ok
        if ok:
            subs = [(self.topic_order, 1), (self.topic_actions, 1), (self.topic_teleop, 0), (self.topic_acs_hb, 0)]
            if self._map_sync is not None:
                subs += self._map_sync.subscriptions()
            if self._routes is not None:
                subs += self._routes.subscriptions()
            client.subscribe(subs)
            self._acs_link.on_broker(True, time.monotonic())
            self._publish_connection(force=True)
            self._publish_history()                      # đối soát: báo ACS các order đã xong/dở trong lúc mất liên lạc
            if self._map_sync is not None:
                self._map_sync.on_connect()              # catalog + status (retained)
            if self._routes is not None:
                self._routes.on_connect()                # gửi lại đề xuất còn trong outbox
            if self._factsheet:
                self._mqtt_publish(self.topic_factsheet, self._factsheet, 1, True)   # 4.26
            self.get_logger().info(f"MQTT connected & subscribed ({self.robot_id})")
        else:
            self._err_count += 1
            self.get_logger().warning(f"MQTT connect failed: {reason_code}")

    def _on_mqtt_disconnect(self, client, userdata, *args):
        self._mqtt_connected = False
        self._acs_link.on_broker(False, time.monotonic())
        if self._map_sync is not None:
            self._map_sync.on_disconnect()
        if self._routes is not None:
            self._routes.on_disconnect()
        self._stop_teleop_if_active()
        self.get_logger().warning(f"MQTT disconnected ({args})")

    def _on_mqtt_message(self, client, userdata, msg):
        self._last_rx = time.monotonic()
        self._rx_count += 1
        if msg.topic == self.topic_acs_hb:
            self._acs_link.on_heartbeat(self._last_rx)
            return
        text = msg.payload.decode("utf-8", errors="ignore")
        if msg.topic not in (self.topic_order, self.topic_actions) and MC.broken(text):      # hai loại kia tự báo lại ACS (bên dưới)
            self._err_count += 1
            self.get_logger().warning(f"Bỏ bản tin hỏng checksum: {msg.topic}")
            return
        if self._map_sync is not None and self._map_sync.handle(msg.topic, text):
            return
        if self._routes is not None and self._routes.handle(msg.topic, text):
            return
        if msg.topic == self.topic_order:
            self._on_order_text(text)
        elif msg.topic == self.topic_actions:
            self._on_action_text(text)
        elif msg.topic == self.topic_teleop:
            self._handle_teleop_mqtt(text)

    def _handle_teleop_mqtt(self, text: str) -> None:
        if self._mode not in ("MANUAL", "MAINTENANCE"):
            self._stop_teleop_if_active()
            return
        try:
            d = json.loads(text)
            vx = float(d.get("vx", 0.0))
            wz = float(d.get("wz", 0.0))
            seq = int(d.get("seq", 0))
            session = str(d.get("session", ""))
        except (ValueError, TypeError):
            return
        if not (math.isfinite(vx) and math.isfinite(wz)):
            return
        if session != self._teleop_last_session or seq == 0:
            self._teleop_last_session = session
            self._teleop_last_seq = -1
        if seq <= self._teleop_last_seq:
            return
        self._teleop_last_seq = seq
        self._teleop_last_rx = time.monotonic()
        self._teleop_active = True

        cmd = Twist()
        cmd.linear.x = max(-self.max_teleop_lin, min(self.max_teleop_lin, vx))
        cmd.angular.z = max(-self.max_teleop_ang, min(self.max_teleop_ang, wz))
        self.teleop_pub.publish(cmd)

    def _stop_teleop_if_active(self) -> None:
        if self._teleop_active:
            self._teleop_active = False
            self.teleop_pub.publish(Twist())

    def _teleop_watchdog(self) -> None:
        if not self._teleop_active:
            return
        if self._mode not in ("MANUAL", "MAINTENANCE") or (time.monotonic() - self._teleop_last_rx) > self.teleop_timeout_s:
            self._stop_teleop_if_active()

    # --- ROS callbacks ---
    def _on_mode(self, m: ModeState) -> None:
        self._mode = MODE_STR.get(int(m.mode), "MANUAL")
        self._authority = AUTH_STR.get(int(m.dispatch_authority), "LOCAL_HMI")
        if self._mode not in ("MANUAL", "MAINTENANCE"):
            self._stop_teleop_if_active()
        self._publish_connection(force=False)

    def _on_cfg(self, m: ConfigInfo) -> None:
        self._config_hash = m.config_hash

    def _on_errors(self, m: ActiveErrors) -> None:
        self._errors = [
            {
                "code": e.code,
                "error_class": ERR_CLASS_STR.get(int(e.error_class), "warning"),
                "state": "waiting_ack" if e.state == ErrorEvent.STATE_WAITING_ACK else "raised",
                "detail": e.detail,
            }
            for e in m.errors
        ]

    def _on_mission(self, m: MissionState) -> None:
        self._mission = {
            "order_id": m.order_id,
            "state": MISSION_STR.get(int(m.state), "IDLE"),
            "current_station": m.current_station,
            "step_index": int(m.current_step_index),
            "progress_pct": round(float(m.progress_pct), 1),
        }
        det = str(getattr(m, "detail", "") or "")
        if int(m.state) == 7 and det.startswith(("local_takeover", "cancelled by hmi")):
            self._mission["ended_by"] = "local"                  # 5.5.6: ACS biết là người ở xe lấy lại xe, không phải việc hỏng
        self._holding = {"own": str(getattr(m, "source", "")) == "ACS", "paused_by_hmi": int(m.state) == 2 and det.startswith(("paused by hmi", "paused: manual"))}

    def _on_pose(self, m: PoseWithCovarianceStamped) -> None:
        p = m.pose.pose
        self._pose = {
            "map_id": self._current_map_id(),
            "x": round(float(p.position.x), 3),
            "y": round(float(p.position.y), 3),
            "yaw": round(_yaw(p.orientation), 4),
            "localized": True,
        }

    def _on_odom(self, m: Odometry) -> None:
        self._vel = {
            "vx": round(float(m.twist.twist.linear.x), 3),
            "wz": round(float(m.twist.twist.angular.z), 3),
        }

    def _on_battery(self, m: BatteryState) -> None:
        pct = None if math.isnan(m.percentage) else round(float(m.percentage) * 100.0, 1)
        vol = None if math.isnan(m.voltage) else round(float(m.voltage), 2)
        cur = None if math.isnan(m.current) else round(float(m.current), 2)
        self._battery = {
            "percentage": pct,
            "voltage_v": vol,
            "current_a": cur,
            "charging": m.power_supply_status == BatteryState.POWER_SUPPLY_STATUS_CHARGING,
        }

    def _on_plc_io(self, m: PlcIoState) -> None:
        self._estop_hw = bool(m.estop_hw)
        self._carrying = bool(m.cargo_present)
        self._plc_io = {
            "online": bool(m.online),
            "estop_hw": bool(m.estop_hw),
            "bumper_left": bool(m.bumper_left),
            "bumper_right": bool(m.bumper_right),
            "cargo_present": bool(m.cargo_present),
            "sensor_mask": int(m.sensor_mask),
            "tower_light_mask": int(m.tower_light_mask),
        }

    def _on_pio(self, m: PioState) -> None:
        self._pio = {
            "valid": bool(m.valid), "es_ok": bool(m.es_ok), "ho_avbl": bool(m.ho_avbl),
            "l_req": bool(m.l_req), "u_req": bool(m.u_req), "ready": bool(m.ready),
            "tr_req": bool(m.tr_req), "busy": bool(m.busy), "compt": bool(m.compt),
            "state": self._transfer_state,
        }

    def _on_history(self, m: String) -> None:
        if m.data != self._history_json:
            self._history_json = m.data
            self._publish_history()

    def _on_autonomy(self, m: String) -> None:
        try:
            d = json.loads(m.data)
            self._autonomy = d if isinstance(d, dict) else {}
        except ValueError:
            pass

    def _on_map_context(self, m: String) -> None:
        """4.18: map thật đang chạy do HMI phát khi bắt đầu route; dùng cho state.pose.map_id."""
        try:
            d = json.loads(m.data)
            rid = str(d.get("robot_id", "") or "").strip().upper()
            if self._fleet_robot_id and rid and rid != self._fleet_robot_id:
                return
            mid = str(d.get("map_id", "") or "").strip().upper()
        except (ValueError, AttributeError):
            return
        if not mid or len(mid) > 64:
            return
        if self._active_map_id and mid != self._active_map_id:
            self._pose["localized"] = False              # 5.5.4: đổi bản đồ, toạ độ cũ thuộc bản đồ trước
        self._active_map_id = mid
        self._pose["map_id"] = mid
        if self._map_sync is not None:
            self._map_sync.set_active_map(mid)

    def _publish_history(self) -> None:
        if self._mqtt_connected and self._client is not None and self._history_json:
            self._client.publish(self.topic_history, MC.seal_text(self._history_json), qos=1, retain=False)
            self._tx_count += 1

    # ── 4.26: model xe + sự cố người vận hành ─────────────────────────
    def _on_robot_model(self, m: String) -> None:
        try:
            d = json.loads(m.data)
        except ValueError:
            self.get_logger().warning("Bỏ qua /agv/robot_model không phải JSON")
            return
        if not isinstance(d, dict):
            return
        d.update(robot_id=self.robot_id, ts=_iso_now())
        self._factsheet = json.dumps(d, ensure_ascii=False, separators=(",", ":"))
        self._mqtt_publish(self.topic_factsheet, self._factsheet, 1, True)

    def _on_hmi_incident(self, m: String) -> None:
        try:
            d = json.loads(m.data)
        except ValueError:
            return
        if not isinstance(d, dict) or not d.get("reason"):
            return
        mis = getattr(self, "_mission", None) or {}
        d.setdefault("order_id", mis.get("order_id", ""))
        d.setdefault("station", mis.get("current_station", ""))
        d.update(robot_id=self.robot_id, ts=_iso_now())
        self._mqtt_publish(self.topic_incident, json.dumps(d, ensure_ascii=False, separators=(",", ":")), 1, False)

    def _on_transfer_status(self, m: String) -> None:
        try:
            self._transfer_state = str(json.loads(m.data).get("state", "IDLE"))
            self._pio["state"] = self._transfer_state
        except ValueError:
            pass

    def _publish_connection(self, force: bool = False) -> None:
        if not self._mqtt_connected or self._client is None:
            return
        conn_state = "ONLINE" if self._authority == "ACS_AUTO" else "LOCAL_ONLY"
        if not force and conn_state == self._last_conn_state:
            return
        self._last_conn_state = conn_state
        payload = json.dumps({
            "schema_version": "1.0",
            "robot_id": self.robot_id,
            "timestamp": _iso_now(),
            "connection_state": conn_state,
            "config_hash": self._config_hash,
        })
        self._client.publish(self.topic_conn, MC.seal_text(payload), qos=1, retain=True)
        self._tx_count += 1

    def _publish_state(self) -> None:
        if not self._mqtt_connected or self._client is None:
            return
        payload = {
            "schema_version": "1.0",
            "robot_id": self.robot_id,
            "model": "Thái Bình Dương AMRA",
            "timestamp": _iso_now(),
            "config_hash": self._config_hash,
            "mode": self._mode,
            "dispatch_authority": self._authority,
            "estop_hw": self._estop_hw,
            "estop_soft": self._mode == "ESTOP" and not self._estop_hw,
            "carrying_load": self._carrying,
            "pose": self._pose_with_floor(),
            "velocity": self._vel,
            "battery": self._battery,
            "mission": self._mission,
            "plc_io": self._plc_io,
            "pio": self._pio,
            "active_errors": self._errors,
            "autonomy": self._autonomy,          # failover/tự chủ: ACS thấy robot đang chạy chương trình cục bộ
            "cmd_ack": 1,                         # 5.5.4: xe báo lại từng lệnh (ACS được phép gửi lại khi chưa thấy trả lời)
            "graph_version": self._routes.graph_version if self._routes is not None else 0,   # 4.19
        }
        self._client.publish(self.topic_state, json.dumps(MC.seal(payload)), qos=0, retain=False)
        self._tx_count += 1

    def _pose_with_floor(self) -> dict:
        pose = dict(self._pose)
        pose["map_id"] = self._current_map_id()
        if self._map_sync is not None:
            fl = self._map_sync.floor_of(pose["map_id"])
            if fl.get("floor_id"):
                pose["floor_id"] = fl["floor_id"]
                pose["floor_level"] = fl.get("floor_level")
        return pose

    def _publish_health(self) -> None:
        stamp = self.get_clock().now().to_msg()
        acs = self._acs_link.status(time.monotonic())
        acs_ok = acs["state"] == "online"
        self.acs_link_pub.publish(String(data=json.dumps(acs)))
        link = CommLink()
        link.name = "mqtt"
        link.protocol = "mqtt"
        link.state = CommLink.STATE_CONNECTED if acs_ok else CommLink.STATE_DISCONNECTED
        link.last_rx_age_s = -1.0 if self._last_rx is None else float(time.monotonic() - self._last_rx)
        link.rx_count = self._rx_count
        link.tx_count = self._tx_count
        link.error_count = self._err_count
        link.latency_ms = -1.0
        link.last_error_code = "" if acs_ok else "E015"
        link.detail = (f"{self.broker_host}:{self.broker_port} ({self._last_conn_state or 'INIT'}) "
                       f"acs={acs['state']}/{acs['reason']}")
        self.link_pub.publish(link)

        hb = Heartbeat()
        hb.header.stamp = stamp
        hb.node = "agv_comm_mqtt"
        hb.state = Heartbeat.STATE_OK if acs_ok else Heartbeat.STATE_DEGRADED
        hb.detail = "connected" if acs_ok else f"acs_{acs['reason']}"
        self.hb_pub.publish(hb)

    def destroy_node(self):
        self._stop_teleop_if_active()
        if self._client is not None:
            try:
                if self._mqtt_connected:                       # 5.5.3: ngắt êm thì broker không gửi lời báo mất, phải tự báo OFFLINE
                    self._client.publish(self.topic_conn, json.dumps({
                        "schema_version": "1.0", "robot_id": self.robot_id, "timestamp": _iso_now(),
                        "connection_state": "OFFLINE", "config_hash": self._config_hash}), qos=1, retain=True).wait_for_publish(1.0)
                self._client.disconnect()
                self._client.loop_stop()
            except Exception:
                pass
        return super().destroy_node()


def main(args=None) -> None:
    rclpy.init(args=args)
    node = MqttBridgeNode()
    if os.environ.get("AGV_ACS_CHILD"):                        # 5.5.3: HMI mở; HMI đóng hoặc chết thì tự thoát
        parent = os.getppid()

        def watch():
            if os.getppid() != parent:
                raise SystemExit(0)
        node.create_timer(1.0, watch)
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, SystemExit):
        pass
    except Exception as e:                                     # Ctrl-C của ros2 launch, hoặc HMI đóng: không in lỗi
        if type(e).__name__ != "ExternalShutdownException":
            raise
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == "__main__":
    main()