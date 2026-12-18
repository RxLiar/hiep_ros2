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

        # ROS Publishers
        self.order_pub = self.create_publisher(String, "/agv/acs/order_raw", 10)
        self.action_pub = self.create_publisher(String, "/agv/acs/instant_action_raw", 10)
        self.teleop_pub = self.create_publisher(Twist, str(gp("teleop_topic")), 10)
        self.link_pub = self.create_publisher(CommLink, "/agv/comm/link", 10)
        self.hb_pub = self.create_publisher(Heartbeat, "/agv/heartbeat/agv_comm_mqtt", 10)

        # Caches trạng thái ROS -> MQTT
        self._mode = "MANUAL"
        self._authority = "LOCAL_HMI"
        self._config_hash = ""
        self._pose = {"map_id": self.map_id, "x": 0.0, "y": 0.0, "yaw": 0.0}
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
        self.create_subscription(Odometry, "/odometry/filtered", self._on_odom, 10)
        self.create_subscription(BatteryState, "/agv/battery", self._on_battery, 10)
        self.create_subscription(PlcIoState, "/agv/plc/io_state", self._on_plc_io, 10)
        self.create_subscription(PioState, "/agv/pio/state", self._on_pio, 10)
        self.create_subscription(String, "/agv/transfer/status", self._on_transfer_status, 10)

        self._mqtt_connected = False
        self._last_rx: float | None = None
        self._rx_count = 0
        self._tx_count = 0
        self._err_count = 0
        self._last_conn_state = ""
        self._client = None

        self._setup_mqtt(
            os.path.expanduser(str(gp("ca_cert"))),
            os.path.expanduser(str(gp("client_cert"))) if str(gp("client_cert")) else "",
            os.path.expanduser(str(gp("client_key"))) if str(gp("client_key")) else "",
            str(gp("username")),
            str(gp("password")),
        )
        self.create_timer(1.0 / max(1.0, float(gp("state_rate_hz"))), self._publish_state)
        self.create_timer(0.05, self._teleop_watchdog)
        self.create_timer(1.0, self._publish_health)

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
            client.subscribe([(self.topic_order, 1), (self.topic_actions, 1), (self.topic_teleop, 0)])
            self._publish_connection(force=True)
            self.get_logger().info(f"MQTT connected & subscribed ({self.robot_id})")
        else:
            self._err_count += 1
            self.get_logger().warning(f"MQTT connect failed: {reason_code}")

    def _on_mqtt_disconnect(self, client, userdata, *args):
        self._mqtt_connected = False
        self._stop_teleop_if_active()
        self.get_logger().warning(f"MQTT disconnected ({args})")

    def _on_mqtt_message(self, client, userdata, msg):
        self._last_rx = time.monotonic()
        self._rx_count += 1
        text = msg.payload.decode("utf-8", errors="ignore")
        if msg.topic == self.topic_order:
            self.order_pub.publish(String(data=text))
        elif msg.topic == self.topic_actions:
            self.action_pub.publish(String(data=text))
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

    def _on_pose(self, m: PoseWithCovarianceStamped) -> None:
        p = m.pose.pose
        self._pose = {
            "map_id": self.map_id,
            "x": round(float(p.position.x), 3),
            "y": round(float(p.position.y), 3),
            "yaw": round(_yaw(p.orientation), 4),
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
        self._client.publish(self.topic_conn, payload, qos=1, retain=True)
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
            "pose": self._pose,
            "velocity": self._vel,
            "battery": self._battery,
            "mission": self._mission,
            "plc_io": self._plc_io,
            "pio": self._pio,
            "active_errors": self._errors,
        }
        self._client.publish(self.topic_state, json.dumps(payload), qos=0, retain=False)
        self._tx_count += 1

    def _publish_health(self) -> None:
        stamp = self.get_clock().now().to_msg()
        link = CommLink()
        link.name = "mqtt"
        link.protocol = "mqtt"
        link.state = CommLink.STATE_CONNECTED if self._mqtt_connected else CommLink.STATE_DISCONNECTED
        link.last_rx_age_s = -1.0 if self._last_rx is None else float(time.monotonic() - self._last_rx)
        link.rx_count = self._rx_count
        link.tx_count = self._tx_count
        link.error_count = self._err_count
        link.latency_ms = -1.0
        link.last_error_code = "" if self._mqtt_connected else "E015"
        link.detail = f"{self.broker_host}:{self.broker_port} ({self._last_conn_state or 'INIT'})"
        self.link_pub.publish(link)

        hb = Heartbeat()
        hb.header.stamp = stamp
        hb.node = "agv_comm_mqtt"
        hb.state = Heartbeat.STATE_OK if self._mqtt_connected else Heartbeat.STATE_DEGRADED
        hb.detail = "connected" if self._mqtt_connected else "disconnected"
        self.hb_pub.publish(hb)

    def destroy_node(self):
        self._stop_teleop_if_active()
        if self._client is not None:
            try:
                self._client.loop_stop()
                self._client.disconnect()
            except Exception:
                pass
        return super().destroy_node()


def main(args=None) -> None:
    rclpy.init(args=args)
    node = MqttBridgeNode()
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