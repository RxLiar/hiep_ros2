"""Fleet Agent: collect one AGV's local ROS topics and publish compact state.

The active map is updated dynamically from ``/fleet/map_context``. Therefore
``map_id`` and ``map_version`` no longer need to be fixed in the launch command.

Monitors PLC & safety interlocks (emergency_stop, stop_button, bumper_states,
plc_connection_status, conveyor_cargo, safety_state) and reports them into
``RobotState`` and ``/fleet/events`` so the Fleet Server never dispatches
tasks to an interlocked or PLC-offline robot.
"""
from __future__ import annotations

import json
import math
import os
import time
from pathlib import Path

import rclpy
from action_msgs.msg import GoalStatusArray
from geometry_msgs.msg import PoseWithCovarianceStamped
from nav_msgs.msg import Odometry
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, HistoryPolicy, QoSProfile, ReliabilityPolicy
from std_msgs.msg import Bool, Int32, String

try:
    from sensor_msgs.msg import BatteryState
except ImportError:                       # thiếu sensor_msgs thì chỉ mất phần mức pin
    BatteryState = None

from .map_share import FLEET_MAP_ROOT, LIBRARY_DIR, MapSyncClient, make_request
from .protocol import (
    TOPIC_MAP_CATALOG,
    TOPIC_MAP_CHUNK,
    TOPIC_MAP_REQUEST,
    RobotState,
    make_event,
    sanitize_route_path,
    validate_map_id,
    validate_robot_id,
)


def _yaw_from_quaternion(q) -> float:
    return math.atan2(
        2.0 * (q.w * q.z + q.x * q.y),
        1.0 - 2.0 * (q.y * q.y + q.z * q.z),
    )


def _goal_status_text(msg: GoalStatusArray) -> str:
    if not msg.status_list:
        return "idle"
    status = int(msg.status_list[-1].status)
    return {
        0: "unknown",
        1: "accepted",
        2: "executing",
        3: "canceling",
        4: "succeeded",
        5: "canceled",
        6: "aborted",
    }.get(status, "unknown")


class FleetAgent(Node):
    def __init__(self) -> None:
        super().__init__("fleet_agent")

        self.declare_parameter("robot_id", "AGV001")
        self.declare_parameter("robot_name", "Busan AGV 01")
        self.declare_parameter("map_id", "")
        self.declare_parameter("map_version", 0)
        self.declare_parameter("source_namespace", "")
        self.declare_parameter("publish_hz", 5.0)
        self.declare_parameter("assume_online", True)
        self.declare_parameter("persist_map_context", True)
        self.declare_parameter("map_sync_enabled", True)
        self.declare_parameter("map_root", "")
        self.declare_parameter("map_library_dir", "")
        # PLC interlock monitoring.
        self.declare_parameter("require_plc_online", False)
        self.declare_parameter("plc_timeout_sec", 3.0)

        self.robot_id = validate_robot_id(self.get_parameter("robot_id").value)
        self.robot_name = str(self.get_parameter("robot_name").value or self.robot_id)
        initial_map_id = validate_map_id(
            self.get_parameter("map_id").value, allow_empty=True
        )
        initial_map_version = int(self.get_parameter("map_version").value or 0)
        if initial_map_id:
            initial_map_version = max(1, initial_map_version)
        else:
            initial_map_version = 0
        self.source_namespace = str(
            self.get_parameter("source_namespace").value or ""
        ).strip("/")
        self.assume_online = bool(self.get_parameter("assume_online").value)
        self.persist_map_context = bool(
            self.get_parameter("persist_map_context").value
        )
        self.require_plc_online = bool(self.get_parameter("require_plc_online").value)
        self.plc_timeout_sec = max(0.5, float(self.get_parameter("plc_timeout_sec").value))

        self._context_path = (
            Path.home()
            / ".agv_hmi"
            / "fleet_agent"
            / f"{self.robot_id}_map_context.json"
        )

        self.state = RobotState(
            robot_id=self.robot_id,
            robot_name=self.robot_name,
            map_id=initial_map_id,
            map_version=initial_map_version,
            connection="online" if self.assume_online else "offline",
        )
        self._sequence = 0

        # Separate base error from PLC/safety interlock state so recovery restores cleanly.
        self._base_error_level = "ok"
        self._base_error_message = ""
        self._estop_active = False
        self._stop_button_active = False
        self._bumper_state = {"left": False, "right": False}
        self._belt_cargo: dict[int, bool] = {}
        self._plc_seen = False
        self._plc_online = False
        self._plc_last_monotonic: float | None = None
        self._plc_reported_offline = False
        self._safety_interlock: str = ""

        if not initial_map_id:
            self._load_persisted_context()

        state_qos = QoSProfile(
            reliability=ReliabilityPolicy.BEST_EFFORT,
            durability=DurabilityPolicy.VOLATILE,
            history=HistoryPolicy.KEEP_LAST,
            depth=10,
        )
        context_qos = QoSProfile(
            reliability=ReliabilityPolicy.RELIABLE,
            durability=DurabilityPolicy.TRANSIENT_LOCAL,
            history=HistoryPolicy.KEEP_LAST,
            depth=20,
        )
        self._state_pub = self.create_publisher(String, "/fleet/robot_state", state_qos)
        self._event_pub = self.create_publisher(String, "/fleet/events", 20)
        self._map_context_sub = self.create_subscription(
            String,
            "/fleet/map_context",
            self._map_context_cb,
            context_qos,
        )

        self._sync: MapSyncClient | None = None
        if bool(self.get_parameter("map_sync_enabled").value):
            self._setup_map_sync()

        self.create_subscription(
            PoseWithCovarianceStamped,
            self._topic("amcl_pose"),
            self._pose_cb,
            10,
        )
        self.create_subscription(
            Odometry,
            self._topic("odometry/filtered"),
            self._odom_cb,
            10,
        )
        self.create_subscription(Int32, self._topic("battery_status"), self._battery_cb, 10)
        # 4.30: nguồn thật của mức pin và E-stop trên robot (hai topic cũ không node nào phát)
        if BatteryState is not None:
            self.create_subscription(BatteryState, self._topic("agv/battery"), self._battery_state_cb, 10)
        self.create_subscription(Bool, self._topic("agv/estop_hw"), self._estop_cb, 10)
        self.create_subscription(String, self._topic("connection_status"), self._connection_cb, 10)
        self.create_subscription(String, self._topic("robot_status"), self._robot_status_cb, 10)
        self.create_subscription(Bool, self._topic("agv_status"), self._moving_cb, 10)
        self.create_subscription(
            GoalStatusArray,
            self._topic("navigate_to_pose/_action/status"),
            self._nav_status_cb,
            10,
        )

        # PLC & safety interlock subscriptions.
        self.create_subscription(Bool, self._topic("emergency_stop"), self._estop_cb, 10)
        self.create_subscription(Bool, self._topic("stop_button"), self._stop_button_cb, 10)
        self.create_subscription(String, self._topic("bumper_states"), self._bumper_cb, 10)
        self.create_subscription(String, self._topic("plc_connection_status"), self._plc_connection_cb, 10)
        self.create_subscription(String, self._topic("conveyor_cargo"), self._conveyor_cargo_cb, 10)
        self.create_subscription(String, self._topic("safety_state"), self._safety_state_cb, 10)

        hz = max(0.5, min(20.0, float(self.get_parameter("publish_hz").value)))
        self.create_timer(1.0 / hz, self._publish_state)
        map_label = (
            f"{self.state.map_id} v{self.state.map_version}"
            if self.state.map_id
            else "waiting for route map context"
        )
        self.get_logger().info(
            f"Fleet Agent started: robot={self.robot_id}, map={map_label}, "
            f"source_namespace=/{self.source_namespace or '(root)'}"
        )

    def _emit_event(self, event_type: str, message: str, **extra) -> None:
        event = String()
        event.data = make_event(event_type, self.robot_id, message, **extra)
        self._event_pub.publish(event)

    # -- shared maps ---------------------------------------------------------------------------
    def _setup_map_sync(self) -> None:
        root = str(self.get_parameter("map_root").value or "").strip() or str(FLEET_MAP_ROOT)
        reliable = lambda durability, depth: QoSProfile(  # noqa: E731
            reliability=ReliabilityPolicy.RELIABLE,
            durability=durability,
            history=HistoryPolicy.KEEP_LAST,
            depth=depth,
        )
        self._map_request_pub = self.create_publisher(
            String, TOPIC_MAP_REQUEST, reliable(DurabilityPolicy.VOLATILE, 20)
        )
        library = str(self.get_parameter("map_library_dir").value or "").strip()
        library_dir = None if library.lower() == "none" else (library or str(LIBRARY_DIR))
        self._sync = MapSyncClient(
            root,
            library_dir=library_dir,
            send_request=self._send_map_request,
            log=lambda text: self.get_logger().info(text),
            on_event=self._map_sync_event,
        )
        self.create_subscription(
            String, TOPIC_MAP_CATALOG, self._map_catalog_cb, reliable(DurabilityPolicy.TRANSIENT_LOCAL, 1)
        )
        self.create_subscription(
            String, TOPIC_MAP_CHUNK, self._map_chunk_cb, reliable(DurabilityPolicy.VOLATILE, 100)
        )
        self.create_timer(1.0, self._map_sync_tick)
        self.get_logger().info(
            f"Map sync on: shared maps are installed into {root}"
            + (f" and copied to the map library {library_dir}" if library_dir else "")
        )

    def _send_map_request(self, map_id: str, sha256: str) -> None:
        msg = String()
        msg.data = make_request(self.robot_id, map_id, sha256)
        self._map_request_pub.publish(msg)

    def _map_sync_event(self, event_type: str, message: str, map_id: str) -> None:
        self._emit_event(event_type, message, map_id=map_id)

    def _map_catalog_cb(self, msg: String) -> None:
        try:
            self._sync.on_catalog(msg.data)
        except Exception as exc:
            self.get_logger().warn(f"Map catalog handling failed: {exc}")

    def _map_chunk_cb(self, msg: String) -> None:
        try:
            self._sync.on_chunk(msg.data)
        except Exception as exc:
            self.get_logger().warn(f"Map chunk handling failed: {exc}")

    def _map_sync_tick(self) -> None:
        try:
            self._sync.tick()
        except Exception as exc:
            self.get_logger().warn(f"Map sync tick failed: {exc}")

    def _topic(self, suffix: str) -> str:
        suffix = suffix.strip("/")
        return f"/{self.source_namespace}/{suffix}" if self.source_namespace else f"/{suffix}"

    def _load_persisted_context(self) -> None:
        if not self.persist_map_context or not self._context_path.is_file():
            return
        try:
            data = json.loads(self._context_path.read_text(encoding="utf-8"))
            if not isinstance(data, dict):
                return
            map_id = validate_map_id(data.get("map_id", ""), allow_empty=True)
            if not map_id:
                return
            self.state.map_id = map_id
            self.state.map_version = max(1, int(data.get("map_version", 1)))
            self.state.map_checksum = str(data.get("map_checksum", ""))
            self.state.map_path = str(data.get("map_path", ""))
            self.state.route_id = str(data.get("route_id", ""))
            self.state.route_name = str(data.get("route_name", ""))
        except Exception as exc:
            self.get_logger().warn(f"Cannot load persisted map context: {exc}")

    def _persist_context(self, data: dict) -> None:
        if not self.persist_map_context:
            return
        try:
            self._context_path.parent.mkdir(parents=True, exist_ok=True)
            tmp = self._context_path.with_suffix(".tmp")
            tmp.write_text(
                json.dumps(data, ensure_ascii=False, indent=2),
                encoding="utf-8",
            )
            os.replace(tmp, self._context_path)
        except Exception as exc:
            self.get_logger().warn(f"Cannot persist map context: {exc}")

    def _map_context_cb(self, msg: String) -> None:
        try:
            data = json.loads(str(msg.data or "{}"))
            if not isinstance(data, dict):
                raise ValueError("map context must be a JSON object")

            target_robot_id = str(
                data.get("robot_id", data.get("target_robot_id", ""))
            ).strip().upper()
            if target_robot_id and target_robot_id != self.robot_id:
                return

            map_id = validate_map_id(data.get("map_id", ""))
            map_version = max(1, int(data.get("map_version", 1)))
            old_map = (self.state.map_id, self.state.map_version)
            old_route = self.state.route_id

            self.state.map_id = map_id
            self.state.map_version = map_version
            self.state.map_checksum = str(data.get("map_checksum", "")).strip().lower()
            self.state.map_path = str(data.get("map_path", "")).strip()
            self.state.route_id = str(data.get("route_id", "")).strip()
            self.state.route_name = str(data.get("route_name", "")).strip()
            self.state.mission_id = str(data.get("mission_id", "")).strip()
            self.state.waypoint_current = max(
                0, int(data.get("waypoint_current", 0) or 0)
            )
            self.state.waypoint_total = max(
                0, int(data.get("waypoint_total", 0) or 0)
            )
            # 4.16: HMI gửi kèm đường đi gọn; thiếu khoá (HMI cũ) thì giữ nguyên, đổi route khác thì thay
            if "route_path" in data:
                self.state.route_path = sanitize_route_path(data.get("route_path"))
            elif old_route != self.state.route_id:
                self.state.route_path = []

            persisted = {
                "robot_id": self.robot_id,
                "map_id": self.state.map_id,
                "map_version": self.state.map_version,
                "map_checksum": self.state.map_checksum,
                "map_path": self.state.map_path,
                "route_id": self.state.route_id,
                "route_name": self.state.route_name,
                "updated_at": time.time(),
            }
            self._persist_context(persisted)

            if old_map != (map_id, map_version):
                self.get_logger().info(
                    f"Map context updated: {map_id} v{map_version}, "
                    f"route={self.state.route_name or self.state.route_id or '-'}"
                )
                self._emit_event(
                    "map_context_updated",
                    f"Map changed to {map_id} v{map_version}",
                    map_id=map_id,
                    map_version=map_version,
                    route_id=self.state.route_id,
                )
        except Exception as exc:
            self.get_logger().warn(f"Invalid /fleet/map_context payload: {exc}")

    def _pose_cb(self, msg: PoseWithCovarianceStamped) -> None:
        pose = msg.pose.pose
        self.state.x = float(pose.position.x)
        self.state.y = float(pose.position.y)
        self.state.yaw = float(_yaw_from_quaternion(pose.orientation))

    def _odom_cb(self, msg: Odometry) -> None:
        self.state.linear_velocity = float(msg.twist.twist.linear.x)
        self.state.angular_velocity = float(msg.twist.twist.angular.z)
        self.state.moving = (
            abs(self.state.linear_velocity) > 0.01
            or abs(self.state.angular_velocity) > 0.01
        )

    def _battery_cb(self, msg: Int32) -> None:
        self.state.battery_percent = max(0, min(100, int(msg.data)))

    def _battery_state_cb(self, msg) -> None:
        pct = float(msg.percentage)
        self._battery_t = time.monotonic()
        self.state.battery_percent = -1 if math.isnan(pct) or pct < 0 else min(100, round(pct * 100))

    def _connection_cb(self, msg: String) -> None:
        value = str(msg.data or "").strip().lower()
        self.state.connection = value if value in {"online", "idle", "offline"} else "offline"

    def _robot_status_cb(self, msg: String) -> None:
        text = str(msg.data or "").strip()
        if not text:
            self._base_error_level = "ok"
            self._base_error_message = ""
            self._sync_effective_error()
            return
        try:
            payload = json.loads(text)
            if isinstance(payload, dict):
                level = str(payload.get("level", payload.get("severity", "error"))).lower()
                message = str(payload.get("message", payload.get("msg", text)))
                self._base_error_level = "warn" if level in {"warn", "warning"} else (
                    "ok" if level in {"ok", "normal", "none"} else "error"
                )
                self._base_error_message = "" if self._base_error_level == "ok" else message
                self._sync_effective_error()
                return
        except Exception:
            pass
        upper = text.upper()
        if upper in {"OK", "NORMAL", "NONE", "CLEAR", "NO ERROR", "NO ERRORS"}:
            self._base_error_level = "ok"
            self._base_error_message = ""
        elif upper.startswith("WARN"):
            self._base_error_level = "warn"
            self._base_error_message = text
        else:
            self._base_error_level = "error"
            self._base_error_message = text
        self._sync_effective_error()

    def _moving_cb(self, msg: Bool) -> None:
        self.state.moving = bool(msg.data)

    def _nav_status_cb(self, msg: GoalStatusArray) -> None:
        self.state.nav_state = _goal_status_text(msg)

    # -- PLC & safety interlock callbacks ------------------------------------------------------
    def _estop_cb(self, msg: Bool) -> None:
        active = bool(msg.data)
        if active != self._estop_active:
            self._estop_active = active
            self.state.emergency_stop = active
            self._emit_event(
                "estop_active" if active else "estop_cleared",
                "Emergency stop active" if active else "Emergency stop cleared",
            )
        else:
            self.state.emergency_stop = active
        self._sync_effective_error()

    def _stop_button_cb(self, msg: Bool) -> None:
        active = bool(msg.data)
        if active != self._stop_button_active:
            self._stop_button_active = active
            self._emit_event(
                "stop_button_pressed" if active else "stop_button_cleared",
                "Physical STOP button active" if active else "Physical STOP button cleared",
            )
        self._sync_effective_error()

    def _bumper_cb(self, msg: String) -> None:
        try:
            payload = json.loads(str(msg.data or "{}"))
            side = str(payload.get("side", "")).strip().lower()
            triggered = bool(payload.get("triggered", False))
        except Exception:
            return
        if side not in ("left", "right"):
            return
        was_any = any(self._bumper_state.values())
        self._bumper_state[side] = triggered
        now_any = any(self._bumper_state.values())
        if now_any != was_any:
            sides = ",".join(s for s, v in self._bumper_state.items() if v)
            self._emit_event(
                "bumper_triggered" if now_any else "bumper_cleared",
                f"Bumper triggered ({sides})" if now_any else "Bumpers cleared",
                side=sides or side,
            )
        self._sync_effective_error()

    def _plc_connection_cb(self, msg: String) -> None:
        state = str(msg.data or "").strip().lower()
        online = (state == "online")
        self._plc_last_monotonic = time.monotonic()
        if online:
            self._plc_seen = True
        self._plc_online = online
        self._evaluate_plc_health()

    def _conveyor_cargo_cb(self, msg: String) -> None:
        try:
            payload = json.loads(str(msg.data or "{}"))
            belt_id = int(payload["belt_id"])
            has_cargo = bool(payload.get("has_cargo", False))
        except Exception:
            return
        if 1 <= belt_id <= 4:
            self._belt_cargo[belt_id] = has_cargo
            self.state.cargo_count = sum(1 for v in self._belt_cargo.values() if v)

    def _safety_state_cb(self, msg: String) -> None:
        try:
            payload = json.loads(str(msg.data or "{}"))
            reason = str(payload.get("interlock_reason") or "").strip().lower()
            if not reason and str(payload.get("state", "")).strip().lower() in {
                "estop", "stop_button", "bumper", "plc_offline"
            }:
                reason = str(payload.get("state", "")).strip().lower()
            self._safety_interlock = reason
        except Exception:
            return
        self._sync_effective_error()

    def _plc_is_faulted(self) -> bool:
        enforce = self.require_plc_online or self._plc_seen
        if not enforce:
            return False
        if not self._plc_online or self._plc_last_monotonic is None:
            return True
        return (time.monotonic() - self._plc_last_monotonic) > self.plc_timeout_sec

    def _evaluate_plc_health(self) -> None:
        faulted = self._plc_is_faulted()
        if faulted and not self._plc_reported_offline:
            self._plc_reported_offline = True
            self._emit_event("plc_offline", "Mega2560 PLC offline")
        elif not faulted and self._plc_reported_offline:
            self._plc_reported_offline = False
            self._emit_event("plc_online", "Mega2560 PLC online")
        self._sync_effective_error()

    def _sync_effective_error(self) -> None:
        """Merge local hardware interlocks with /robot_status into RobotState."""
        reasons: list[str] = []
        if self._estop_active:
            reasons.append("Emergency stop active")
        if self._stop_button_active:
            reasons.append("Physical STOP active")
        if any(self._bumper_state.values()):
            sides = "+".join(s for s, v in self._bumper_state.items() if v)
            reasons.append(f"Bumper triggered ({sides})")
        if self._plc_is_faulted():
            reasons.append("PLC offline")
        if self._safety_interlock and not reasons:
            reasons.append(f"Safety interlock ({self._safety_interlock})")

        if reasons:
            self.state.error_level = "error"
            self.state.error_message = "; ".join(reasons)
        else:
            self.state.error_level = self._base_error_level
            self.state.error_message = self._base_error_message

    def _publish_state(self) -> None:
        self._evaluate_plc_health()
        t = getattr(self, "_battery_t", None)
        if t is not None and time.monotonic() - t > 10.0:       # 4.30: mất dữ liệu pin thì không giữ số cũ
            self.state.battery_percent = -1
        self._sequence += 1
        self.state.sequence = self._sequence
        self.state.stamp = time.time()
        self.state.emergency_stop = self._estop_active
        if self.assume_online and self.state.connection == "offline":
            self.state.connection = "online"
        if self._sync is not None:
            try:
                sync = self._sync.status()
                self.state.map_sync_state = sync["state"]
                self.state.map_sync_percent = sync["percent"]
                self.state.shared_latest = sync["latest"]
                self.state.shared_maps = sync["installed"]
            except Exception as exc:
                self.get_logger().warn(f"Cannot read map sync status: {exc}")
        msg = String()
        msg.data = self.state.to_json()
        self._state_pub.publish(msg)


def main(args=None) -> None:
    rclpy.init(args=args)
    node = FleetAgent()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == "__main__":
    main()
