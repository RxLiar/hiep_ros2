"""ros_bridge.py - RobotBridge on top of ROS 2: the gateway sees the robot only through these topics and services.

    reads  : /agv/mode  /agv/errors/active  /agv/errors/event  /agv/comm/health  /agv/config_info  /agv/battery
             /safety_state  odometry  /amcl_pose  /map
    writes : /cmd_vel_teleop (Twist)  /safety_override (JSON, refreshed by the caller)
    calls  : /agv/mode/set  /agv/estop/soft  /agv/errors/acknowledge
Nothing here decides anything: the mode manager and the error manager do. If they are not running, the bridge says
so (mode UNKNOWN, connected = false) instead of pretending.
"""
from __future__ import annotations

import json
import math
import threading
import time
import zlib
from array import array
from collections import deque

from agv_gateway.bridge import MODE_NAME, RobotBridge, empty_snapshot
from agv_gateway.pngmap import occupancy_png

from builtin_interfaces.msg import Time  # noqa: F401
from geometry_msgs.msg import PoseWithCovarianceStamped, Twist
from nav_msgs.msg import OccupancyGrid, Odometry
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy
from sensor_msgs.msg import BatteryState
from std_msgs.msg import String
from agv_interfaces.msg import ActiveErrors, CommHealth, ConfigInfo, ErrorEvent, ModeState
from agv_interfaces.srv import AcknowledgeError, SetMode, SoftEstop

CLASS_NAME = {0: "warning", 1: "stop", 2: "safety"}
MODE_STALE_S = 3.0


def yaw_of(q) -> float:
    return math.atan2(2.0 * (q.w * q.z + q.x * q.y), 1.0 - 2.0 * (q.y * q.y + q.z * q.z))


class RosBridge(RobotBridge):
    def __init__(self, node, robot: str = "AGV", odom_topic: str = "/odometry/filtered", teleop_topic: str = "/cmd_vel_teleop",
                 pose_topic: str = "/amcl_pose", catalog=None, error_log=None, service_timeout_s: float = 2.0):
        self.node, self.robot = node, robot
        self.catalog, self.error_log, self.service_timeout_s = catalog, error_log, service_timeout_s
        self._lock = threading.Lock()
        self._state = empty_snapshot(robot)
        self._state["mode"].update(name="UNKNOWN", value=-1, requested="UNKNOWN", transition_allowed=False,
                                   reason="chưa nhận /agv/mode: mode_manager đã chạy chưa?")
        self._mode_at: float | None = None
        self._events: deque = deque(maxlen=500)
        self._event_id = 0
        self._map: tuple | None = None
        self._safety_at = 0.0

        latched = QoSProfile(depth=1, reliability=ReliabilityPolicy.RELIABLE, durability=DurabilityPolicy.TRANSIENT_LOCAL)
        be = QoSProfile(depth=5, reliability=ReliabilityPolicy.BEST_EFFORT)
        sub = node.create_subscription
        sub(ModeState, "/agv/mode", self._on_mode, latched)
        sub(ActiveErrors, "/agv/errors/active", self._on_active, latched)
        sub(ErrorEvent, "/agv/errors/event", self._on_event, QoSProfile(depth=50, reliability=ReliabilityPolicy.RELIABLE))
        sub(CommHealth, "/agv/comm/health", self._on_comm, latched)
        sub(ConfigInfo, "/agv/config_info", self._on_config, latched)
        sub(BatteryState, "/agv/battery", self._on_battery, 10)
        sub(String, "/safety_state", self._on_safety, be)
        sub(Odometry, odom_topic, self._on_odom, be)
        sub(PoseWithCovarianceStamped, pose_topic, self._on_pose, 10)
        sub(OccupancyGrid, "/map", self._on_map, latched)
        self._teleop_pub = node.create_publisher(Twist, teleop_topic, 10)
        self._override_pub = node.create_publisher(String, "/safety_override", 10)
        self._mode_cli = node.create_client(SetMode, "/agv/mode/set")
        self._estop_cli = node.create_client(SoftEstop, "/agv/estop/soft")
        self._ack_cli = node.create_client(AcknowledgeError, "/agv/errors/acknowledge")

    # -- callbacks (called by the ROS executor thread) --------------------------------------------
    def _on_mode(self, m) -> None:
        with self._lock:
            self._mode_at = time.monotonic()
            self._state["mode"] = {"name": MODE_NAME.get(int(m.mode), "UNKNOWN"), "value": int(m.mode),
                                   "requested": MODE_NAME.get(int(m.requested_mode), "UNKNOWN"),
                                   "transition_allowed": bool(m.transition_allowed), "reason": m.reason,
                                   "blocking": list(m.blocking_errors)}

    @staticmethod
    def _error_dict(e) -> dict:
        return {"code": e.code, "class": int(e.error_class), "class_name": CLASS_NAME.get(int(e.error_class), "?"),
                "state": int(e.state), "source": e.source, "detail": e.detail, "blocks": int(e.blocks),
                "occurrences": int(e.occurrences), "trace_id": e.trace_id}

    def _on_active(self, m) -> None:
        errors = [self._error_dict(e) for e in m.errors]
        with self._lock:
            self._state["errors"] = {"count": len(errors), "active": errors}

    def _on_event(self, e) -> None:
        d = self._error_dict(e)
        d["error_class"], d["ts"] = d.pop("class"), time.time()
        with self._lock:
            self._event_id += 1
            self._events.append({"id": self._event_id, **d})

    def _on_comm(self, m) -> None:
        links = [{"name": l.name, "protocol": l.protocol, "state": int(l.state), "last_rx_age_s": float(l.last_rx_age_s),
                  "rx_count": int(l.rx_count), "tx_count": int(l.tx_count), "error_count": int(l.error_count),
                  "latency_ms": float(l.latency_ms), "last_error_code": l.last_error_code, "detail": l.detail} for l in m.links]
        with self._lock:
            self._state["comm"] = links

    def _on_config(self, m) -> None:
        with self._lock:
            self._state["config"] = {"model": m.model, "robot": m.robot_name, "config_version": m.config_version,
                                     "config_hash": m.config_hash, "verified": bool(m.sources_verified)}
            self._state["robot"] = m.robot_name or self._state["robot"]

    def _on_battery(self, m) -> None:
        with self._lock:
            self._state["battery"] = {"percent": None if math.isnan(m.percentage) else round(m.percentage * 100.0, 1),
                                      "voltage": None if math.isnan(m.voltage) else round(m.voltage, 2)}

    def _on_safety(self, m) -> None:
        try:
            d = json.loads(m.data)
        except ValueError:
            return
        nearest = d.get("nearest_m")
        with self._lock:
            self._safety_at = time.monotonic()
            self._state["safety"] = {"state": d.get("state"), "override": list(d.get("override") or []),
                                     "override_denied": bool(d.get("override_denied")),
                                     "nearest_m": nearest if isinstance(nearest, (int, float)) and math.isfinite(nearest) else None}

    def _on_odom(self, m) -> None:
        with self._lock:
            self._state["speed"] = {"linear": round(m.twist.twist.linear.x, 3), "angular": round(m.twist.twist.angular.z, 3)}

    def _on_pose(self, m) -> None:
        p = m.pose.pose
        with self._lock:
            self._state["pose"] = {"x": round(p.position.x, 3), "y": round(p.position.y, 3), "yaw": round(yaw_of(p.orientation), 4),
                                   "frame": m.header.frame_id or "map"}

    def _on_map(self, m) -> None:
        try:
            raw = array("b", m.data).tobytes()
            version = f"{m.info.width}x{m.info.height}-{zlib.crc32(raw) & 0xFFFFFFFF:08x}"
            with self._lock:
                if self._map is not None and self._map[1]["version"] == version:
                    return
            png = occupancy_png(int(m.info.width), int(m.info.height), m.data)
        except (ValueError, TypeError) as exc:
            self.node.get_logger().warning(f"map not shown on the web client: {exc}")
            return
        meta = {"resolution": float(m.info.resolution), "origin_x": float(m.info.origin.position.x),
                "origin_y": float(m.info.origin.position.y), "width": int(m.info.width), "height": int(m.info.height), "version": version}
        with self._lock:
            self._map = (png, meta)

    # -- RobotBridge ------------------------------------------------------------------------------------
    def connected(self) -> bool:
        with self._lock:
            return self._mode_at is not None and time.monotonic() - self._mode_at <= MODE_STALE_S

    def snapshot(self) -> dict:
        with self._lock:
            snap = {k: (dict(v) if isinstance(v, dict) else list(v) if isinstance(v, list) else v) for k, v in self._state.items()}
            snap["mode"] = dict(self._state["mode"])
            snap["errors"] = {"count": self._state["errors"]["count"], "active": list(self._state["errors"]["active"])}
            snap["map_version"] = self._map[1]["version"] if self._map else ""
            if self._mode_at is None or time.monotonic() - self._mode_at > MODE_STALE_S:
                snap["mode"].update(name="UNKNOWN", value=-1, transition_allowed=False,
                                    reason="mode_manager không phản hồi" if self._mode_at else snap["mode"]["reason"])
            if time.monotonic() - self._safety_at > MODE_STALE_S:
                snap["safety"] = {"state": None, "override": [], "override_denied": False, "nearest_m": None}
        snap["ts"] = time.time()
        return snap

    def map_png(self):
        with self._lock:
            return self._map

    def _call(self, client, request):
        """Call a service from a web thread; (response | None). None = the service is not there or did not answer."""
        if not client.wait_for_service(timeout_sec=0.5):
            return None
        done, box = threading.Event(), {}

        def finished(fut):
            try:
                box["res"] = fut.result()
            except Exception as exc:                                             # noqa: BLE001
                box["err"] = exc
            done.set()
        client.call_async(request).add_done_callback(finished)
        if not done.wait(self.service_timeout_s):
            return None
        return box.get("res")

    def set_mode(self, mode: int, who: str):
        req = SetMode.Request(); req.mode, req.requested_by = int(mode), who
        res = self._call(self._mode_cli, req)
        if res is None:
            return False, "mode_manager không phản hồi (đã chạy agv_control chưa?)"
        return bool(res.accepted), res.reason

    def soft_estop(self, engage: bool, who: str):
        req = SoftEstop.Request(); req.engage, req.requested_by = bool(engage), who
        res = self._call(self._estop_cli, req)
        if res is None:
            return False, "mode_manager không phản hồi: E-STOP MỀM KHÔNG ĐƯỢC ÁP DỤNG, dùng E-stop cứng"
        return bool(res.accepted), res.reason

    def ack_error(self, code: str, who: str):
        req = AcknowledgeError.Request(); req.code, req.operator_name = code, who
        res = self._call(self._ack_cli, req)
        if res is None:
            return False, "error_manager không phản hồi"
        return bool(res.accepted), res.reason

    def publish_teleop(self, vx: float, wz: float) -> None:
        m = Twist(); m.linear.x, m.angular.z = float(vx), float(wz)
        self._teleop_pub.publish(m)

    def publish_override(self, active: bool) -> None:
        self._override_pub.publish(String(data=json.dumps({"id": "gateway_teleop", "active": bool(active), "ttl": 1.0})))

    def recent_errors(self, limit: int) -> list:
        if self.error_log is None:
            return []
        try:
            return [{"ts_iso": r["ts_iso"], "code": r["code"], "class": r["class"], "state": r["state"], "source": r["source"],
                     "detail": r["detail"]} for r in self.error_log.query(limit=limit)]
        except Exception as exc:                                                  # noqa: BLE001
            self.node.get_logger().warning(f"error log not readable: {exc}")
            return []

    def catalog_entry(self, code: str, lang: str):
        e = self.catalog.get(code) if self.catalog else None
        if e is None:
            return None
        names = {0: "warning", 1: "stop", 2: "safety"}
        return {"code": e.code, "class": names.get(e.cls, "?"), "name": e.text("name", lang), "cause": e.text("cause", lang),
                "fix": e.text("fix", lang), "ack": e.ack, "blocks": list(e.blocks)}

    def events_since(self, last_id: int):
        with self._lock:
            return self._event_id, [e for e in self._events if e["id"] > last_id]
