"""Fleet Server: aggregate RobotState messages and publish one fleet snapshot."""
from __future__ import annotations

import json
import time
from dataclasses import dataclass

import rclpy
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, HistoryPolicy, QoSProfile, ReliabilityPolicy
from std_msgs.msg import String

from .map_share import FLEET_MAP_ROOT, MapShareServer
from .protocol import (
    TOPIC_MAP_CATALOG,
    TOPIC_MAP_CHUNK,
    TOPIC_MAP_REQUEST,
    RobotState,
    make_event,
)


@dataclass
class _TrackedRobot:
    state: RobotState
    received_monotonic: float
    last_health: str = "online"


class FleetServer(Node):
    def __init__(self) -> None:
        super().__init__("fleet_server")
        self.declare_parameter("snapshot_hz", 5.0)
        self.declare_parameter("warning_timeout_sec", 1.5)
        self.declare_parameter("offline_timeout_sec", 3.0)
        # Shared maps: publish a catalog and stream map files to the robots (see map_share.py).
        self.declare_parameter("map_share_enabled", True)
        self.declare_parameter("map_root", "")              # default: ~/.agv_hmi/fleet_maps
        self.declare_parameter("map_chunks_per_sec", 10.0)
        self.declare_parameter("map_scan_sec", 2.0)

        self.warning_timeout = max(0.2, float(self.get_parameter("warning_timeout_sec").value))
        self.offline_timeout = max(
            self.warning_timeout + 0.1,
            float(self.get_parameter("offline_timeout_sec").value),
        )
        self._robots: dict[str, _TrackedRobot] = {}

        input_qos = QoSProfile(
            reliability=ReliabilityPolicy.BEST_EFFORT,
            durability=DurabilityPolicy.VOLATILE,
            history=HistoryPolicy.KEEP_LAST,
            depth=50,
        )
        snapshot_qos = QoSProfile(
            reliability=ReliabilityPolicy.RELIABLE,
            durability=DurabilityPolicy.TRANSIENT_LOCAL,
            history=HistoryPolicy.KEEP_LAST,
            depth=1,
        )
        self.create_subscription(String, "/fleet/robot_state", self._state_cb, input_qos)
        self._snapshot_pub = self.create_publisher(String, "/fleet/snapshot", snapshot_qos)
        self._event_pub = self.create_publisher(String, "/fleet/events", 20)

        self._share: MapShareServer | None = None
        if bool(self.get_parameter("map_share_enabled").value):
            self._setup_map_share(snapshot_qos)

        hz = max(0.5, min(20.0, float(self.get_parameter("snapshot_hz").value)))
        self.create_timer(1.0 / hz, self._publish_snapshot)
        self.get_logger().info(
            f"Fleet Server started: warning={self.warning_timeout:.1f}s, "
            f"offline={self.offline_timeout:.1f}s"
        )

    # -- shared maps ---------------------------------------------------------------------------
    def _setup_map_share(self, catalog_qos: QoSProfile) -> None:
        root = str(self.get_parameter("map_root").value or "").strip() or str(FLEET_MAP_ROOT)
        self._share = MapShareServer(root, log=lambda text: self.get_logger().info(text))
        volatile = lambda depth: QoSProfile(  # noqa: E731
            reliability=ReliabilityPolicy.RELIABLE,
            durability=DurabilityPolicy.VOLATILE,
            history=HistoryPolicy.KEEP_LAST,
            depth=depth,
        )
        self._catalog_pub = self.create_publisher(String, TOPIC_MAP_CATALOG, catalog_qos)
        self._chunk_pub = self.create_publisher(String, TOPIC_MAP_CHUNK, volatile(100))
        self.create_subscription(String, TOPIC_MAP_REQUEST, self._map_request_cb, volatile(20))
        rate = max(1.0, min(100.0, float(self.get_parameter("map_chunks_per_sec").value)))
        self._chunks_per_tick = max(1, round(rate * 0.1))
        self.create_timer(0.1, self._pump_map_chunks)
        self.create_timer(max(0.5, float(self.get_parameter("map_scan_sec").value)), self._scan_maps)
        self._scan_maps(force=True)
        self.get_logger().info(f"Map sharing on: folder={root}, {len(self._share.entries)} shared map(s)")

    def _scan_maps(self, force: bool = False) -> None:
        if self._share is None:
            return
        try:
            changed = self._share.scan()
        except Exception as exc:  # never let a bad folder stop the fleet server
            self.get_logger().warn(f"Shared-map scan failed: {exc}")
            return
        if not (changed or force):
            return
        msg = String()
        msg.data = self._share.catalog_json()
        self._catalog_pub.publish(msg)
        if changed and not force:
            self.get_logger().info(
                f"Map catalog updated: {len(self._share.entries)} map(s), latest={self._share.latest or '-'}"
            )
            self._publish_event(
                "map_catalog_updated", "FLEET", f"Shared map catalog updated (latest {self._share.latest or '-'})",
                latest=self._share.latest,
            )

    def _map_request_cb(self, msg: String) -> None:
        if self._share is None:
            return
        try:
            result = self._share.handle_request(msg.data, time.monotonic())
            if result == "queued":
                who = json.loads(msg.data).get("robot_id", "?")
                self.get_logger().info(f"Sending shared map {json.loads(msg.data).get('map_id')} (asked by {who})")
            elif result in ("unknown", "invalid"):
                self.get_logger().warn(f"Rejected /fleet/map_request ({result}): {str(msg.data)[:120]}")
        except Exception as exc:
            self.get_logger().warn(f"Bad /fleet/map_request: {exc}")

    def _pump_map_chunks(self) -> None:
        if self._share is None or not self._share.sending:
            return
        try:
            for text in self._share.pop_chunks(self._chunks_per_tick, time.monotonic()):
                out = String()
                out.data = text
                self._chunk_pub.publish(out)
        except Exception as exc:
            self.get_logger().warn(f"Cannot stream map chunks: {exc}")

    def _state_cb(self, msg: String) -> None:
        try:
            state = RobotState.from_json(msg.data)
        except Exception as exc:
            self.get_logger().warn(f"Invalid /fleet/robot_state payload: {exc}")
            return

        now = time.monotonic()
        previous = self._robots.get(state.robot_id)
        self._robots[state.robot_id] = _TrackedRobot(
            state=state,
            received_monotonic=now,
            last_health=previous.last_health if previous else "online",
        )
        if previous is None:
            map_label = (
                f"{state.map_id} v{state.map_version}"
                if state.map_id
                else "no map assigned"
            )
            self.get_logger().info(
                f"Robot discovered: {state.robot_id} on {map_label}"
            )
            self._publish_event("robot_discovered", state.robot_id, "Robot connected to fleet")

    def _health(self, tracked: _TrackedRobot, now: float) -> tuple[str, float]:
        age = max(0.0, now - tracked.received_monotonic)
        if age > self.offline_timeout:
            return "offline", age
        if age > self.warning_timeout:
            return "stale", age
        return "online", age

    def _publish_event(self, event_type: str, robot_id: str, message: str, **extra) -> None:
        event = String()
        event.data = make_event(event_type, robot_id, message, **extra)
        self._event_pub.publish(event)

    def _publish_snapshot(self) -> None:
        now_mono = time.monotonic()
        robots = []
        summary = {
            "total": 0,
            "online": 0,
            "stale": 0,
            "offline": 0,
            "moving": 0,
            "errors": 0,
            "warnings": 0,
        }

        for robot_id in sorted(self._robots):
            tracked = self._robots[robot_id]
            health, age = self._health(tracked, now_mono)
            if health != tracked.last_health:
                self._publish_event(
                    f"robot_{health}",
                    robot_id,
                    f"Robot state changed to {health}",
                    age_sec=round(age, 3),
                )
                tracked.last_health = health

            state = tracked.state.to_dict()
            state["fleet_health"] = health
            state["last_seen_sec"] = round(age, 3)
            if health == "offline":
                state["connection"] = "offline"
            robots.append(state)

            summary["total"] += 1
            summary[health] += 1
            summary["moving"] += int(bool(state.get("moving")) and health != "offline")
            summary["errors"] += int(state.get("error_level") == "error")
            summary["warnings"] += int(state.get("error_level") == "warn")

        snapshot = {
            "schema": "agv_fleet_snapshot_v1",
            "server_time": time.time(),
            "summary": summary,
            "maps": sorted({robot["map_id"] for robot in robots if robot.get("map_id")}),
            "robots": robots,
        }
        if self._share is not None:
            snapshot["shared_latest"] = self._share.latest
            snapshot["shared_maps"] = [
                {key: entry[key] for key in ("map_id", "agv_code", "map_date", "description", "shared_at")}
                for entry in self._share.public_entries(30)
            ]
        msg = String()
        msg.data = json.dumps(snapshot, ensure_ascii=False, separators=(",", ":"))
        self._snapshot_pub.publish(msg)


def main(args=None) -> None:
    rclpy.init(args=args)
    node = FleetServer()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == "__main__":
    main()
