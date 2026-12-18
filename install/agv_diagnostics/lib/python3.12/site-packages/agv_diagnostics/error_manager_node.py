"""error_manager_node - the one place where errors are decided, logged and published.

    in : /agv/errors/report  (ErrorEvent from any detector: RAISED = present, CLEARED = absent)
         watchdog topics (agv_config generates watchdogs.yaml), /amcl_pose (localization quality),
         /agv/wheel_state (driver fault words), /agv/config_info, /agv/mode, /agv/battery (context for the log)
    out: /agv/errors/event   every change (raised / cleared / waiting for ack / acknowledged)
         /agv/errors/active  everything that is on now (latched, transient_local)
    srv: /agv/errors/acknowledge
    The SQLite log is written here, so errors are recorded even when no HMI is open.
"""
from __future__ import annotations

import math
import os

import yaml

from agv_diagnostics import catalog as C
from agv_diagnostics import error_core as E
from agv_diagnostics.error_log import ErrorLog
from agv_diagnostics.watchdog_core import Watchdog, rules_from_list


def build_node_class():
    import rclpy  # noqa: F401  (imported here so the pure modules never need ROS)
    from builtin_interfaces.msg import Time  # noqa: F401
    from rclpy.node import Node
    from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy
    from rosidl_runtime_py.utilities import get_message
    from agv_interfaces.msg import ActiveErrors, ConfigInfo, ErrorEvent, Heartbeat, ModeState, WheelState
    from agv_interfaces.srv import AcknowledgeError
    from geometry_msgs.msg import PoseWithCovarianceStamped
    from sensor_msgs.msg import BatteryState

    class ErrorManagerNode(Node):
        def __init__(self):
            super().__init__("error_manager")
            p = self.declare_parameter
            p("catalog_file", ""); p("log_path", "~/.agv/errors.db"); p("watchdogs_file", "")
            p("localization_sigma_max_m", 0.5); p("localization_topic", "/amcl_pose")
            p("wheel_state_topic", "/agv/wheel_state"); p("overcurrent_a", 0.0)
            gp = lambda n: self.get_parameter(n).value                     # noqa: E731
            self.catalog = C.load_catalog(str(gp("catalog_file")) or None)
            self.log = ErrorLog(str(gp("log_path")))
            self.ctx = {"mode": "", "config_hash": "", "pose": None, "battery_pct": None}
            self.mgr = E.ErrorManager(self.catalog, context_fn=lambda: dict(self.ctx))
            self.sigma_max = float(gp("localization_sigma_max_m"))
            self.overcurrent_a = float(gp("overcurrent_a"))
            self.start = self._now()
            self.sigma_m: float | None = None
            self.wheel_fault = {"E005": False, "E006": False, "E010": False}
            self._last_active: list[str] | None = None
            self._last_publish = 0.0

            rules = []
            wf = str(gp("watchdogs_file"))
            if wf:
                with open(os.path.expanduser(wf), "r", encoding="utf-8") as fh:
                    rules = rules_from_list((yaml.safe_load(fh) or {}).get("watchdogs", []))
            self.wd = Watchdog(rules, self.start)
            be = QoSProfile(depth=10, reliability=ReliabilityPolicy.BEST_EFFORT)
            latched = QoSProfile(depth=1, reliability=ReliabilityPolicy.RELIABLE, durability=DurabilityPolicy.TRANSIENT_LOCAL)
            for r in rules:
                self.create_subscription(get_message(r.msg_type), r.topic, lambda _m, name=r.name: self.wd.feed(name, self._now()), be)

            self.create_subscription(ErrorEvent, "/agv/errors/report", self._on_report, 50)
            self.create_subscription(PoseWithCovarianceStamped, str(gp("localization_topic")), self._on_pose, 10)
            self.create_subscription(WheelState, str(gp("wheel_state_topic")), self._on_wheels, 10)
            self.create_subscription(ConfigInfo, "/agv/config_info", self._on_config, latched)
            self.create_subscription(ModeState, "/agv/mode", self._on_mode, latched)
            self.create_subscription(BatteryState, "/agv/battery", self._on_battery, 10)

            self.event_pub = self.create_publisher(ErrorEvent, "/agv/errors/event", 50)
            self.active_pub = self.create_publisher(ActiveErrors, "/agv/errors/active", latched)
            self.hb_pub = self.create_publisher(Heartbeat, "/agv/heartbeat/error_manager", be)
            self.create_service(AcknowledgeError, "/agv/errors/acknowledge", self._on_ack)
            self.create_timer(0.1, self._tick)
            self._publish_active(force=True)
            self.get_logger().info(f"error_manager ready: {len(self.catalog)} error codes, {len(rules)} watchdog rules")

        # -- time & helpers ----------------------------------------------------------
        def _now(self) -> float:
            return self.get_clock().now().nanoseconds * 1e-9

        def _msg(self, ev: E.Event) -> ErrorEvent:
            m = ErrorEvent()
            m.stamp = self.get_clock().now().to_msg()
            m.code, m.error_class, m.state, m.blocks = ev.code, ev.error_class, ev.state, ev.blocks
            m.source, m.detail, m.trace_id = ev.source, ev.detail, ev.trace_id
            m.config_hash = str(ev.context.get("config_hash", ""))
            m.occurrences = ev.occurrences
            return m

        def _emit(self, events) -> None:
            for ev in events:
                try:
                    self.log.record(ev)
                except Exception as exc:                                   # a full disk must not stop the robot
                    self.get_logger().error(f"error log write failed: {exc}")
                self.event_pub.publish(self._msg(ev))
                msg = f"{ev.code} state={ev.state} class={ev.error_class} {ev.detail}"
                if ev.error_class:
                    self.get_logger().warning(msg)
                else:
                    self.get_logger().info(msg)
            if events:
                self._publish_active(force=True)

        def _report(self, code: str, present: bool, detail: str = "", source: str = "", trace_id: str = "") -> None:
            try:
                self._emit(self.mgr.report(code, present, self._now(), detail, source, trace_id))
            except E.UnknownError:
                self.get_logger().warning(f"report for unknown error code {code} ignored")

        # -- inputs ----------------------------------------------------------------------
        def _on_report(self, m: ErrorEvent) -> None:
            self._report(m.code, m.state == ErrorEvent.STATE_RAISED, m.detail, m.source, m.trace_id)

        def _on_pose(self, m) -> None:
            cov = m.pose.covariance
            self.sigma_m = math.sqrt(max(cov[0], cov[7], 0.0))
            q = m.pose.pose.orientation
            yaw = math.atan2(2.0 * (q.w * q.z + q.x * q.y), 1.0 - 2.0 * (q.y * q.y + q.z * q.z))
            self.ctx["pose"] = [round(m.pose.pose.position.x, 3), round(m.pose.pose.position.y, 3), round(yaw, 3)]

        def _on_wheels(self, m) -> None:
            self.wheel_fault["E005"] = m.left_fault_code != 0
            self.wheel_fault["E006"] = m.right_fault_code != 0
            self.wheel_fault["E010"] = self.overcurrent_a > 0 and max(abs(m.left_current_a), abs(m.right_current_a)) > self.overcurrent_a
            self._wheel_detail = f"fault L={m.left_fault_code:#06x} R={m.right_fault_code:#06x} I=({m.left_current_a:.1f}, {m.right_current_a:.1f}) A"

        def _on_config(self, m) -> None:
            self.ctx["config_hash"] = m.config_hash

        def _on_mode(self, m) -> None:
            self.ctx["mode"] = {0: "AUTO", 1: "MANUAL", 2: "MAINTENANCE", 3: "FAULT", 4: "ESTOP"}.get(m.mode, str(m.mode))

        def _on_battery(self, m) -> None:
            self.ctx["battery_pct"] = None if math.isnan(m.percentage) else round(m.percentage * 100.0, 1)

        def _on_ack(self, req, res):
            ok, reason, events = self.mgr.acknowledge(req.code, req.operator_name, self._now())
            res.accepted, res.reason = ok, reason
            self._emit(events)
            return res

        # -- periodic ---------------------------------------------------------------------
        def _tick(self) -> None:
            now = self._now()
            for code, (present, detail) in self.wd.by_code(now).items():
                self._report(code, present, detail, "watchdog")
            if self.sigma_m is not None:
                self._report("E003", self.sigma_m > self.sigma_max,
                             f"sigma={self.sigma_m:.2f} m (giới hạn {self.sigma_max:.2f} m)", "localization")
            detail = getattr(self, "_wheel_detail", "")
            for code, present in self.wheel_fault.items():
                self._report(code, present, detail if present else "", "driver")
            self._emit(self.mgr.tick(now))
            self._publish_active(force=False)
            if now - getattr(self, "_hb", 0.0) >= 0.5:
                self._hb = now
                hb = Heartbeat()
                hb.header.stamp = self.get_clock().now().to_msg()
                hb.node, hb.state = "error_manager", Heartbeat.STATE_OK
                self.hb_pub.publish(hb)

        def _publish_active(self, force: bool) -> None:
            now = self._now()
            codes = self.mgr.active_codes()
            if not force and codes == self._last_active and now - self._last_publish < 2.0:
                return
            self._last_active, self._last_publish = codes, now
            msg = ActiveErrors()
            msg.header.stamp = self.get_clock().now().to_msg()
            msg.errors = [self._msg(ev) for ev in self.mgr.active_events(now)]
            self.active_pub.publish(msg)

    return ErrorManagerNode


def main(args=None) -> None:
    import rclpy
    rclpy.init(args=args)
    node = build_node_class()()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == "__main__":
    main()