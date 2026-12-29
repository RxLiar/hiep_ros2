"""mode_manager_node - chế độ vận hành, phân xử quyền ACS_AUTO/LOCAL_HMI & mux vận tốc duy nhất."""
from __future__ import annotations

import os

from agv_control import mode_core as M
from agv_control import mux_core as X
from agv_control.report_util import ReportThrottle


def build_node_class():
    from geometry_msgs.msg import Twist
    from nav_msgs.msg import Odometry
    from rclpy.node import Node
    from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy
    from std_msgs.msg import Bool, String
    from agv_interfaces.msg import ActiveErrors, ErrorEvent, Heartbeat, MissionState, ModeState
    from agv_interfaces.srv import SetAuthority, SetMode, SoftEstop

    class ModeManagerNode(Node):
        def __init__(self):
            super().__init__("mode_manager")
            defaults = (
                ("nav_topic", "/cmd_vel_auto"),
                ("fork_topic", "/cmd_vel_fork"),
                ("teleop_topic", "/cmd_vel_teleop"),
                ("out_topic", "/cmd_vel"),
                ("odom_topic", "/odometry/filtered"),
                ("estop_hw_topic", "/agv/estop_hw"),
                ("rate_hz", 30.0),
                ("nav_timeout_s", 0.5),
                ("fork_timeout_s", 0.4),
                ("teleop_timeout_s", 0.3),
                ("max_linear_mps", 1.0),
                ("max_reverse_mps", 0.5),
                ("max_angular_rps", 0.8),
                ("teleop_heartbeat_required", False),
                ("maintenance_prefix", "engineer:"),
                ("require_stationary", True),
                ("initial_authority", "LOCAL_HMI"),
                ("manual_ok_codes", "E001,E002,E021"),        # 5.2.2: mất lidar, chạm bumper: chỉ khoá AUTO, lái tay vẫn đi (chậm)
            )
            for name, value in defaults:
                self.declare_parameter(name, value)
            gp = lambda n: self.get_parameter(n).value  # noqa: E731
            init_auth = M.AUTH_ACS_AUTO if str(gp("initial_authority")).upper() == "ACS_AUTO" else M.AUTH_LOCAL_HMI
            self.modes = M.ModeManager(
                require_stationary=bool(gp("require_stationary")),
                maintenance_prefix=str(gp("maintenance_prefix")),
                initial_authority=init_auth,
            )
            self.mux = X.default_mux(
                float(gp("max_linear_mps")),
                float(gp("max_reverse_mps")),
                float(gp("max_angular_rps")),
                float(gp("nav_timeout_s")),
                float(gp("teleop_timeout_s")),
                bool(gp("teleop_heartbeat_required")),
                float(gp("fork_timeout_s")),
            )
            self.manual_ok = {c.strip() for c in str(gp("manual_ok_codes")).split(",") if c.strip()}
            self.throttle = ReportThrottle(5.0)
            self._last_mode_pub: tuple | None = None
            self._last_mode_time = 0.0
            latched = QoSProfile(depth=1, reliability=ReliabilityPolicy.RELIABLE, durability=DurabilityPolicy.TRANSIENT_LOCAL)

            self.create_subscription(Twist, str(gp("nav_topic")), lambda m: self.mux.feed("nav", m.linear.x, m.angular.z, self._now()), 10)
            self.create_subscription(Twist, str(gp("fork_topic")), lambda m: self.mux.feed("fork", m.linear.x, m.angular.z, self._now()), 10)
            self.create_subscription(Twist, str(gp("teleop_topic")), lambda m: self.mux.feed("teleop", m.linear.x, m.angular.z, self._now()), 10)
            self.create_subscription(Odometry, str(gp("odom_topic")), self._on_odom, 10)
            self.create_subscription(Bool, str(gp("estop_hw_topic")), lambda m: self.modes.set_hw_estop(bool(m.data)), 10)
            self.create_subscription(ActiveErrors, "/agv/errors/active", self._on_errors, latched)
            self.create_subscription(MissionState, "/agv/mission/state", self._on_mission_state, 10)

            self.out_pub = self.create_publisher(Twist, str(gp("out_topic")), 10)
            self.mode_pub = self.create_publisher(ModeState, "/agv/mode", latched)
            self.report_pub = self.create_publisher(ErrorEvent, "/agv/errors/report", 50)
            self.hb_pub = self.create_publisher(Heartbeat, "/agv/heartbeat/mode_manager", 10)
            self.brake_pub = self.create_publisher(String, "/safety_brake", 10); self._braking = False
            self.create_service(SetMode, "/agv/mode/set", self._on_set_mode)
            self.create_service(SetAuthority, "/agv/authority/set", self._on_set_authority)
            self.create_service(SoftEstop, "/agv/estop/soft", self._on_soft_estop)
            self.create_timer(1.0 / max(1.0, float(gp("rate_hz"))), self._tick)
            self.get_logger().info(f"mode_manager ready: MANUAL, authority={M.AUTH_NAME[init_auth]}")

        def _now(self) -> float:
            return self.get_clock().now().nanoseconds * 1e-9

        def _on_odom(self, m) -> None:
            self.modes.set_speed(m.twist.twist.linear.x, m.twist.twist.angular.z)

        def _on_mission_state(self, m: MissionState) -> None:
            active = int(m.state) in (
                MissionState.STATE_EXECUTING,
                MissionState.STATE_PAUSED,
                MissionState.STATE_WAITING_TRANSFER,
            )
            self.modes.set_mission_active(active)

        def _on_errors(self, m: ActiveErrors) -> None:
            auto = [e.code for e in m.errors if e.blocks & ErrorEvent.BLOCKS_AUTO or e.code in self.manual_ok]
            manual = [e.code for e in m.errors if e.blocks & ErrorEvent.BLOCKS_MANUAL and e.code not in self.manual_ok]
            safety = [e.code for e in m.errors if e.error_class == ErrorEvent.CLASS_SAFETY and e.code not in self.manual_ok]
            self.modes.set_errors(auto, manual, safety)

        def _on_set_mode(self, req, res):
            res.accepted, res.reason = self.modes.request(int(req.mode), req.requested_by)
            self.get_logger().info(
                f"SetMode({M.NAME.get(int(req.mode), req.mode)}) by {req.requested_by!r}: "
                f"{'accepted' if res.accepted else 'REFUSED ' + res.reason}"
            )
            self._publish_mode(force=True)
            return res

        def _on_set_authority(self, req, res):
            res.accepted, res.reason = self.modes.request_authority(int(req.authority), req.requested_by)
            self.get_logger().info(
                f"SetAuthority({M.AUTH_NAME.get(int(req.authority), req.authority)}) by {req.requested_by!r}: "
                f"{'accepted' if res.accepted else 'REFUSED ' + res.reason}"
            )
            self._publish_mode(force=True)
            return res

        def _on_soft_estop(self, req, res):
            res.accepted, res.reason = self.modes.soft_estop(bool(req.engage), req.requested_by)
            self.get_logger().warning(f"soft E-stop {'ENGAGED' if req.engage else 'released'} by {req.requested_by!r}")
            self._publish_mode(force=True)
            return res

        def _report(self, code: str, present: bool, detail: str, stamp) -> None:
            if self.throttle.due(code, present, detail, self._now()):
                r = ErrorEvent()
                r.stamp, r.code, r.source, r.detail = stamp, code, "mode_manager", detail
                r.state = ErrorEvent.STATE_RAISED if present else ErrorEvent.STATE_CLEARED
                self.report_pub.publish(r)

        def _publish_mode(self, force: bool = False) -> None:
            snap = self.modes.snapshot()
            key = (
                snap.mode, snap.requested, snap.transition_allowed, snap.reason,
                tuple(snap.blocking_errors), snap.dispatch_authority, snap.authority_owner,
            )
            now = self._now()
            if not force and key == self._last_mode_pub and now - self._last_mode_time < 0.5:
                return
            self._last_mode_pub, self._last_mode_time = key, now
            m = ModeState()
            m.header.stamp = self.get_clock().now().to_msg()
            m.mode, m.requested_mode, m.transition_allowed = snap.mode, snap.requested, snap.transition_allowed
            m.reason, m.blocking_errors = snap.reason, list(snap.blocking_errors)
            m.dispatch_authority = snap.dispatch_authority
            m.authority_owner = snap.authority_owner
            self.mode_pub.publish(m)

        def _tick(self) -> None:
            now = self._now()
            stamp = self.get_clock().now().to_msg()
            mode = self.modes.effective()
            out = self.mux.select(mode, now)
            cmd = Twist()
            cmd.linear.x, cmd.angular.z = float(out.vx), float(out.wz)
            self.out_pub.publish(cmd)
            stop = mode == M.ESTOP
            if stop or self._braking:                    # 5.5.6: dừng khẩn thì hãm ở mức phanh, không giảm tốc êm như lúc chở hàng
                self._braking = stop
                self.brake_pub.publish(String(data='{"id": "estop", "active": %s, "ttl": 0.4}' % ("true" if stop else "false")))
            self._publish_mode()
            self._report("E008", self.modes.hw_estop_pressed, "E-stop cứng đang nhấn" if self.modes.hw_estop_pressed else "", stamp)
            self._report("E018", self.modes.soft_estop_engaged, "E-stop mềm" if self.modes.soft_estop_engaged else "", stamp)
            self._report("E016", out.source_lost and mode == M.MANUAL, out.reason if out.source_lost else "", stamp)
            if now - getattr(self, "_hb", -1.0) >= 0.5:
                self._hb = now
                hb = Heartbeat()
                hb.header.stamp = stamp
                hb.node, hb.state = "mode_manager", Heartbeat.STATE_OK
                self.hb_pub.publish(hb)

    return ModeManagerNode


def main(args=None) -> None:
    import rclpy
    rclpy.init(args=args)
    node = build_node_class()()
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
        rclpy.shutdown()


if __name__ == "__main__":
    main()
