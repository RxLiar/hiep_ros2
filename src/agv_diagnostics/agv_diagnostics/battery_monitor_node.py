"""battery_monitor_node - BMS state -> /agv/battery and the errors E007 (BMS silent), E301 (low), E302 (critical).

    in : sensor_msgs/BatteryState on `battery_topic` (default /battery_state; the BMS adapter of a later phase)
    out: /agv/battery (BatteryState, percentage 0..1 filled from the BMS or estimated from the voltage)
         /agv/errors/report
"""
from __future__ import annotations

import copy
import math

from agv_diagnostics.battery_core import BatteryMonitor
from agv_diagnostics.report_util import ReportThrottle


def build_node_class():
    from rclpy.node import Node
    from sensor_msgs.msg import BatteryState
    from agv_interfaces.msg import ErrorEvent, Heartbeat

    class BatteryMonitorNode(Node):
        def __init__(self):
            super().__init__("battery_monitor")
            for name, default in (("battery_topic", "/battery_state"), ("low_pct", 20.0), ("critical_pct", 10.0),
                                  ("hysteresis_pct", 2.0), ("comm_timeout_s", 5.0), ("nominal_voltage_v", 25.6),
                                  ("chemistry", "lifepo4"), ("expect_bms", True)):
                self.declare_parameter(name, default)
            gp = lambda n: self.get_parameter(n).value                       # noqa: E731
            self.mon = BatteryMonitor(self._now(), float(gp("low_pct")), float(gp("critical_pct")), float(gp("hysteresis_pct")),
                                      float(gp("comm_timeout_s")), float(gp("nominal_voltage_v")), str(gp("chemistry")),
                                      bool(gp("expect_bms")))
            self.throttle = ReportThrottle(5.0)
            self.create_subscription(BatteryState, str(gp("battery_topic")), self._on_state, 10)
            self.out_pub = self.create_publisher(BatteryState, "/agv/battery", 10)
            self.report_pub = self.create_publisher(ErrorEvent, "/agv/errors/report", 50)
            self.hb_pub = self.create_publisher(Heartbeat, "/agv/heartbeat/battery_monitor", 10)
            self.create_timer(0.5, self._tick)

        def _now(self) -> float:
            return self.get_clock().now().nanoseconds * 1e-9

        def _on_state(self, m: BatteryState) -> None:
            v = None if math.isnan(m.voltage) else float(m.voltage)
            c = None if math.isnan(m.current) else float(m.current)
            self.mon.update(self._now(), v, float(m.percentage), c)
            out = copy.copy(m)                          # 4.30: giữ trạng thái sạc, nhiệt độ, Ah (trước đây bị bỏ nên ACS không biết xe đang sạc)
            out.percentage = float("nan") if self.mon.pct is None else self.mon.pct / 100.0
            self.out_pub.publish(out)

        def _tick(self) -> None:
            now = self._now()
            stamp = self.get_clock().now().to_msg()
            for code, (present, detail) in self.mon.conditions(now).items():
                if self.throttle.due(code, present, detail, now):
                    r = ErrorEvent()
                    r.stamp, r.code, r.source, r.detail = stamp, code, "battery", detail
                    r.state = ErrorEvent.STATE_RAISED if present else ErrorEvent.STATE_CLEARED
                    self.report_pub.publish(r)
            hb = Heartbeat(); hb.header.stamp = stamp; hb.node, hb.state = "battery_monitor", Heartbeat.STATE_OK
            self.hb_pub.publish(hb)

    return BatteryMonitorNode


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
