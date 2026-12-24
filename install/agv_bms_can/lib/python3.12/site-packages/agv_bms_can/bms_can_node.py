#!/usr/bin/env python3
"""ROS 2 node đọc mạch BMS qua SocketCAN (can0) và phát /battery_state + /agv/comm/link + Heartbeat."""
from __future__ import annotations

import math
import threading
import time
from typing import Optional

import rclpy
from rclpy.node import Node
from sensor_msgs.msg import BatteryState
from agv_interfaces.msg import CommLink, Heartbeat

from agv_bms_can.bms_can_protocol import BmsCanDecoder


class BmsCanNode(Node):
    def __init__(self) -> None:
        super().__init__("agv_bms_can")
        defaults = (
            ("can_interface", "can0"),
            ("bitrate", 250000),
            ("protocol_profile", "daly_can"),   # daly_can | jbd_can | generic_can
            ("current_sign", 1.0),
            ("generic_status_id", 0x100),
            ("generic_temp_id", 0x101),
            ("poll_rate_hz", 2.0),
            ("publish_rate_hz", 2.0),
            ("rx_timeout_s", 3.0),
            ("battery_topic", "/battery_state"),
            ("sim_mode", False),
            ("sim_initial_soc_pct", 82.0),
        )
        for name, val in defaults:
            self.declare_parameter(name, val)

        gp = lambda n: self.get_parameter(n).value  # noqa: E731
        self.can_interface = str(gp("can_interface"))
        self.protocol_profile = str(gp("protocol_profile"))
        self.rx_timeout_s = float(gp("rx_timeout_s"))
        self.sim_mode = bool(gp("sim_mode"))
        self._sim_soc = float(gp("sim_initial_soc_pct"))

        self.decoder = BmsCanDecoder(
            profile=self.protocol_profile,
            current_sign=float(gp("current_sign")),
            generic_status_id=int(gp("generic_status_id")),
            generic_temp_id=int(gp("generic_temp_id")),
        )

        self.bat_pub = self.create_publisher(BatteryState, str(gp("battery_topic")), 10)
        self.link_pub = self.create_publisher(CommLink, "/agv/comm/link", 10)
        self.hb_pub = self.create_publisher(Heartbeat, "/agv/heartbeat/agv_bms_can", 10)

        self._bus = None
        self._bus_off = False
        self._running = True
        self._lock = threading.Lock()
        self._last_rx: Optional[float] = None
        self._rx_count = 0
        self._tx_count = 0
        self._err_count = 0

        if not self.sim_mode:
            self._open_can()
            self._rx_thread = threading.Thread(target=self._rx_loop, daemon=True)
            self._rx_thread.start()
            self.create_timer(1.0 / max(0.5, float(gp("poll_rate_hz"))), self._poll_timer)

        self.create_timer(1.0 / max(0.5, float(gp("publish_rate_hz"))), self._publish_timer)
        self.get_logger().info(
            f"agv_bms_can ready (iface={self.can_interface}, profile={self.protocol_profile}, sim={self.sim_mode})"
        )

    def _open_can(self) -> None:
        try:
            import can
            self._bus = can.interface.Bus(channel=self.can_interface, interface="socketcan")
            self._bus_off = False
            self.get_logger().info(f"Opened SocketCAN bus on {self.can_interface}")
        except Exception as exc:
            self._bus = None
            self._err_count += 1
            self.get_logger().warning(f"Cannot open CAN {self.can_interface}: {exc}")

    def _poll_timer(self) -> None:
        if self._bus is None:
            self._open_can()
            return
        frames = self.decoder.build_poll_frames()
        if not frames:
            return
        import can
        for arb_id, payload, is_ext in frames:
            try:
                msg = can.Message(arbitration_id=arb_id, data=payload, is_extended_id=is_ext)
                self._bus.send(msg)
                self._tx_count += 1
            except Exception as exc:
                self._err_count += 1
                if "bus-off" in str(exc).lower():
                    self._bus_off = True
                self.get_logger().warning(f"CAN TX error on {self.can_interface}: {exc}")
                break

    def _rx_loop(self) -> None:
        while self._running and rclpy.ok():
            if self._bus is None:
                time.sleep(0.5)
                continue
            try:
                frame = self._bus.recv(timeout=0.2)
                if frame is None:
                    continue
                if frame.is_error_frame:
                    self._err_count += 1
                    continue
                with self._lock:
                    if self.decoder.decode(frame.arbitration_id, bytes(frame.data)):
                        self._last_rx = time.monotonic()
                        self._rx_count += 1
            except Exception as exc:
                self._err_count += 1
                self.get_logger().warning(f"CAN RX error: {exc}")
                self._bus = None
                time.sleep(0.5)

    def _publish_timer(self) -> None:
        now = time.monotonic()
        stamp = self.get_clock().now().to_msg()

        if self.sim_mode:
            self._sim_soc = max(15.0, self._sim_soc - 0.002)
            with self._lock:
                self.decoder.reading.voltage_v = round(24.0 + 3.2 * (self._sim_soc / 100.0), 2)
                self.decoder.reading.current_a = -4.5
                self.decoder.reading.soc_pct = round(self._sim_soc, 1)
                self.decoder.reading.temperature_c = 31.5
                self.decoder.reading.charging = False
                self._last_rx = now
                self._rx_count += 1

        with self._lock:
            r = self.decoder.reading
            last_rx = self._last_rx

        online = last_rx is not None and (now - last_rx) <= self.rx_timeout_s

        if online and (r.voltage_v is not None or r.soc_pct is not None):
            bat = BatteryState()
            bat.header.stamp = stamp
            bat.voltage = float(r.voltage_v) if r.voltage_v is not None else float("nan")
            bat.current = float(r.current_a) if r.current_a is not None else float("nan")
            bat.percentage = (float(r.soc_pct) / 100.0) if r.soc_pct is not None else float("nan")
            bat.temperature = float(r.temperature_c) if r.temperature_c is not None else float("nan")
            bat.present = True
            bat.power_supply_status = (
                BatteryState.POWER_SUPPLY_STATUS_CHARGING
                if r.charging
                else BatteryState.POWER_SUPPLY_STATUS_DISCHARGING
            )
            self.bat_pub.publish(bat)

        link = CommLink()
        link.name = f"bms_{self.can_interface}"
        link.protocol = "can"
        if self._bus_off:
            link.state = CommLink.STATE_DISCONNECTED
            link.last_error_code = "E011"
        elif online:
            link.state = CommLink.STATE_CONNECTED
            link.last_error_code = ""
        else:
            link.state = CommLink.STATE_DISCONNECTED
            link.last_error_code = "E007"
        link.last_rx_age_s = -1.0 if last_rx is None else float(now - last_rx)
        link.rx_count = self._rx_count
        link.tx_count = self._tx_count
        link.error_count = self._err_count
        link.latency_ms = -1.0
        link.detail = f"profile={self.protocol_profile}, soc={r.soc_pct}, v={r.voltage_v}"
        self.link_pub.publish(link)

        hb = Heartbeat()
        hb.header.stamp = stamp
        hb.node = "agv_bms_can"
        hb.state = Heartbeat.STATE_OK if online else Heartbeat.STATE_DEGRADED
        hb.detail = "online" if online else "bms_timeout"
        self.hb_pub.publish(hb)

    def destroy_node(self):
        self._running = False
        if self._bus is not None:
            try:
                self._bus.shutdown()
            except Exception:
                pass
        return super().destroy_node()


def main(args=None) -> None:
    rclpy.init(args=args)
    node = BmsCanNode()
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
