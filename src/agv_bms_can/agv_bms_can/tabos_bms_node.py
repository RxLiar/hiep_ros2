#!/usr/bin/env python3
"""4.30.0 — node đọc pin Tabos LH (CAN hoặc RS232 / RS485).

ra : /battery_state (BatteryState, như node cũ), /agv/bms/state (BmsState), /agv/comm/link, /agv/heartbeat/agv_bms_can
Tên node và tên liên kết giữ nguyên như bms_can_node để agv_diagnostics / agv_config không phải đổi."""
from __future__ import annotations

import copy
import os
import threading
import time

import rclpy
from rclpy.node import Node
from sensor_msgs.msg import BatteryState
from agv_interfaces.msg import BmsState, CommLink, Heartbeat

from agv_bms_can import tabos_protocol as tp
from agv_bms_can.tabos_link import make_link

NAN = float("nan")


class TabosBmsNode(Node):
    def __init__(self) -> None:
        super().__init__("agv_bms_can")
        for name, val in (("transport", "can"), ("can_interface", "can0"), ("serial_port", "/dev/agv_bms"),
                          ("address", 0), ("poll_period_s", 0.5), ("rx_timeout_s", 3.0), ("link_name", "bms_can0"),
                          ("battery_topic", "/battery_state"), ("charge_on_a", 0.5), ("charge_hold_s", 3.0),
                          ("sim_mode", False), ("sim_initial_soc_pct", 82.0)):
            self.declare_parameter(name, val)
        gp = lambda n: self.get_parameter(n).value  # noqa: E731
        self.transport = str(gp("transport"))
        self.period = max(tp.MIN_PERIOD_S, float(gp("poll_period_s")))
        self.rx_timeout_s = float(gp("rx_timeout_s"))
        self.link_name = str(gp("link_name"))
        self.sim_mode = bool(gp("sim_mode"))
        self._sim_soc = float(gp("sim_initial_soc_pct"))
        hold = float(gp("charge_hold_s"))
        self.detector = tp.ChargeDetector(on_a=float(gp("charge_on_a")), on_s=hold, off_s=hold)

        self.bat_pub = self.create_publisher(BatteryState, str(gp("battery_topic")), 10)
        self.bms_pub = self.create_publisher(BmsState, "/agv/bms/state", 10)
        self.link_pub = self.create_publisher(CommLink, "/agv/comm/link", 10)
        self.hb_pub = self.create_publisher(Heartbeat, "/agv/heartbeat/agv_bms_can", 10)

        self._lock = threading.Lock()
        self._snap = tp.TabosReading()
        self._running, self._thread, self._problem = True, None, None
        if self.sim_mode:
            self.transport, self.link = "sim", None
        else:
            self.link = make_link(self.transport, str(gp("can_interface")), str(gp("serial_port")), int(gp("address")))
            self._thread = threading.Thread(target=self._io_loop, daemon=True)
            self._thread.start()
        self.create_timer(0.5, self._publish)
        self.get_logger().info(f"Đọc pin Tabos qua {self.transport} (hỏi mỗi {self.period:g} s)")

    def _io_loop(self) -> None:
        while self._running:
            t0 = time.monotonic()
            try:
                self.link.poll()
            except Exception as exc:                             # lỗi lạ không được làm chết luồng đọc pin
                self.link.problem = f"{type(exc).__name__}: {exc}"
                self.link.errors += 1
                self.link.close()
            with self._lock:
                self._snap = copy.deepcopy(self.link.reading)
            if self.link.problem != self._problem:
                self._problem = self.link.problem
                if self._problem:
                    self.get_logger().warning(f"Pin: {self._problem}")
                else:
                    self.get_logger().info("Pin: đang nhận dữ liệu")
            time.sleep(max(0.05, self.period - (time.monotonic() - t0)))

    def _simulate(self, now: float) -> None:
        self._sim_soc = max(15.0, self._sim_soc - 0.002)
        s = self._sim_soc / 100
        r = self._snap = tp.TabosReading(
            voltage_v=round(23.0 + 5.5 * s, 2), current_a=-4.5, status=0, time_to_empty_min=int(60 * s * 13), soc_pct=int(self._sim_soc),
            soh_pct=100, remaining_ah=round(60 * s, 2), remaining_wh=round(1512 * s, 1), temperature_c=31.5, cycles=12,
            part_number="SIM", cells=7, fw_version=0)
        r.t = {"vi": now, "soc": now, "cap": now}

    def _publish(self) -> None:
        now = time.monotonic()
        stamp = self.get_clock().now().to_msg()
        if self.sim_mode:
            self._simulate(now)
        with self._lock:
            r = self._snap
        age = r.main_age(now)
        online = age is not None and age <= self.rx_timeout_s
        charging = self.detector.update(r.current_a if online else None, now)
        cap_ok = online and now - r.t.get("cap", -1e9) <= 30.0
        f = lambda v, ok=True: NAN if v is None or not ok else float(v)  # noqa: E731
        i = lambda v, ok=True: -1 if v is None or not ok else int(v)     # noqa: E731
        problem = "" if online else ((self.link.problem if self.link else "") or "chưa nhận được số liệu pin")

        if online:                                               # im lặng khi mất pin: battery_monitor báo E007
            b = BatteryState()
            b.header.stamp = stamp
            b.voltage, b.current = f(r.voltage_v), f(r.current_a)
            b.percentage = f(None if r.soc_pct is None else r.soc_pct / 100)
            b.temperature, b.charge = f(r.temperature_c, cap_ok), f(r.remaining_ah, cap_ok)
            b.capacity = b.design_capacity = NAN
            b.present = True
            b.power_supply_status = (BatteryState.POWER_SUPPLY_STATUS_CHARGING if charging
                                     else BatteryState.POWER_SUPPLY_STATUS_DISCHARGING)
            b.power_supply_technology = BatteryState.POWER_SUPPLY_TECHNOLOGY_LION
            self.bat_pub.publish(b)

        m = BmsState()
        m.header.stamp = stamp
        m.online, m.transport, m.detail = online, self.transport, problem
        m.age_s = -1.0 if age is None else float(age)
        if self.link is not None:
            m.rx_count, m.tx_count, m.error_count = self.link.rx, self.link.tx, self.link.errors
        m.voltage_v, m.current_a = f(r.voltage_v, online), f(r.current_a, online)
        m.temperature_c = f(r.temperature_c, cap_ok)
        m.soc_pct, m.soh_pct = i(r.soc_pct, online), i(r.soh_pct, online)
        m.remaining_ah, m.remaining_wh = f(r.remaining_ah, cap_ok), f(r.remaining_wh, cap_ok)
        m.time_to_full_min, m.time_to_empty_min = i(r.time_to_full_min, online), i(r.time_to_empty_min, online)
        m.cycles = i(r.cycles)
        m.charging = charging
        m.status_bits = int(r.status or 0) if online else 0
        m.part_number, m.cells, m.fw_version = r.part_number, i(r.cells), i(r.fw_version)
        self.bms_pub.publish(m)

        k = CommLink()
        k.name, k.protocol = self.link_name, self.transport
        k.state = CommLink.STATE_CONNECTED if online else CommLink.STATE_DISCONNECTED
        k.last_error_code = "" if online else ("E011" if self.link is not None and self.link.bus_off else "E007")
        k.last_rx_age_s = m.age_s
        k.rx_count, k.tx_count, k.error_count = m.rx_count, m.tx_count, m.error_count
        k.latency_ms = -1.0
        k.detail = problem or f"soc={r.soc_pct}, v={r.voltage_v}"
        self.link_pub.publish(k)

        h = Heartbeat()
        h.header.stamp = stamp
        h.node = "agv_bms_can"
        h.state = Heartbeat.STATE_OK if online else Heartbeat.STATE_DEGRADED
        h.detail = "online" if online else "bms_timeout"
        self.hb_pub.publish(h)

    def destroy_node(self):
        self._running = False
        if self._thread is not None:
            self._thread.join(timeout=1.0)
        if self.link is not None:
            self.link.close()
        return super().destroy_node()


def main(args=None) -> None:
    from rclpy.executors import ExternalShutdownException
    rclpy.init(args=args)
    node = TabosBmsNode()
    if os.environ.get("AGV_BMS_CHILD"):                          # 5.4.1: HMI mở; HMI đóng hoặc chết thì tự thoát, nhả cổng
        parent = os.getppid()

        def watch():
            if os.getppid() != parent:
                raise SystemExit(0)
        node.create_timer(1.0, watch)
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, SystemExit, ExternalShutdownException):
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == "__main__":
    main()
