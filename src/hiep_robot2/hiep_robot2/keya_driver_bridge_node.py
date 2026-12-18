#!/usr/bin/env python3
"""ROS 2 bridge cho driver servo KEYA KYDAS — Thái Bình Dương AMRA."""
from __future__ import annotations

import json
import math
import threading
import time
from typing import Optional

import rclpy
from geometry_msgs.msg import Twist
from nav_msgs.msg import Odometry
from rclpy.node import Node
from std_msgs.msg import Bool, String
from std_srvs.srv import SetBool
from agv_interfaces.msg import CommLink, Heartbeat, WheelState

import serial

from .keya_protocol import (
    FRAME_LEN,
    HEARTBEAT_START,
    QUERY_CURRENT,
    QUERY_ENCODER,
    QUERY_FAULT,
    QUERY_SPEED,
    QUERY_START,
    QUERY_TEMPERATURE,
    QUERY_VOLTAGE,
    build_disable_frame,
    build_query_frame,
    build_speed_frame,
    parse_current_response,
    parse_encoder_response,
    parse_fault_response,
    parse_speed_response,
    parse_temperature_response,
    parse_voltage_response,
    speed_rpm_to_command,
)


class KeyaDriverBridgeNode(Node):
    def __init__(self) -> None:
        super().__init__("keya_driver_bridge")

        self.declare_parameter("serial_port", "/dev/keya_driver")
        self.declare_parameter("baudrate", 115200)
        self.declare_parameter("serial_timeout", 0.03)
        self.declare_parameter("reconnect_period", 2.0)
        self.declare_parameter("telemetry_timeout", 0.7)
        self.declare_parameter("transport", "rs485")
        self.declare_parameter("rs485_echo_filter", False)

        self.declare_parameter("command_rate", 40.0)
        self.declare_parameter("command_timeout", 0.25)
        self.declare_parameter("max_linear_speed", 1.0)
        self.declare_parameter("max_angular_speed", 1.0)
        self.declare_parameter("max_wheel_speed", 1.2)
        self.declare_parameter("arm_on_start", False)
        self.declare_parameter("estop_topic", "/agv/estop_hw")
        self.declare_parameter("encoder_jump_speed_limit", 2.0)
        self.declare_parameter("current_scale_a_per_unit", 0.1)

        self.declare_parameter("wheel_radius", 0.10)
        self.declare_parameter("wheel_separation", 0.50)
        self.declare_parameter("gear_ratio", 1.0)
        self.declare_parameter("rated_speed_rpm", 1500.0)
        self.declare_parameter("encoder_counts_per_motor_rev", 10000.0)
        self.declare_parameter("motor1_command_sign", 1.0)
        self.declare_parameter("motor2_command_sign", 1.0)
        self.declare_parameter("motor1_encoder_sign", 1.0)
        self.declare_parameter("motor2_encoder_sign", 1.0)

        self.declare_parameter("encoder_poll_rate", 20.0)
        self.declare_parameter("diagnostic_poll_rate", 5.0)

        self.declare_parameter("cmd_vel_topic", "/cmd_vel_safe")
        self.declare_parameter("wheel_odom_topic", "/wheel/odom")
        self.declare_parameter("wheel_state_topic", "/agv/wheel_state")
        self.declare_parameter("odom_frame", "odom")
        self.declare_parameter("base_frame", "base_footprint")

        gp = lambda name: self.get_parameter(name).value  # noqa: E731
        self.serial_port = str(gp("serial_port"))
        self.baudrate = int(gp("baudrate"))
        self.serial_timeout = float(gp("serial_timeout"))
        self.reconnect_period = float(gp("reconnect_period"))
        self.telemetry_timeout = float(gp("telemetry_timeout"))
        self.transport = str(gp("transport")).lower().strip()
        self.rs485_echo_filter = bool(gp("rs485_echo_filter"))
        self.estop_topic = str(gp("estop_topic")).strip()
        self.encoder_jump_speed_limit = float(gp("encoder_jump_speed_limit"))
        self.current_scale = float(gp("current_scale_a_per_unit"))

        self.command_rate = float(gp("command_rate"))
        self.command_timeout = float(gp("command_timeout"))
        self.max_linear_speed = float(gp("max_linear_speed"))
        self.max_angular_speed = float(gp("max_angular_speed"))
        self.max_wheel_speed = float(gp("max_wheel_speed"))
        self._armed = bool(gp("arm_on_start"))

        self.wheel_radius = float(gp("wheel_radius"))
        self.wheel_separation = float(gp("wheel_separation"))
        self.gear_ratio = float(gp("gear_ratio"))
        self.rated_speed_rpm = float(gp("rated_speed_rpm"))
        self.encoder_counts_per_motor_rev = float(gp("encoder_counts_per_motor_rev"))
        self.motor1_command_sign = float(gp("motor1_command_sign"))
        self.motor2_command_sign = float(gp("motor2_command_sign"))
        self.motor1_encoder_sign = float(gp("motor1_encoder_sign"))
        self.motor2_encoder_sign = float(gp("motor2_encoder_sign"))

        self.encoder_poll_rate = float(gp("encoder_poll_rate"))
        self.diagnostic_poll_rate = float(gp("diagnostic_poll_rate"))
        self.cmd_vel_topic = str(gp("cmd_vel_topic"))
        self.wheel_odom_topic = str(gp("wheel_odom_topic"))
        self.odom_frame = str(gp("odom_frame"))
        self.base_frame = str(gp("base_frame"))

        if self.transport not in ("rs232", "rs485"):
            raise ValueError("transport must be 'rs232' or 'rs485'")

        self.cmd_sub = self.create_subscription(Twist, self.cmd_vel_topic, self._cmd_vel_callback, 10)
        self.odom_pub = self.create_publisher(Odometry, self.wheel_odom_topic, 20)
        self.wheel_state_pub = self.create_publisher(WheelState, str(gp("wheel_state_topic")), 20)
        self.connection_pub = self.create_publisher(String, "/connection_status", 10)
        self.robot_status_pub = self.create_publisher(String, "/robot_status", 10)
        self.moving_pub = self.create_publisher(Bool, "/agv_status", 10)
        self.encoder_pub = self.create_publisher(String, "/encoder_data", 10)
        self.driver_diag_pub = self.create_publisher(String, "/keya_driver_status", 10)
        self.link_pub = self.create_publisher(CommLink, "/agv/comm/link", 10)
        self.hb_pub = self.create_publisher(Heartbeat, "/agv/heartbeat/keya_driver_bridge", 10)
        self.enable_srv = self.create_service(SetBool, "/motor_enable", self._enable_callback)
        if self.estop_topic:
            self.create_subscription(Bool, self.estop_topic, self._estop_callback, 10)

        self._state_lock = threading.Lock()
        self._serial_lock = threading.Lock()
        self._serial: Optional[serial.Serial] = None
        self._running = True
        self._last_connect_attempt = 0.0
        self._last_rx_monotonic: Optional[float] = None
        self._last_cmd_monotonic: Optional[float] = None
        self._target_vx = 0.0
        self._target_wz = 0.0

        self._last_fault_1 = 0
        self._last_fault_2 = 0
        self._last_current_1 = 0.0
        self._last_current_2 = 0.0
        self._last_voltage: Optional[int] = None
        self._last_temperature: Optional[int] = None
        self._last_speed_1 = 0
        self._last_speed_2 = 0
        self._diag_query_index = 0
        self._estop_active = False

        self._rx_count = 0
        self._tx_count = 0
        self._err_count = 0
        self._health_tick = 0

        self._x = 0.0
        self._y = 0.0
        self._yaw = 0.0
        self._pos_l_rad = 0.0
        self._pos_r_rad = 0.0
        self._vel_l_rps = 0.0
        self._vel_r_rps = 0.0
        self._prev_enc1: Optional[int] = None
        self._prev_enc2: Optional[int] = None
        self._last_odom_ros_time = None

        self._try_connect(force=True)
        self._reader_thread = threading.Thread(target=self._reader_loop, daemon=True)
        self._reader_thread.start()

        self.create_timer(1.0 / self.command_rate, self._command_timer)
        self.create_timer(1.0 / self.encoder_poll_rate, self._encoder_poll_timer)
        if self.diagnostic_poll_rate > 0.0:
            self.create_timer(1.0 / self.diagnostic_poll_rate, self._diagnostic_poll_timer)
        self.create_timer(0.2, self._health_timer)

        self.get_logger().info(
            f"KEYA bridge ready on {self.serial_port} ({self.transport} @ {self.baudrate}); "
            f"cmd={self.cmd_vel_topic}, estop={self.estop_topic}, wheel_state={gp('wheel_state_topic')}"
        )

    def _cmd_vel_callback(self, msg: Twist) -> None:
        vx = max(-self.max_linear_speed, min(self.max_linear_speed, float(msg.linear.x)))
        wz = max(-self.max_angular_speed, min(self.max_angular_speed, float(msg.angular.z)))
        with self._state_lock:
            self._target_vx = vx
            self._target_wz = wz
            self._last_cmd_monotonic = time.monotonic()

    def _enable_callback(self, request: SetBool.Request, response: SetBool.Response):
        if request.data and self._estop_active:
            response.success = False
            response.message = "Emergency stop is active - release it before enabling motors"
            self._publish_robot_status("error", response.message)
            return response
        self._armed = bool(request.data)
        if not self._armed:
            self._write_frame(build_disable_frame())
        response.success = True
        response.message = "KEYA motor output enabled" if self._armed else "KEYA motor output disabled"
        self._publish_robot_status("ok", response.message)
        return response

    def _estop_callback(self, msg: Bool) -> None:
        active = bool(msg.data)
        if active and not self._estop_active:
            self._estop_active = True
            self._armed = False
            self._write_frame(build_disable_frame())
            self.get_logger().warning("Hardware E-stop active: KEYA output disabled")
            self._publish_robot_status("error", "Emergency stop active - motors disabled")
        elif not active and self._estop_active:
            self._estop_active = False
            self.get_logger().info("Hardware E-stop released: motors stay disabled until /motor_enable")

    def _command_timer(self) -> None:
        now = time.monotonic()
        with self._state_lock:
            stale = self._last_cmd_monotonic is None or (now - self._last_cmd_monotonic) > self.command_timeout
            vx = 0.0 if stale else self._target_vx
            wz = 0.0 if stale else self._target_wz

        if not self._armed:
            self._write_frame(build_disable_frame())
            return

        left_mps = vx - 0.5 * self.wheel_separation * wz
        right_mps = vx + 0.5 * self.wheel_separation * wz
        peak = max(abs(left_mps), abs(right_mps))
        if peak > self.max_wheel_speed and peak > 0.0:
            scale = self.max_wheel_speed / peak
            left_mps *= scale
            right_mps *= scale

        m1_rpm = (left_mps / (2.0 * math.pi * self.wheel_radius)) * 60.0 * self.gear_ratio * self.motor1_command_sign
        m2_rpm = (right_mps / (2.0 * math.pi * self.wheel_radius)) * 60.0 * self.gear_ratio * self.motor2_command_sign
        c1 = speed_rpm_to_command(m1_rpm, self.rated_speed_rpm)
        c2 = speed_rpm_to_command(m2_rpm, self.rated_speed_rpm)
        self._write_frame(build_speed_frame(c1, c2, enable_mask=0x03))

    def _try_connect(self, force: bool = False) -> None:
        now = time.monotonic()
        if not force and (now - self._last_connect_attempt) < self.reconnect_period:
            return
        self._last_connect_attempt = now
        with self._serial_lock:
            if self._serial is not None and self._serial.is_open:
                return
            try:
                self._serial = serial.Serial(
                    port=self.serial_port, baudrate=self.baudrate,
                    timeout=self.serial_timeout, write_timeout=self.serial_timeout, exclusive=True,
                )
                self._serial.reset_input_buffer()
                self._serial.reset_output_buffer()
                self._prev_enc1 = self._prev_enc2 = self._last_odom_ros_time = None
                self.get_logger().info(f"Connected to KEYA driver on {self.serial_port} ({self.transport})")
            except (serial.SerialException, OSError) as exc:
                self._serial = None
                self._err_count += 1
                self.get_logger().warning(f"KEYA serial unavailable: {exc}")

    def _disconnect(self, reason: str) -> None:
        with self._serial_lock:
            if self._serial is not None:
                try:
                    self._serial.close()
                except Exception:
                    pass
            self._serial = None
        self._err_count += 1
        self.get_logger().warning(reason)

    def _write_frame(self, frame: bytes) -> None:
        if self._serial is None or not self._serial.is_open:
            self._try_connect()
            return
        try:
            with self._serial_lock:
                if self._serial is not None and self._serial.is_open:
                    self._serial.write(frame)
                    self._tx_count += 1
        except (serial.SerialException, serial.SerialTimeoutException, OSError) as exc:
            self._disconnect(f"KEYA serial write failed: {exc}")

    def _read_exact_after_start(self, ser: serial.Serial, start_byte: int) -> Optional[bytes]:
        data = bytearray((start_byte,))
        deadline = time.monotonic() + max(0.05, self.serial_timeout * 4.0)
        while len(data) < FRAME_LEN and time.monotonic() < deadline:
            chunk = ser.read(FRAME_LEN - len(data))
            if chunk:
                data.extend(chunk)
        return bytes(data) if len(data) == FRAME_LEN else None

    def _reader_loop(self) -> None:
        while self._running and rclpy.ok():
            if self._serial is None or not self._serial.is_open:
                self._try_connect()
                time.sleep(0.05)
                continue
            try:
                with self._serial_lock:
                    ser = self._serial
                if ser is None or not ser.is_open:
                    continue
                first = ser.read(1)
                if not first or first[0] not in (QUERY_START, HEARTBEAT_START):
                    continue
                frame = self._read_exact_after_start(ser, first[0])
                if frame is None:
                    continue
                if self.rs485_echo_filter and frame[0] == QUERY_START and not any(frame[2:]):
                    continue
                self._last_rx_monotonic = time.monotonic()
                self._rx_count += 1
                self._handle_frame(frame)
            except (serial.SerialException, OSError) as exc:
                self._disconnect(f"KEYA serial read failed: {exc}")
                time.sleep(0.1)
            except Exception as exc:
                self.get_logger().error(f"KEYA reader error: {exc}")
                time.sleep(0.05)

    def _encoder_poll_timer(self) -> None:
        self._write_frame(build_query_frame(QUERY_ENCODER))

    def _diagnostic_poll_timer(self) -> None:
        queries = (QUERY_SPEED, QUERY_CURRENT, QUERY_FAULT, QUERY_VOLTAGE, QUERY_TEMPERATURE)
        self._write_frame(build_query_frame(queries[self._diag_query_index % len(queries)]))
        self._diag_query_index += 1

    def _handle_frame(self, frame: bytes) -> None:
        if frame[0] != QUERY_START:
            return
        code = frame[1]
        try:
            if code == QUERY_ENCODER:
                enc = parse_encoder_response(frame)
                self._process_encoder(enc.motor1_count, enc.motor2_count)
            elif code == QUERY_SPEED:
                sp = parse_speed_response(frame)
                self._last_speed_1, self._last_speed_2 = sp.motor1_rpm, sp.motor2_rpm
            elif code == QUERY_CURRENT:
                cur = parse_current_response(frame)
                self._last_current_1 = round(cur.motor1_raw * self.current_scale, 2)
                self._last_current_2 = round(cur.motor2_raw * self.current_scale, 2)
            elif code == QUERY_FAULT:
                flt = parse_fault_response(frame)
                self._last_fault_1, self._last_fault_2 = flt.motor1_code, flt.motor2_code
                if flt.motor1_code or flt.motor2_code:
                    self._publish_robot_status(
                        "error", f"KEYA fault: motor1=0x{flt.motor1_code:04X}, motor2=0x{flt.motor2_code:04X}"
                    )
            elif code == QUERY_VOLTAGE:
                self._last_voltage = parse_voltage_response(frame)
            elif code == QUERY_TEMPERATURE:
                self._last_temperature = parse_temperature_response(frame)
        except ValueError as exc:
            self._err_count += 1
            self.get_logger().warning(f"Invalid KEYA response: {exc}")

    @staticmethod
    def _int32_delta(current: int, previous: int) -> int:
        diff = (int(current) - int(previous)) & 0xFFFFFFFF
        return diff - 0x100000000 if (diff & 0x80000000) else diff

    def _process_encoder(self, raw1: int, raw2: int) -> None:
        e1 = int(round(raw1 * self.motor1_encoder_sign))
        e2 = int(round(raw2 * self.motor2_encoder_sign))
        self.encoder_pub.publish(String(data=f"{e1},{e2}"))

        now_ros = self.get_clock().now()
        if self._prev_enc1 is None or self._prev_enc2 is None:
            self._prev_enc1, self._prev_enc2, self._last_odom_ros_time = e1, e2, now_ros
            return

        dt = (now_ros - self._last_odom_ros_time).nanoseconds * 1e-9
        self._last_odom_ros_time = now_ros
        if dt <= 0.0 or dt > 1.0:
            self._prev_enc1, self._prev_enc2 = e1, e2
            return

        d1 = self._int32_delta(e1, self._prev_enc1)
        d2 = self._int32_delta(e2, self._prev_enc2)
        self._prev_enc1, self._prev_enc2 = e1, e2

        rad_per_count = (2.0 * math.pi) / (self.encoder_counts_per_motor_rev * self.gear_ratio)
        dl_rad, dr_rad = d1 * rad_per_count, d2 * rad_per_count
        d_left, d_right = dl_rad * self.wheel_radius, dr_rad * self.wheel_radius

        if self.encoder_jump_speed_limit > 0.0 and max(abs(d_left), abs(d_right)) / dt > self.encoder_jump_speed_limit:
            self.get_logger().warning(f"KEYA encoder jump ignored: dL={d_left:.3f}m dR={d_right:.3f}m")
            return

        self._pos_l_rad += dl_rad
        self._pos_r_rad += dr_rad
        self._vel_l_rps = dl_rad / dt
        self._vel_r_rps = dr_rad / dt

        ds = 0.5 * (d_left + d_right)
        d_yaw = (d_right - d_left) / self.wheel_separation
        heading_mid = self._yaw + 0.5 * d_yaw
        self._x += ds * math.cos(heading_mid)
        self._y += ds * math.sin(heading_mid)
        self._yaw = math.atan2(math.sin(self._yaw + d_yaw), math.cos(self._yaw + d_yaw))

        stamp = now_ros.to_msg()
        odom = Odometry()
        odom.header.stamp = stamp
        odom.header.frame_id = self.odom_frame
        odom.child_frame_id = self.base_frame
        odom.pose.pose.position.x = self._x
        odom.pose.pose.position.y = self._y
        odom.pose.pose.orientation.z = math.sin(self._yaw * 0.5)
        odom.pose.pose.orientation.w = math.cos(self._yaw * 0.5)
        odom.twist.twist.linear.x = ds / dt
        odom.twist.twist.angular.z = d_yaw / dt
        odom.pose.covariance[0] = odom.twist.covariance[0] = 0.02
        odom.pose.covariance[7] = odom.twist.covariance[7] = 0.05
        odom.pose.covariance[35] = odom.twist.covariance[35] = 0.05
        self.odom_pub.publish(odom)

        self._publish_wheel_state(stamp)
        self.moving_pub.publish(Bool(data=abs(odom.twist.twist.linear.x) > 0.01 or abs(odom.twist.twist.angular.z) > 0.02))

    def _publish_wheel_state(self, stamp) -> None:
        ws = WheelState()
        ws.header.stamp = stamp
        ws.left_position_rad = self._pos_l_rad
        ws.right_position_rad = self._pos_r_rad
        ws.left_velocity_rad_s = self._vel_l_rps
        ws.right_velocity_rad_s = self._vel_r_rps
        ws.left_current_a = float(self._last_current_1)
        ws.right_current_a = float(self._last_current_2)
        temp = float(self._last_temperature) if self._last_temperature is not None else float("nan")
        ws.left_temperature_c = temp
        ws.right_temperature_c = temp
        ws.left_fault_code = int(self._last_fault_1) & 0xFFFF
        ws.right_fault_code = int(self._last_fault_2) & 0xFFFF
        ws.enabled = bool(self._armed)
        self.wheel_state_pub.publish(ws)

    def _health_timer(self) -> None:
        now = time.monotonic()
        stamp = self.get_clock().now().to_msg()
        online = (
            self._serial is not None
            and self._serial.is_open
            and self._last_rx_monotonic is not None
            and (now - self._last_rx_monotonic) <= self.telemetry_timeout
        )
        self.connection_pub.publish(String(data="online" if online else "offline"))
        self.driver_diag_pub.publish(String(data=json.dumps({
            "online": online, "armed": self._armed, "estop": self._estop_active,
            "speed_rpm": [self._last_speed_1, self._last_speed_2],
            "current_a": [self._last_current_1, self._last_current_2],
            "fault": [self._last_fault_1, self._last_fault_2],
            "voltage_v": self._last_voltage, "temperature_c": self._last_temperature,
        }, separators=(",", ":"))))

        if self._estop_active:
            self._publish_robot_status("error", "Emergency stop active - motors disabled")
        elif not online:
            self._publish_robot_status("warn", "KEYA driver communication offline")
        elif not self._armed:
            self._publish_robot_status("warn", "KEYA motor output disabled")
        elif self._last_fault_1 or self._last_fault_2:
            self._publish_robot_status(
                "error", f"KEYA fault: motor1=0x{self._last_fault_1:04X}, motor2=0x{self._last_fault_2:04X}"
            )
        else:
            self._publish_robot_status("ok", "")

        self._health_tick = (self._health_tick + 1) % 5
        if self._health_tick == 0:
            # Phát WheelState ngay cả khi chưa chạy để error_manager luôn có mã lỗi/dòng điện mới nhất
            self._publish_wheel_state(stamp)

            link = CommLink()
            link.name = "keya"
            link.protocol = self.transport
            link.state = CommLink.STATE_CONNECTED if online else CommLink.STATE_DISCONNECTED
            link.last_rx_age_s = -1.0 if self._last_rx_monotonic is None else float(now - self._last_rx_monotonic)
            link.rx_count = self._rx_count
            link.tx_count = self._tx_count
            link.error_count = self._err_count
            link.latency_ms = -1.0
            link.last_error_code = "" if online else "E009"
            link.detail = f"port={self.serial_port}, armed={self._armed}"
            self.link_pub.publish(link)

            hb = Heartbeat()
            hb.header.stamp = stamp
            hb.node = "keya_driver_bridge"
            hb.state = Heartbeat.STATE_OK if online else Heartbeat.STATE_DEGRADED
            hb.detail = "online" if online else "offline"
            self.hb_pub.publish(hb)

    def _publish_robot_status(self, level: str, message: str) -> None:
        self.robot_status_pub.publish(String(data=json.dumps({"level": level, "message": message}, separators=(",", ":"))))

    def destroy_node(self):
        self._running = False
        self._armed = False
        try:
            self._write_frame(build_disable_frame())
        except Exception:
            pass
        if hasattr(self, "_reader_thread") and self._reader_thread.is_alive():
            self._reader_thread.join(timeout=0.5)
        with self._serial_lock:
            if self._serial is not None:
                try:
                    self._serial.close()
                except Exception:
                    pass
                self._serial = None
        super().destroy_node()


def main(args=None) -> None:
    rclpy.init(args=args)
    node = KeyaDriverBridgeNode()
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