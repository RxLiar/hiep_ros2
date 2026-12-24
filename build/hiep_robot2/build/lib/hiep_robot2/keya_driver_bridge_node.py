#!/usr/bin/env python3
"""ROS 2 bridge cho driver servo KEYA KYDAS — Thái Bình Dương AMRA.

4.33 (theo tài liệu KYDAS-S2A V2.3 của KYDAS4402A):
  * RS485 dùng khung riêng (ID + checksum); bus nửa song công nên lệnh và câu hỏi được xếp lượt, không gửi đè lên câu trả lời.
  * Một motor báo lỗi, hoặc mất truyền thông khi đang chạy -> tắt CẢ HAI motor và chốt lại, người vận hành phải bật lại.
  * Chưa khai báo gear_ratio thì không cho bật motor.
"""
from __future__ import annotations

import json
import math
import threading
import time
from typing import Optional

import rclpy
from geometry_msgs.msg import Twist
from nav_msgs.msg import Odometry
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from std_msgs.msg import Bool, String
from std_srvs.srv import SetBool
from agv_interfaces.msg import CommLink, Heartbeat, WheelState

import serial

from . import keya_protocol as K


class KeyaDriverBridgeNode(Node):
    def __init__(self) -> None:
        super().__init__("keya_driver_bridge")

        self.declare_parameter("serial_port", "/dev/keya_driver")
        self.declare_parameter("baudrate", 115200)
        self.declare_parameter("serial_timeout", 0.03)
        self.declare_parameter("reconnect_period", 2.0)
        self.declare_parameter("telemetry_timeout", 0.7)
        self.declare_parameter("transport", "rs485")
        self.declare_parameter("rs485_echo_filter", False)   # tự nhận nếu bộ chuyển có dội lệnh; đặt true để ép
        self.declare_parameter("rs485_id", 1)                # tham số 0018 của driver
        self.declare_parameter("reply_timeout", 0.012)       # RS485: chờ câu trả lời tối đa bao lâu trước khi gửi khung kế

        self.declare_parameter("command_rate", 40.0)
        self.declare_parameter("command_timeout", 0.25)
        self.declare_parameter("max_linear_speed", 1.0)
        self.declare_parameter("max_angular_speed", 1.0)
        self.declare_parameter("max_wheel_speed", 1.2)
        self.declare_parameter("arm_on_start", False)
        self.declare_parameter("estop_topic", "/agv/estop_hw")
        self.declare_parameter("encoder_jump_speed_limit", 3.3)
        self.declare_parameter("current_scale_a_per_unit", 1.0)

        self.declare_parameter("wheel_radius", 0.10)
        self.declare_parameter("wheel_separation", 0.50)
        self.declare_parameter("gear_ratio", 0.0)            # 0 = chưa khai báo: không cho bật motor
        self.declare_parameter("rated_speed_rpm", 1500.0)
        self.declare_parameter("encoder_counts_per_motor_rev", 10000.0)
        self.declare_parameter("motor1_command_sign", 1.0)
        self.declare_parameter("motor2_command_sign", 1.0)
        self.declare_parameter("motor1_encoder_sign", 1.0)
        self.declare_parameter("motor2_encoder_sign", 1.0)

        self.declare_parameter("cmd_vel_topic", "/cmd_vel_safe")
        self.declare_parameter("wheel_odom_topic", "/wheel/odom")
        self.declare_parameter("odom_alias_topic", "/odom")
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

        self.cmd_vel_topic = str(gp("cmd_vel_topic"))
        self.wheel_odom_topic = str(gp("wheel_odom_topic"))
        self.odom_frame = str(gp("odom_frame"))
        self.base_frame = str(gp("base_frame"))

        if self.transport not in ("rs232", "rs485"):
            raise ValueError("transport must be 'rs232' or 'rs485'")
        self.codec = K.Codec(self.transport, int(gp("rs485_id")))
        self.reply_timeout = float(gp("reply_timeout"))
        self.wheel_limit = self.max_wheel_speed
        if self.gear_ratio > 0.0:       # 100 % lệnh = tốc độ định mức motor: vượt thì hai bánh bị cắt khác nhau, xe đi sai cung
            self.wheel_limit = min(self.max_wheel_speed,
                                   0.98 * K.max_wheel_speed_mps(self.rated_speed_rpm, self.gear_ratio, self.wheel_radius))

        self.cmd_sub = self.create_subscription(Twist, self.cmd_vel_topic, self._cmd_vel_callback, 10)
        self.odom_pub = self.create_publisher(Odometry, self.wheel_odom_topic, 20)
        # 4.32: EKF, safety_monitor, executive, docking đều nghe /odom (như Gazebo phát). Chỉ phát /wheel/odom thì trên xe thật
        # EKF không có tốc độ bánh và docking báo "chưa có /odom".
        alias = str(gp("odom_alias_topic")).strip()
        self.odom_alias_pub = (self.create_publisher(Odometry, alias, 20)
                               if alias and alias != self.wheel_odom_topic else None)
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
        self._motor_temp: list = [None, None]
        self._raw_fault = (0, 0)
        self._trip = ""                       # lý do node tự tắt motor; xoá khi bật lại được
        self._armed_at = time.monotonic()
        self._comm_bad = 0
        self._replied = threading.Event(); self._replied.set()
        self._reply_deadline = 0.0
        self._query_sent_ros = None
        self._echo_code: Optional[int] = None
        self._slot = 0
        self._last_speed_1 = 0
        self._last_speed_2 = 0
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

        self.create_timer(0.5 / self.command_rate, self._bus_timer)     # lượt chẵn: lệnh, lượt lẻ: hỏi
        self.create_timer(0.2, self._health_timer)

        self.get_logger().info(
            f"KEYA bridge ready on {self.serial_port} ({self.transport} @ {self.baudrate}), gear_ratio={self.gear_ratio}, "
            f"wheel limit {self.wheel_limit:.2f} m/s; "
            f"cmd={self.cmd_vel_topic}, estop={self.estop_topic}, wheel_state={gp('wheel_state_topic')}"
        )

    def _cmd_vel_callback(self, msg: Twist) -> None:
        vx = max(-self.max_linear_speed, min(self.max_linear_speed, float(msg.linear.x)))
        wz = max(-self.max_angular_speed, min(self.max_angular_speed, float(msg.angular.z)))
        with self._state_lock:
            self._target_vx = vx
            self._target_wz = wz
            self._last_cmd_monotonic = time.monotonic()

    def _why_not_enable(self) -> str:
        if self._estop_active:
            return "Emergency stop is active - release it before enabling motors"
        if self.gear_ratio <= 0.0:
            return "Chưa khai báo tỉ số truyền (drive.gear_ratio) / gear_ratio is not set"
        if not self._online():
            return "Driver KEYA không trả lời / KEYA driver is not answering"
        bad = [K.fault_text(c & ~K.COMM_BITS) for c in self._raw_fault]
        if any(bad):
            return f"KEYA fault: motor1 [{bad[0] or '-'}], motor2 [{bad[1] or '-'}]"
        return ""

    def _enable_callback(self, request: SetBool.Request, response: SetBool.Response):
        why = self._why_not_enable() if request.data else ""
        if why:
            response.success = False
            response.message = why
            self._publish_robot_status("error", response.message)
            return response
        if request.data and not self._armed:
            self._armed_at, self._comm_bad, self._trip = time.monotonic(), 0, ""
        self._armed = bool(request.data)
        if not self._armed:
            self._write_frame(self.codec.disable())
        response.success = True
        response.message = "KEYA motor output enabled" if self._armed else "KEYA motor output disabled"
        self._publish_robot_status("ok", response.message)
        return response

    def _trip_off(self, why: str) -> None:
        """Tắt cả hai motor. Chỉ tắt bánh hỏng thì bánh kia làm xe quay ngoắt."""
        if not self._armed:
            return
        self._armed, self._trip = False, why
        self._write_frame(self.codec.disable())
        self.get_logger().error(f"KEYA: tắt cả hai motor: {why}")
        self._publish_robot_status("error", why)

    def _estop_callback(self, msg: Bool) -> None:
        active = bool(msg.data)
        if active and not self._estop_active:
            self._estop_active = True
            self._armed = False
            self._write_frame(self.codec.disable())
            self.get_logger().warning("Hardware E-stop active: KEYA output disabled")
            self._publish_robot_status("error", "Emergency stop active - motors disabled")
        elif not active and self._estop_active:
            self._estop_active = False
            self.get_logger().info("Hardware E-stop released: motors stay disabled until /motor_enable")

    def _bus_timer(self) -> None:
        self._slot = (self._slot + 1) % 32
        if self._slot % 2 == 0:
            self._command_timer()
            return
        q = self._slot // 2                    # 40 lượt hỏi/s: encoder 20 Hz, lỗi 10 Hz, bốn mục còn lại 2,5 Hz mỗi mục
        if q % 2 == 0:
            code = K.QUERY_ENCODER
        elif q % 4 == 1:
            code = K.QUERY_FAULT
        else:
            code = (K.QUERY_SPEED, K.QUERY_CURRENT, K.QUERY_VOLTAGE, K.QUERY_TEMPERATURE)[(q // 4) % 4]
        self._write_frame(self.codec.query(code), expect=code)

    def _command_timer(self) -> None:
        now = time.monotonic()
        with self._state_lock:
            stale = self._last_cmd_monotonic is None or (now - self._last_cmd_monotonic) > self.command_timeout
            vx = 0.0 if stale else self._target_vx
            wz = 0.0 if stale else self._target_wz

        if not self._armed:
            self._write_frame(self.codec.disable())
            return

        left_mps = vx - 0.5 * self.wheel_separation * wz
        right_mps = vx + 0.5 * self.wheel_separation * wz
        peak = max(abs(left_mps), abs(right_mps))
        if peak > self.wheel_limit and peak > 0.0:
            scale = self.wheel_limit / peak
            left_mps *= scale
            right_mps *= scale

        m1_rpm = (left_mps / (2.0 * math.pi * self.wheel_radius)) * 60.0 * self.gear_ratio * self.motor1_command_sign
        m2_rpm = (right_mps / (2.0 * math.pi * self.wheel_radius)) * 60.0 * self.gear_ratio * self.motor2_command_sign
        c1 = K.speed_rpm_to_command(m1_rpm, self.rated_speed_rpm)
        c2 = K.speed_rpm_to_command(m2_rpm, self.rated_speed_rpm)
        self._write_frame(self.codec.speed(c1, c2, 0x03))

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
                self.codec.reset()
                self._replied.set()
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

    def _write_frame(self, frame: bytes, expect: Optional[int] = None) -> None:
        if self._serial is None or not self._serial.is_open:
            self._try_connect()
            return
        if self.codec.rs485 and not self._replied.is_set():     # bus nửa song công: đừng nói đè lên câu trả lời
            self._replied.wait(max(0.0, self._reply_deadline - time.monotonic()))
        try:
            if expect is not None:
                self._replied.clear()
                self._echo_code = expect if (self.rs485_echo_filter or self.codec.echo_seen) else None
                self._reply_deadline = time.monotonic() + self.reply_timeout + 2 * 12 * 10.0 / self.baudrate
                if expect == K.QUERY_ENCODER:
                    self._query_sent_ros = self.get_clock().now()
            with self._serial_lock:
                if self._serial is not None and self._serial.is_open:
                    self._serial.write(frame)
                    self._tx_count += 1
        except (serial.SerialException, serial.SerialTimeoutException, OSError) as exc:
            self._disconnect(f"KEYA serial write failed: {exc}")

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
                chunk = ser.read(1)
                if not chunk:
                    self.codec.reset()          # im lặng quá lâu: khung dở dang là rác
                    continue
                chunk += ser.read(ser.in_waiting or 0)
                for reply in self.codec.feed(chunk):
                    if self._echo_code == reply.code and K.is_zero(reply):
                        self._echo_code = None  # bộ chuyển RS485 dội lại câu hỏi, câu trả lời thật tới sau
                        continue
                    self._last_rx_monotonic = time.monotonic()
                    self._rx_count += 1
                    self._handle_reply(reply)
                    if reply.code >= 0:
                        self._replied.set()
            except (serial.SerialException, OSError, TypeError) as exc:     # TypeError: cổng bị đóng giữa lúc đọc
                self._disconnect(f"KEYA serial read failed: {exc}")
                time.sleep(0.1)
            except Exception as exc:
                self.get_logger().error(f"KEYA reader error: {exc}")
                time.sleep(0.05)

    def _handle_reply(self, r: K.Reply) -> None:
        if r.code == K.QUERY_ENCODER:
            self._process_encoder(*K.decode_encoder(r))
        elif r.code == K.QUERY_SPEED:
            self._last_speed_1, self._last_speed_2 = K.decode_pair(r)
        elif r.code == K.QUERY_CURRENT:
            i1, i2 = K.decode_pair(r)
            self._last_current_1, self._last_current_2 = round(i1 * self.current_scale, 2), round(i2 * self.current_scale, 2)
        elif r.code == K.QUERY_FAULT:
            self._on_fault(*K.decode_fault(r))
        elif r.code == K.QUERY_VOLTAGE:
            self._last_voltage = int(r.data[0])
        elif r.code == K.QUERY_TEMPERATURE:
            self._last_temperature, a, b = K.decode_temperature(r, self.codec.rs485)
            self._motor_temp = [a, b]

    def _on_fault(self, f1: int, f2: int) -> None:
        self._raw_fault = (f1, f2)
        hide = 0 if self._armed else K.COMM_BITS         # motor đang tắt: cờ "mất truyền thông" không phải lỗi
        self._last_fault_1, self._last_fault_2 = K.real_faults(f1) & ~hide, K.real_faults(f2) & ~hide
        if not self._armed:
            return
        both = self._last_fault_1 | self._last_fault_2
        # "mất truyền thông" và "chưa enable" còn sót lại ngay sau khi bật là bình thường; còn mãi thì là lỗi
        late = time.monotonic() - self._armed_at > 0.5 and (both & K.COMM_BITS or (f1 | f2) & K.DISABLED_BIT)
        self._comm_bad = self._comm_bad + 1 if late else 0
        if both & ~K.COMM_BITS or self._comm_bad >= 3:
            t = [K.fault_text(f) or ("not enabled" if f & K.DISABLED_BIT else "-") for f in (f1, f2)]
            self._trip_off(f"KEYA fault: motor1 [{t[0]}], motor2 [{t[1]}]")

    @staticmethod
    def _int32_delta(current: int, previous: int) -> int:
        diff = (int(current) - int(previous)) & 0xFFFFFFFF
        return diff - 0x100000000 if (diff & 0x80000000) else diff

    def _process_encoder(self, raw1: int, raw2: int) -> None:
        e1 = int(round(raw1 * self.motor1_encoder_sign))
        e2 = int(round(raw2 * self.motor2_encoder_sign))
        self.encoder_pub.publish(String(data=f"{e1},{e2}"))

        if self.gear_ratio <= 0.0:
            return
        now_ros = self._query_sent_ros or self.get_clock().now()     # driver chốt số đếm lúc nhận câu hỏi, không phải lúc PC đọc xong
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
        if self.odom_alias_pub is not None:
            self.odom_alias_pub.publish(odom)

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
        drv = float(self._last_temperature) if self._last_temperature is not None else float("nan")
        ws.left_temperature_c, ws.right_temperature_c = (drv if t is None else float(t) for t in self._motor_temp)
        ws.left_fault_code = int(self._last_fault_1) & 0xFFFF
        ws.right_fault_code = int(self._last_fault_2) & 0xFFFF
        ws.enabled = bool(self._armed)
        self.wheel_state_pub.publish(ws)

    def _online(self) -> bool:
        return (self._serial is not None and self._serial.is_open and self._last_rx_monotonic is not None
                and (time.monotonic() - self._last_rx_monotonic) <= self.telemetry_timeout)

    def _health_timer(self) -> None:
        now = time.monotonic()
        stamp = self.get_clock().now().to_msg()
        online = self._online()
        if self._armed and not online and now - self._armed_at > self.telemetry_timeout:
            self._trip_off("Mất truyền thông với driver KEYA / KEYA link lost")   # có lại dây thì xe không tự chạy tiếp
        self.connection_pub.publish(String(data="online" if online else "offline"))
        self.driver_diag_pub.publish(String(data=json.dumps({
            "online": online, "armed": self._armed, "estop": self._estop_active,
            "speed_rpm": [self._last_speed_1, self._last_speed_2],
            "current_a": [self._last_current_1, self._last_current_2],
            "fault": [self._last_fault_1, self._last_fault_2],      # không tính cờ "disabled"
            "fault_text": [K.fault_text(self._last_fault_1), K.fault_text(self._last_fault_2)],
            "trip": self._trip, "gear_ratio": self.gear_ratio, "limit_mps": round(self.wheel_limit, 3),
            "motor_temp_c": self._motor_temp, "bad_bytes": self.codec.bad,
            "voltage_v": self._last_voltage, "temperature_c": self._last_temperature,
        }, separators=(",", ":"))))

        if self._estop_active:
            self._publish_robot_status("error", "Emergency stop active - motors disabled")
        elif not online:
            self._publish_robot_status("warn", "KEYA driver communication offline")
        elif self._trip:
            self._publish_robot_status("error", self._trip)
        elif (self._last_fault_1 | self._last_fault_2) & ~K.COMM_BITS:
            self._publish_robot_status("error", "KEYA fault: motor1 [%s], motor2 [%s]" % (
                K.fault_text(self._last_fault_1) or "-", K.fault_text(self._last_fault_2) or "-"))
        elif self.gear_ratio <= 0.0:
            self._publish_robot_status("warn", "Chưa khai báo drive.gear_ratio / gear_ratio is not set")
        elif not self._armed:
            self._publish_robot_status("warn", "KEYA motor output disabled")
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
            self._write_frame(self.codec.disable())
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
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == "__main__":
    main()