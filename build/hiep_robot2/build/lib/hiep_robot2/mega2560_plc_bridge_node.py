#!/usr/bin/env python3
"""ROS 2 <-> Mega2560 PLC (RS232, protocol v0.6.0 + CRC-8/SMBUS) cho Thái Bình Dương AMRA."""
from __future__ import annotations

import json
import threading
import time
from typing import Optional

import rclpy
from rclpy.node import Node
from std_msgs.msg import Bool, String
from agv_interfaces.msg import CommLink, ErrorEvent, Heartbeat, PioState, PlcIoState, PlcCmdResult, PlcState

import serial
import serial.tools.list_ports

from .plc_cmd_queue import PendingCommand as _PendingCommand, PlcCommandQueue, advance_sequence, initial_sequence
from .plc_io_protocol import (
    PLC_DEVICE_ID,
    PROTOCOL_VERSION,
    PlcAck,
    PlcLinkStatus,
    PlcStatus,
    append_crc,
    encode_aux_command,
    encode_horn_command,
    encode_conveyor_command,
    encode_discover,
    encode_fork_command,
    encode_light_command,
    encode_poll,
    encode_stop_all,
    parse_ack,
    parse_comm_event,
    parse_device_identity,
    parse_fork_status,
    parse_link_status,
    parse_raw_io,
    parse_plc_status,
    strip_and_verify_crc,
)

# Bitmask PIO ánh xạ qua IO/AUX của mạch Mega2560
PIO_IN_ES_OK = 1 << 0
PIO_IN_HO_AVBL = 1 << 1
PIO_IN_L_REQ = 1 << 2
PIO_IN_U_REQ = 1 << 3
PIO_IN_READY = 1 << 4

PIO_OUT_TR_REQ = 1 << 0
PIO_OUT_BUSY = 1 << 1
PIO_OUT_COMPT = 1 << 2

_NON_RETRYABLE_NACKS = frozenset({
    "BAD_FORMAT", "BAD_SEQUENCE", "BAD_FIELD_COUNT", "BAD_CONVEYOR_ID",
    "BAD_MODE", "BAD_SPEED", "BAD_DURATION", "BAD_MASK", "BAD_DIRECTION",
    "UNKNOWN_COMMAND", "STALE_SEQUENCE", "SAFETY_ACTIVE", "DESTINATION_OCCUPIED",
    "START_INTERLOCKED", "FORK_DISABLED", "AUX_DISABLED", "LINE_TOO_LONG",
})


class Mega2560PlcBridgeNode(Node):
    """Node cầu nối duy nhất giữa ROS 2 và mạch PLC Arduino Mega2560 qua cổng RS232."""

    def __init__(self) -> None:
        super().__init__("mega2560_plc_bridge")

        # Cấu hình RS232 & giao thức v0.6.0
        self.declare_parameter("serial_port", "/dev/agv_plc_rs232")
        self.declare_parameter("baudrate", 115200)
        self.declare_parameter("serial_timeout", 0.03)
        self.declare_parameter("auto_detect_serial", False)
        self.declare_parameter("probe_timeout", 0.6)
        self.declare_parameter("dtr_reset_wait_s", 0.0)
        self.declare_parameter("expected_device_id", PLC_DEVICE_ID)
        self.declare_parameter("preferred_usb_serial", "")
        self.declare_parameter("reconnect_period", 2.0)
        self.declare_parameter("telemetry_timeout", 1.0)
        self.declare_parameter("poll_period", 0.05)
        self.declare_parameter("response_timeout", 0.15)
        self.declare_parameter("command_retries", 3)
        self.declare_parameter("command_max_age_s", 1.0)      # 4.28.3: lệnh thường quá tuổi này thì bỏ
        self.declare_parameter("require_crc", True)
        self.declare_parameter("sim_mode", False)

        # ROS topics chuẩn (tương thích cả agv_hmi lẫn kiến trúc mới Tầng 1/2)
        self.declare_parameter("conveyor_cmd_topic", "/conveyor_cmd")
        self.declare_parameter("light_cmd_topic", "/light_cmd")
        self.declare_parameter("stop_all_topic", "/plc/stop_all")
        self.declare_parameter("sensor_states_topic", "/sensor_states")
        self.declare_parameter("conveyor_cargo_topic", "/conveyor_cargo")
        self.declare_parameter("conveyor_status_topic", "/conveyor_status")
        self.declare_parameter("bumper_states_topic", "/bumper_states")
        self.declare_parameter("emergency_stop_topic", "/agv/estop_hw")
        self.declare_parameter("start_button_topic", "/start_button")
        self.declare_parameter("stop_button_topic", "/stop_button")
        self.declare_parameter("plc_status_topic", "/plc_status")
        self.declare_parameter("plc_connection_topic", "/plc_connection_status")
        self.declare_parameter("signal_light_states_topic", "/signal_light_states")
        self.declare_parameter("plc_io_state_topic", "/agv/plc/io_state")
        self.declare_parameter("pio_state_topic", "/agv/pio/state")
        self.declare_parameter("pio_cmd_topic", "/agv/pio/cmd")
        self.declare_parameter("fork_mm_per_count", 1.0)
        self.declare_parameter("fork_height_offset_mm", 0.0)

        gp = lambda name: self.get_parameter(name).value  # noqa: E731
        self.serial_port = str(gp("serial_port"))
        self.baudrate = int(gp("baudrate"))
        self.serial_timeout = max(0.01, float(gp("serial_timeout")))
        self.auto_detect_serial = bool(gp("auto_detect_serial"))
        self.probe_timeout = max(0.2, float(gp("probe_timeout")))
        self.dtr_reset_wait_s = max(0.0, float(gp("dtr_reset_wait_s")))
        self.expected_device_id = str(gp("expected_device_id"))
        self.preferred_usb_serial = str(gp("preferred_usb_serial")).strip()
        self.reconnect_period = max(0.5, float(gp("reconnect_period")))
        self.telemetry_timeout = max(0.4, float(gp("telemetry_timeout")))
        self.poll_period = max(0.05, float(gp("poll_period")))
        self.response_timeout = max(0.05, float(gp("response_timeout")))
        self.command_retries = max(1, int(gp("command_retries")))
        self.require_crc = bool(gp("require_crc"))
        self.sim_mode = bool(gp("sim_mode"))

        self.fork_mm_per_count = float(gp("fork_mm_per_count"))
        self.fork_height_offset_mm = float(gp("fork_height_offset_mm"))

        # ROS Subscriptions
        self.create_subscription(String, str(gp("conveyor_cmd_topic")), self._conveyor_cmd_callback, 20)
        self.create_subscription(String, str(gp("light_cmd_topic")), self._light_cmd_callback, 10)
        self.create_subscription(Bool, str(gp("stop_all_topic")), self._stop_all_callback, 10)
        self.create_subscription(String, "/fork_hw_cmd", self._fork_cmd_callback, 10)
        self.create_subscription(String, str(gp("pio_cmd_topic")), self._pio_cmd_callback, 10)

        # ROS Publishers (HMI / Safety / Diagnostics / MQTT / OPC UA)
        self.fork_state_pub = self.create_publisher(String, "/fork_hw_state", 10)
        self.sensor_pub = self.create_publisher(String, str(gp("sensor_states_topic")), 20)
        self.cargo_pub = self.create_publisher(String, str(gp("conveyor_cargo_topic")), 10)
        self.conveyor_status_pub = self.create_publisher(String, str(gp("conveyor_status_topic")), 10)
        self.bumper_pub = self.create_publisher(String, str(gp("bumper_states_topic")), 10)
        self.emg_pub = self.create_publisher(Bool, str(gp("emergency_stop_topic")), 10)
        self.start_pub = self.create_publisher(Bool, str(gp("start_button_topic")), 10)
        self.stop_pub = self.create_publisher(Bool, str(gp("stop_button_topic")), 10)
        self.plc_status_pub = self.create_publisher(String, str(gp("plc_status_topic")), 10)
        self.connection_pub = self.create_publisher(String, str(gp("plc_connection_topic")), 10)
        self.light_states_pub = self.create_publisher(String, str(gp("signal_light_states_topic")), 10)

        # Publishers chuẩn kiến trúc Tầng 2
        self.plc_io_pub = self.create_publisher(PlcIoState, str(gp("plc_io_state_topic")), 10)
        self.plc_state_pub = self.create_publisher(PlcState, "/agv/plc/state", 10)             # 4.29
        self.cmd_result_pub = self.create_publisher(PlcCmdResult, "/agv/plc/cmd_result", 20)   # 4.29
        self.pio_state_pub = self.create_publisher(PioState, str(gp("pio_state_topic")), 10)
        self.link_pub = self.create_publisher(CommLink, "/agv/comm/link", 10)
        self.err_pub = self.create_publisher(ErrorEvent, "/agv/errors/report", 20)
        self.hb_pub = self.create_publisher(Heartbeat, "/agv/heartbeat/mega2560_plc_bridge", 10)

        self._serial: Optional[serial.Serial] = None
        self._serial_lock = threading.Lock()
        self._connect_lock = threading.Lock()
        self._cmd_event = threading.Event()
        self._cmd_queue = PlcCommandQueue(max_age_s=max(0.2, float(gp("command_max_age_s"))), on_drop=self._on_cmd_dropped)

        self._active_port: Optional[str] = None
        self._firmware_version: str = ""
        self._last_connect_attempt = 0.0
        self._last_status_monotonic: Optional[float] = None
        self._running = True
        self._was_online: Optional[bool] = None
        self._tx_sequence = initial_sequence()          # 4.28.3: theo giờ (ms), không bị STALE sau khi khởi động lại
        self._seq_lock = threading.Lock()

        self._last_status: Optional[PlcStatus] = None
        self._last_link_status: Optional[PlcLinkStatus] = None
        self._last_raw = None                          # 4.29: PlcRawIo (fw >= 0.7.0)
        self._rtt_ms = -1.0
        self._refresh_tick = 0
        self._health_tick = 0
        self._consecutive_poll_failures = 0

        self._rx_count = 0
        self._tx_count = 0
        self._host_crc_errors = 0
        self._host_nack_count = 0
        self._last_nack = ""
        self._host_retries = 0

        self._pio_out_mask = 0
        self._pio_sent_mask: Optional[int] = 0         # None = PLC có thể đang khác -> phải gửi lại
        self._sim_led_mask = 0
        self._last_bumper_err: Optional[bool] = None
        self._last_bumper_report_t = 0.0

        if not self.sim_mode:
            self._io_thread = threading.Thread(target=self._serial_io_loop, daemon=True)
            self._io_thread.start()
        self.create_timer(0.2, self._health_timer_callback)

        self.get_logger().info(
            f"Mega2560 PLC RS232 bridge ready (v{PROTOCOL_VERSION}, sim={self.sim_mode}): "
            f"port={'AUTO' if self.auto_detect_serial else self.serial_port}, {self.baudrate} baud, "
            f"estop={gp('emergency_stop_topic')}"
        )

    # ------------------------------------------------------------------
    # Sequence & command queue
    # ------------------------------------------------------------------
    def _next_sequence(self) -> int:
        with self._seq_lock:
            self._tx_sequence = advance_sequence(self._tx_sequence)
            return self._tx_sequence

    def _enqueue_command(self, seq: int, cmd: str, frame: bytes, description: str, priority: bool = False,
                         target: str = "") -> None:
        if self.sim_mode:
            self._tx_count += 1
            return
        item = _PendingCommand(seq=seq, cmd=cmd, frame=frame, description=description, priority=priority,
                               target=target or cmd)
        ser = self._serial
        self._cmd_queue.push(item, connected=ser is not None and ser.is_open)
        self._cmd_event.set()

    def _pop_command(self) -> Optional[_PendingCommand]:
        return self._cmd_queue.pop()

    def _report_result(self, item: _PendingCommand, ok: bool, reason: str = "") -> None:
        """4.29: báo kết quả từng lệnh cho HMI / executive (trước đây chỉ ghi log)."""
        m = PlcCmdResult()
        m.stamp = self.get_clock().now().to_msg()
        m.command, m.description, m.ok, m.reason = item.cmd, item.description, bool(ok), "" if ok else (reason or "NO_REPLY")
        m.latency_ms = float(max(0.0, time.monotonic() - item.t_queued) * 1000.0) if item.t_queued else -1.0
        self.cmd_result_pub.publish(m)

    def _on_cmd_dropped(self, item: _PendingCommand, why: str) -> None:
        self._report_result(item, False, {"mất kết nối PLC": "LINK_LOST", "hàng đợi đầy": "QUEUE_FULL",
                                          "bị lệnh dừng thay thế": "REPLACED_BY_STOP"}.get(
                                              why, "EXPIRED" if why.startswith("quá") else "NO_REPLY"))
        if item.cmd == "AUX":
            self._pio_sent_mask = None                 # để lần gửi PIO sau không bị coi là trùng
        self.get_logger().warning(f"Bỏ lệnh PLC {item.cmd} ({item.description}): {why}")

    # ------------------------------------------------------------------
    # ROS -> PLC callbacks
    # ------------------------------------------------------------------
    def _conveyor_cmd_callback(self, msg: String) -> None:
        try:
            payload = json.loads(msg.data)
        except Exception as exc:
            self.get_logger().warning(f"Invalid /conveyor_cmd JSON: {exc}")
            return

        if "type" in payload and "conveyor_id" not in payload:
            aux_type = str(payload.get("type", "")).lower().strip()
            if aux_type == "buzzer":
                # 4.29: còi có chân riêng (Y11) và tự tắt; trước đây dùng chung bit với PIO TR_REQ
                on = bool(payload.get("on", payload.get("state", True)))
                ms = int(float(payload.get("duration", 0.5)) * 1000) if on else 0
                seq = self._next_sequence()
                self._enqueue_command(seq, "HORN", encode_horn_command(seq, ms), f"còi {ms} ms")
                return
            if aux_type == "io" and "mask" in payload:
                mask = int(payload["mask"]) & 0x0F
                seq = self._next_sequence()
                self._enqueue_command(seq, "AUX", encode_aux_command(seq, mask), f"aux_mask={mask}")
                return
            return

        try:
            conveyor_id = int(payload["conveyor_id"])
            raw_mode = str(payload.get("mode", "stop")).lower().strip()
            # Tương thích cả receive/send/stop lẫn load/unload
            mode = {"load": "receive", "unload": "send"}.get(raw_mode, raw_mode)
            speed = int(payload.get("speed", 0))
            duration = float(payload.get("duration", 0.0))
            seq = self._next_sequence()
            frame = encode_conveyor_command(seq, conveyor_id, mode, speed, duration)
        except (KeyError, TypeError, ValueError) as exc:
            self.get_logger().warning(f"Invalid conveyor command {payload!r}: {exc}")
            return

        desc = f"conveyor {conveyor_id}: mode={mode}, speed={max(0, min(100, speed))}%, dur={max(0.0, duration):.1f}s"
        self._enqueue_command(seq, "CV", frame, desc, priority=(mode == "stop"),
                              target=f"CV{conveyor_id}")

    def _fork_cmd_callback(self, msg: String) -> None:
        try:
            payload = json.loads(msg.data)
            direction = str(payload.get("dir", "S"))
            speed = int(payload.get("speed", 0))
            seq = self._next_sequence()
            frame = encode_fork_command(seq, direction, speed)
        except Exception as exc:
            self.get_logger().warning(f"Invalid /fork_hw_cmd payload: {exc}")
            return

        is_stop = direction.upper().startswith("S")
        self._enqueue_command(seq, "FORK", frame, f"fork dir={direction} speed={speed}%", priority=is_stop)

    def _light_cmd_callback(self, msg: String) -> None:
        try:
            payload = json.loads(msg.data)
            if "mask" in payload:
                mask = int(payload["mask"]) & 0x0F
            else:
                mask = 0
                for bit, name in enumerate(("left_1", "left_2", "right_1", "right_2")):
                    if bool(payload.get(name, False)):
                        mask |= 1 << bit
            self._sim_led_mask = mask
            seq = self._next_sequence()
            frame = encode_light_command(seq, mask)
        except Exception as exc:
            self.get_logger().warning(f"Invalid /light_cmd payload: {exc}")
            return
        self._enqueue_command(seq, "LED", frame, f"led mask=0x{mask:X}")

    def _pio_cmd_callback(self, msg: String) -> None:
        try:
            d = json.loads(msg.data)
        except ValueError:
            return
        mask = 0
        if d.get("tr_req"):
            mask |= PIO_OUT_TR_REQ
        if d.get("busy"):
            mask |= PIO_OUT_BUSY
        if d.get("compt"):
            mask |= PIO_OUT_COMPT
        if mask == self._pio_sent_mask and not self.sim_mode:
            return
        self._pio_out_mask = self._pio_sent_mask = mask
        seq = self._next_sequence()
        self._enqueue_command(seq, "AUX", encode_aux_command(seq, mask), f"pio_out=0x{mask:X}")

    def _stop_all_callback(self, msg: Bool) -> None:
        if not bool(msg.data):
            return
        self._pio_out_mask = self._pio_sent_mask = 0
        seq = self._next_sequence()
        self._enqueue_command(seq, "STOPALL", encode_stop_all(seq), "STOPALL", priority=True, target="ALL")

    # ------------------------------------------------------------------
    # RS232 connection (ưu tiên cổng cố định /dev/agv_plc_rs232)
    # ------------------------------------------------------------------
    def _candidate_ports(self):
        ports = list(serial.tools.list_ports.comports())

        def score(port):
            sn = (port.serial_number or "").strip()
            text = f"{port.description or ''} {port.manufacturer or ''} {port.product or ''} {port.hwid or ''}".lower()
            value = 0
            if self.preferred_usb_serial and sn == self.preferred_usb_serial:
                value += 1000
            if any(k in text for k in ("rs232", "ftdi", "ft232", "pl2303", "cp210")):
                value += 180
            if "mega" in text or "arduino" in text:
                value += 200
            if any(k in text for k in ("ch340", "ch341", "wch", "atmega16u2")):
                value += 100
            return value

        return sorted(ports, key=score, reverse=True)

    def _probe_port(self, device: str) -> Optional[serial.Serial]:
        candidate = None
        try:
            candidate = serial.Serial(
                device, self.baudrate, timeout=self.serial_timeout, write_timeout=0.2, exclusive=True
            )
            if self.dtr_reset_wait_s > 0:
                time.sleep(min(self.dtr_reset_wait_s, 1.5))
            candidate.reset_input_buffer()
            per_attempt = max(0.15, self.probe_timeout / 2.0)
            for _ in range(2):
                if not self._running:
                    break
                candidate.write(encode_discover(self._next_sequence()))
                candidate.flush()
                deadline = time.monotonic() + per_attempt
                while self._running and time.monotonic() < deadline:
                    raw = candidate.readline()
                    if not raw:
                        continue
                    line = raw.decode("ascii", errors="ignore").strip()
                    identity = parse_device_identity(line, require_crc=self.require_crc)
                    if identity and identity[0] == self.expected_device_id:
                        self._firmware_version = identity[1]
                        self.get_logger().info(f"Detected {identity[0]} fw {identity[1]} on {device}")
                        return candidate
                    if parse_plc_status(line, require_crc=self.require_crc) is not None:
                        return candidate
        except (serial.SerialException, OSError):
            pass
        if candidate is not None:
            try:
                candidate.close()
            except Exception:
                pass
        return None

    def _try_connect(self, force: bool = False) -> None:
        now = time.monotonic()
        if not force and (now - self._last_connect_attempt) < self.reconnect_period:
            return
        if not self._connect_lock.acquire(blocking=False):
            return
        try:
            self._last_connect_attempt = now
            with self._serial_lock:
                if self._serial is not None and self._serial.is_open:
                    return

            if self.auto_detect_serial:
                for port in self._candidate_ports():
                    if not self._running:
                        return
                    candidate = self._probe_port(port.device)
                    if candidate is None:
                        continue
                    with self._serial_lock:
                        self._serial = candidate
                        self._active_port = port.device
                    self._consecutive_poll_failures = 0
                    self.get_logger().info(f"Connected Mega2560 PLC (RS232) on {port.device}")
                    return
            else:
                candidate = serial.Serial(
                    self.serial_port, self.baudrate, timeout=self.serial_timeout, write_timeout=0.2, exclusive=True
                )
                if self.dtr_reset_wait_s > 0:
                    time.sleep(self.dtr_reset_wait_s)
                candidate.reset_input_buffer()
                try:
                    self._say_hello(candidate)
                except (serial.SerialException, OSError):
                    candidate.close()                  # mở exclusive: không đóng thì lần nối sau không mở được
                    raise
                with self._serial_lock:
                    self._serial = candidate
                    self._active_port = self.serial_port
                self._consecutive_poll_failures = 0
                self.get_logger().info(f"Connected Mega2560 PLC (RS232) on {self.serial_port}")
        except (serial.SerialException, OSError) as exc:
            self.get_logger().warning(f"PLC RS232 unavailable ({self.serial_port}): {exc}")
        finally:
            self._connect_lock.release()

    def _say_hello(self, ser: serial.Serial) -> None:
        """4.28.3: DISCOVER khi vừa mở cổng — đọc phiên bản firmware; fw >= 0.6.2 đặt lại số thứ tự. Không bắt buộc."""
        ser.write(encode_discover(self._next_sequence()))
        ser.flush()
        deadline = time.monotonic() + 0.3
        while self._running and time.monotonic() < deadline:
            raw = ser.readline()
            identity = parse_device_identity(raw.decode("ascii", errors="ignore").strip(),
                                             require_crc=self.require_crc) if raw else None
            if identity:
                self._firmware_version = identity[1]
                self.get_logger().info(f"PLC {identity[0]} firmware {identity[1]}")
                return
        self.get_logger().warning("PLC không trả lời DISCOVER; tiếp tục bằng POLL")

    def _disconnect(self, reason: str = "") -> None:
        with self._serial_lock:
            ser = self._serial
            self._serial = None
            self._active_port = None
        if ser is not None:
            try:
                ser.close()
            except Exception:
                pass
        self._last_status_monotonic = None
        self._consecutive_poll_failures = 0
        self._cmd_queue.link_lost()                    # 4.28.3: không chạy lại lệnh cũ khi có cổng lại
        self._pio_sent_mask = None
        self._last_raw = None
        if reason:
            self.get_logger().warning(reason)

    # ------------------------------------------------------------------
    # RS232 request/response transaction engine (protocol v0.6.0)
    # ------------------------------------------------------------------
    def _dispatch_rx_line(self, line: str) -> tuple[Optional[PlcAck], Optional[PlcLinkStatus], Optional[tuple[str, str]]]:
        payload, crc_ok = strip_and_verify_crc(line, require_crc=self.require_crc)
        if not crc_ok or payload is None:
            self._host_crc_errors += 1
            self.get_logger().warning(f"PLC RS232 RX CRC error (#{self._host_crc_errors}): {line!r}")
            return None, None, None

        self._rx_count += 1
        ack = parse_ack(line, require_crc=self.require_crc)
        if ack is not None:
            if not ack.ok:
                self._host_nack_count += 1
            return ack, None, None

        status = parse_plc_status(line, require_crc=self.require_crc)
        if status is not None:
            self._last_status_monotonic = time.monotonic()
            self._handle_status(status)
            return None, None, None

        fork = parse_fork_status(line, require_crc=self.require_crc)
        if fork is not None:
            self._handle_fork_status(fork)
            return None, None, None

        lstat = parse_link_status(line, require_crc=self.require_crc)
        if lstat is not None:
            self._last_link_status = lstat
            self._publish_plc_state(True, time.monotonic())        # LSTAT là dòng cuối của một lượt POLL
            return None, lstat, None

        raw = parse_raw_io(line, require_crc=self.require_crc)
        if raw is not None:
            self._last_raw = raw
            return None, None, None

        identity = parse_device_identity(line, require_crc=self.require_crc)
        if identity is not None:
            self._firmware_version = identity[1]
            return None, None, identity

        comm = parse_comm_event(line, require_crc=self.require_crc)
        if comm is not None:
            self.get_logger().info(f"PLC link event: {comm[0]} at {comm[1]} ms")
        return None, None, None

    def _run_transaction(
        self, ser: serial.Serial, frame: bytes, expected_seq: int, expected_cmd: str, expect_lstat: bool = False
    ) -> tuple[Optional[PlcAck], bool]:
        ser.reset_input_buffer()
        t_sent = time.monotonic()
        ser.write(frame)
        ser.flush()
        self._tx_count += 1

        ack: Optional[PlcAck] = None
        got_lstat = False
        deadline = time.monotonic() + self.response_timeout

        while self._running and time.monotonic() < deadline:
            raw = ser.readline()
            if not raw:
                continue
            line = raw.decode("ascii", errors="ignore").strip()
            if not line:
                continue
            rx_ack, rx_lstat, _ = self._dispatch_rx_line(line)
            if rx_ack is not None:
                if (rx_ack.sequence == expected_seq and rx_ack.command == expected_cmd) or (
                    not rx_ack.ok and rx_ack.detail == "BAD_CRC"
                ):
                    ack = rx_ack
                    if expected_cmd == "POLL":
                        self._rtt_ms = (time.monotonic() - t_sent) * 1000.0
                    if not rx_ack.ok or not expect_lstat:
                        return ack, True
            if rx_lstat is not None:
                got_lstat = True
                if expect_lstat and ack is not None:
                    return ack, True

        return ack, (ack is not None and (not expect_lstat or got_lstat))

    @staticmethod
    def _resequence_command(item: _PendingCommand, new_seq: int) -> _PendingCommand:
        payload = item.frame.decode("ascii").strip().rsplit("*", 1)[0]
        parts = payload.split(",")
        parts[1] = str(int(new_seq))
        return _PendingCommand(new_seq, item.cmd, append_crc(",".join(parts)), item.description, item.priority,
                               item.target, item.t_queued)

    def _send_with_retries(self, ser: serial.Serial, item: _PendingCommand, allow_recovery: bool = True) -> bool:
        for attempt in range(1, self.command_retries + 1):
            ack, completed = self._run_transaction(ser, item.frame, item.seq, item.cmd, expect_lstat=False)
            if ack is not None:
                self._last_nack = "" if ack.ok else ack.detail
                if ack.ok:
                    if item.cmd in ("CV", "STOPALL"):
                        self.get_logger().info(f"PLC ACK {item.cmd} ({item.description}): {ack.detail}")
                    return True
                if ack.detail == "LINK_DOWN" and allow_recovery:
                    if self._do_poll(ser):
                        rebuilt = self._resequence_command(item, self._next_sequence())
                        return self._send_with_retries(ser, rebuilt, allow_recovery=False)
                    return False
                if ack.detail in _NON_RETRYABLE_NACKS:
                    self.get_logger().warning(f"PLC NACK {item.cmd} seq={item.seq}: {ack.detail}")
                    return False
            if attempt < self.command_retries:
                self._host_retries += 1
        return False

    def _send_item(self, ser: serial.Serial, item: _PendingCommand) -> bool:
        """Gửi một lệnh từ hàng đợi. False = PLC không trả lời (lệnh dừng / đèn được giữ lại để gửi tiếp).

        Số thứ tự cấp lại ngay trước khi gửi: lệnh dừng chen ngang hoặc POLL xen giữa không làm lệnh sau bị STALE.
        """
        self._last_nack = ""
        fresh = self._resequence_command(item, self._next_sequence())
        try:
            ok = self._send_with_retries(ser, fresh)
        except (serial.SerialException, OSError):
            self._cmd_queue.restore(item)
            raise
        if ok or self._last_nack in _NON_RETRYABLE_NACKS:
            self._report_result(item, ok, self._last_nack)
            if not ok and item.cmd == "AUX":
                self._pio_sent_mask = None
            return True
        self._cmd_queue.restore(item)
        if not item.priority and item.cmd != "LED":
            self._on_cmd_dropped(item, f"PLC không nhận sau {self.command_retries} lần gửi")
        return False

    def _do_poll(self, ser: serial.Serial) -> bool:
        seq = self._next_sequence()
        ack, completed = self._run_transaction(ser, encode_poll(seq), seq, "POLL", expect_lstat=True)
        if ack is not None and ack.ok and completed:
            self._consecutive_poll_failures = 0
            return True
        self._consecutive_poll_failures += 1
        return False

    def _serial_io_loop(self) -> None:
        next_poll = 0.0
        while self._running:
            with self._serial_lock:
                ser = self._serial
            if ser is None or not ser.is_open:
                self._try_connect()
                self._cmd_event.wait(timeout=0.05)
                self._cmd_event.clear()
                continue
            try:
                processed = False
                for _ in range(4):
                    item = self._pop_command()
                    if item is None:
                        break
                    processed = True
                    if not self._send_item(ser, item):
                        break                          # đường truyền đang lỗi: để POLL kiểm tra lại liên kết
                now = time.monotonic()
                if now >= next_poll:
                    next_poll = now + self.poll_period
                    self._do_poll(ser)
                elif not processed:
                    self._cmd_event.wait(timeout=max(0.005, min(0.02, next_poll - now)))
                    self._cmd_event.clear()
            except (serial.SerialException, OSError) as exc:
                self._disconnect(f"PLC RS232 I/O failed: {exc}")
            except Exception as exc:
                self.get_logger().warning(f"PLC RS232 loop error: {exc}")

    # ------------------------------------------------------------------
    # PLC -> ROS publishers
    # ------------------------------------------------------------------
    def _publish_json(self, publisher, payload: dict) -> None:
        publisher.publish(String(data=json.dumps(payload, separators=(",", ":"))))

    def _handle_fork_status(self, st: dict) -> None:
        raw_counts = st["height_counts"]
        mm = -1.0 if raw_counts < 0 else (raw_counts * self.fork_mm_per_count + self.fork_height_offset_mm)
        self._publish_json(self.fork_state_pub, {
            "height_mm": round(mm, 1), "top": st["top"], "bottom": st["bottom"],
            "moving": st["moving"], "fault": st["fault"],
        })

    def _handle_status(self, status: PlcStatus) -> None:
        previous = self._last_status
        self._last_status = status

        for sid in range(1, 9):
            state = status.sensor(sid)
            if previous is None or state != previous.sensor(sid):
                self._publish_json(self.sensor_pub, {"sensor_id": sid, "state": state})

        for cid in range(1, 5):
            cargo = status.cargo(cid)
            if previous is None or cargo != previous.cargo(cid):
                self._publish_json(self.cargo_pub, {"belt_id": cid, "has_cargo": cargo})
            changed = previous is None or any((
                status.running(cid) != previous.running(cid),
                status.fault(cid) != previous.fault(cid),
                status.mode_name(cid) != previous.mode_name(cid),
            ))
            if changed:
                self._publish_json(self.conveyor_status_pub, {
                    "conveyor_id": cid, "mode": status.mode_name(cid),
                    "running": status.running(cid), "fault": status.fault(cid),
                    "sensor_a": status.sensor((cid - 1) * 2 + 1),
                    "sensor_b": status.sensor((cid - 1) * 2 + 2), "has_cargo": cargo,
                })

        for side in ("left", "right"):
            state = status.bumper(side)
            if previous is None or state != previous.bumper(side):
                self._publish_json(self.bumper_pub, {"side": side, "triggered": state})

        # Round-robin refresh cho HMI
        self._refresh_tick = (self._refresh_tick + 1) & 0x7FFFFFFF
        rs = (self._refresh_tick % 8) + 1
        self._publish_json(self.sensor_pub, {"sensor_id": rs, "state": status.sensor(rs)})
        rb = (self._refresh_tick % 4) + 1
        self._publish_json(self.cargo_pub, {"belt_id": rb, "has_cargo": status.cargo(rb)})
        rside = ("left", "right")[self._refresh_tick % 2]
        self._publish_json(self.bumper_pub, {"side": rside, "triggered": status.bumper(rside)})

        self.emg_pub.publish(Bool(data=status.emergency_stop))
        if previous is None or status.start_button != previous.start_button or (self._refresh_tick % 5 == 0):
            self.start_pub.publish(Bool(data=status.start_button))
        if previous is None or status.stop_button != previous.stop_button or (self._refresh_tick % 5 == 0):
            self.stop_pub.publish(Bool(data=status.stop_button))

        if previous is None or status.led_mask != previous.led_mask:
            self._publish_json(self.light_states_pub, {
                "left_1": bool(status.led_mask & 0x01), "left_2": bool(status.led_mask & 0x02),
                "right_1": bool(status.led_mask & 0x04), "right_2": bool(status.led_mask & 0x08),
                "mask": status.led_mask,
            })

        lstat = self._last_link_status
        self._publish_json(self.plc_status_pub, {
            "online": True, "port": self._active_port or ("sim" if self.sim_mode else ""),
            "protocol_version": self._firmware_version or PROTOCOL_VERSION,
            "uptime_ms": status.uptime_ms, "sensor_mask": status.sensor_mask,
            "bumper_mask": status.bumper_mask, "emergency_stop": status.emergency_stop,
            "start_button": status.start_button, "stop_button": status.stop_button,
            "cargo_mask": status.cargo_mask, "running_mask": status.running_mask,
            "fault_mask": status.fault_mask, "led_mask": status.led_mask,
            "comm_online": lstat.online if lstat is not None else True,
            "plc_nack_count": lstat.nack_count if lstat is not None else 0,
            "plc_crc_errors": lstat.crc_error_count if lstat is not None else 0,
            "host_crc_errors": self._host_crc_errors, "host_nack_count": self._host_nack_count,
            "host_retries": self._host_retries,
        })

    def _publish_plc_state(self, online: bool, now: float) -> None:
        """4.29: một bản tin có kiểu, đủ mọi thứ về PLC. Các topic cũ giữ nguyên."""
        m = PlcState()
        m.header.stamp = self.get_clock().now().to_msg()
        st, lk, raw = self._last_status, self._last_link_status, self._last_raw
        m.online = bool(online)
        m.port = str(self._active_port or ("sim" if self.sim_mode else self.serial_port))
        m.firmware = self._firmware_version
        m.age_s = -1.0 if self._last_status_monotonic is None else float(now - self._last_status_monotonic)
        m.rtt_ms = float(self._rtt_ms)
        m.rx_count, m.tx_count = self._rx_count, self._tx_count
        m.crc_errors_host, m.nack_count = self._host_crc_errors, self._host_nack_count
        m.crc_errors_plc = int(lk.crc_error_count) if lk else 0
        m.retry_count, m.dropped_count = self._host_retries, self._cmd_queue.dropped
        if online and st is not None:
            m.uptime_ms = int(st.uptime_ms) & 0xFFFFFFFF
            m.estop, m.stop_button, m.start_button = st.emergency_stop, st.stop_button, st.start_button
            m.bumper_left, m.bumper_right = st.bumper("left"), st.bumper("right")
            m.sensor_mask, m.cargo_mask = st.sensor_mask & 0xFF, st.cargo_mask & 0x0F
            m.running_mask, m.fault_mask, m.tower_light_mask = st.running_mask, st.fault_mask, st.led_mask
            m.conveyor_mode = [int(x) for x in st.modes]
            if raw is not None:
                m.raw_valid, m.x_mask, m.y_mask = True, raw.x_mask, raw.y_mask
                m.charge_contact, m.relay_fault, m.horn = raw.charge_contact, raw.relay_fault, raw.horn
        self.plc_state_pub.publish(m)

    def _publish_edge_interfaces(self, online: bool, now: float) -> None:
        stamp = self.get_clock().now().to_msg()
        st = self._last_status

        estop_hw = bool(st.emergency_stop) if (online and st) else False
        bmpr_l = bool(st.bumper("left")) if (online and st) else False
        bmpr_r = bool(st.bumper("right")) if (online and st) else False
        cargo_any = bool(st.cargo_mask) if (online and st) else False

        # 1. PlcIoState chuẩn cho agv_comm_mqtt & chẩn đoán
        io = PlcIoState()
        io.header.stamp = stamp
        io.online = online
        io.estop_hw = estop_hw
        io.start_button = bool(st.start_button) if (online and st) else False
        io.stop_button = bool(st.stop_button) if (online and st) else False
        io.bumper_left = bmpr_l
        io.bumper_right = bmpr_r
        io.cargo_present = cargo_any
        io.tower_light_mask = int(st.led_mask) if (online and st) else 0
        # 4.29: bit 8 = tiếp xúc trạm sạc (X20) — khớp contact_bit mặc định của executive / HMI
        contact = bool(online and self._last_raw and self._last_raw.charge_contact)
        io.sensor_mask = (int(st.sensor_mask) if (online and st) else 0) | (0x100 if contact else 0)

        if self.sim_mode:
            pio_in = PIO_IN_ES_OK | PIO_IN_HO_AVBL | PIO_IN_L_REQ
            if self._pio_out_mask & PIO_OUT_TR_REQ:
                pio_in |= PIO_IN_READY
        else:
            # Khi chưa đấu mạch quang PIO rời, ES_OK gắn cứng theo trạng thái an toàn E-stop & PLC online
            pio_in = (PIO_IN_ES_OK | PIO_IN_HO_AVBL) if (online and not estop_hw) else 0
        io.pio_in_mask = pio_in
        io.pio_out_mask = self._pio_out_mask
        self.plc_io_pub.publish(io)

        # 2. PioState cho agv_conveyor_opcua
        pio = PioState()
        pio.header.stamp = stamp
        pio.valid = online
        pio.es_ok = bool(pio_in & PIO_IN_ES_OK) if online else False
        pio.ho_avbl = bool(pio_in & PIO_IN_HO_AVBL) if online else False
        pio.l_req = bool(pio_in & PIO_IN_L_REQ) if online else False
        pio.u_req = bool(pio_in & PIO_IN_U_REQ) if online else False
        pio.ready = bool(pio_in & PIO_IN_READY) if online else False
        pio.tr_req = bool(self._pio_out_mask & PIO_OUT_TR_REQ)
        pio.busy = bool(self._pio_out_mask & PIO_OUT_BUSY)
        pio.compt = bool(self._pio_out_mask & PIO_OUT_COMPT)
        pio.detail = "ok" if online else "plc_rs232_offline"
        self.pio_state_pub.publish(pio)

        # 3. Báo lỗi E021 khi kích hoạt bumper (lặp định kỳ mỗi 5s)
        bumper_any = online and (bmpr_l or bmpr_r)
        if bumper_any != self._last_bumper_err or (now - self._last_bumper_report_t >= 5.0):
            if self._last_bumper_err is not None or bumper_any:
                ev = ErrorEvent()
                ev.stamp = stamp
                ev.code, ev.source = "E021", "mega2560_plc_bridge"
                ev.state = ErrorEvent.STATE_RAISED if bumper_any else ErrorEvent.STATE_CLEARED
                ev.detail = f"bumper left={bmpr_l}, right={bmpr_r}" if bumper_any else ""
                self.err_pub.publish(ev)
            self._last_bumper_err = bumper_any
            self._last_bumper_report_t = now

        # 4. CommLink (name="plc_rs232" khớp comm_rules.yaml -> E020) & Heartbeat (1 Hz)
        if self._health_tick == 0:
            link = CommLink()
            link.name = "plc_rs232"
            link.protocol = "rs232"
            link.state = CommLink.STATE_CONNECTED if online else CommLink.STATE_DISCONNECTED
            link.last_rx_age_s = -1.0 if self._last_status_monotonic is None else float(now - self._last_status_monotonic)
            link.rx_count = self._rx_count
            link.tx_count = self._tx_count
            link.error_count = self._host_crc_errors + self._host_nack_count
            link.latency_ms = -1.0
            link.last_error_code = "" if online else "E020"
            link.detail = f"port={self._active_port or self.serial_port}"
            self.link_pub.publish(link)

            hb = Heartbeat()
            hb.header.stamp = stamp
            hb.node = "mega2560_plc_bridge"
            hb.state = Heartbeat.STATE_OK if online else Heartbeat.STATE_DEGRADED
            hb.detail = "online" if online else "offline"
            self.hb_pub.publish(hb)

    def _health_timer_callback(self) -> None:
        now = time.monotonic()
        if self.sim_mode:
            self._last_status_monotonic = now
            self._rx_count += 1
            sim_status = PlcStatus(
                sequence=self._rx_count, uptime_ms=int(now * 1000) & 0x7FFFFFFF,
                sensor_mask=0, bumper_mask=0, emergency_stop=False, start_button=False,
                stop_button=False, cargo_mask=0, running_mask=0, fault_mask=0,
                led_mask=self._sim_led_mask, modes=(0, 0, 0, 0),
            )
            self._handle_status(sim_status)
            online = True
        else:
            online = (
                self._serial is not None
                and self._last_status_monotonic is not None
                and (now - self._last_status_monotonic) <= self.telemetry_timeout
            )

        self._health_tick = (self._health_tick + 1) % 5
        if online != self._was_online or self._health_tick == 0:
            self.connection_pub.publish(String(data="online" if online else "offline"))
        if online != self._was_online:
            self._was_online = online
            if online:
                self.get_logger().info("Mega2560 PLC (RS232) online")
            else:
                self.get_logger().warning("Mega2560 PLC (RS232) offline")

        self._publish_edge_interfaces(online, now)
        if self.sim_mode or not online:
            self._publish_plc_state(online, now)

        if not self.sim_mode and self._serial is not None and not online:
            stale = (
                self._last_status_monotonic is not None
                and (now - self._last_status_monotonic) > max(2.0, self.telemetry_timeout * 2.0)
            )
            if stale or self._consecutive_poll_failures >= 15:
                self._disconnect("Mega2560 PLC RS232 telemetry timeout; reconnecting")

    def destroy_node(self):
        self._running = False
        self._cmd_event.set()
        if hasattr(self, "_io_thread") and self._io_thread.is_alive():
            self._io_thread.join(timeout=1.0)
        with self._serial_lock:
            ser = self._serial
        if ser is not None and ser.is_open:
            try:
                ser.write(encode_stop_all(self._next_sequence()))
                ser.flush()
            except Exception:
                pass
        self._disconnect()
        return super().destroy_node()


def main(args=None):
    rclpy.init(args=args)
    node = Mega2560PlcBridgeNode()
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