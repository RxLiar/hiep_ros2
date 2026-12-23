"""Unit tests for Mega2560 PLC protocol v0.6.0, RS485 bridge, and SafetyMonitor PLC interlocks."""
import collections
import json
import os
import sys
import tempfile
import time
import types

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, os.path.join(HERE, ".."))
sys.path.insert(0, HERE)

import mock_ros as M
M.install()

# Stub pyserial before importing mega2560_plc_bridge_node
class _SerialException(Exception):
    pass

class _FakeSerialBase:
    pass

serial_mod = types.ModuleType("serial")
serial_mod.Serial = _FakeSerialBase
serial_mod.SerialException = _SerialException
tools_mod = types.ModuleType("serial.tools")
list_ports_mod = types.ModuleType("serial.tools.list_ports")
list_ports_mod.comports = lambda: []
serial_mod.tools = tools_mod
tools_mod.list_ports = list_ports_mod
sys.modules["serial"] = serial_mod
sys.modules["serial.tools"] = tools_mod
sys.modules["serial.tools.list_ports"] = list_ports_mod

import numpy as np
from hiep_robot2.plc_io_protocol import (
    PROTOCOL_VERSION,
    append_crc,
    crc8,
    encode_aux_command,
    encode_conveyor_command,
    encode_discover,
    encode_fork_command,
    encode_heartbeat,
    encode_light_command,
    encode_poll,
    encode_stop_all,
    parse_ack,
    parse_comm_event,
    parse_device_identity,
    parse_fork_status,
    parse_link_status,
    parse_plc_status,
    strip_and_verify_crc,
)
from hiep_robot2.mega2560_plc_bridge_node import Mega2560PlcBridgeNode
from hiep_robot2.safety_monitor_node import SafetyMonitorNode


def test_crc8_and_protocol_codecs():
    # Known CRC-8/SMBUS vector: "123456789" -> 0xF4
    assert crc8(b"123456789") == 0xF4

    frame = encode_conveyor_command(12, 1, "receive", 45, 5.0).decode("ascii")
    assert frame.startswith("CV,12,1,R,45,5000*") and frame.endswith("\n")
    payload, ok = strip_and_verify_crc(frame)
    assert ok and payload == "CV,12,1,R,45,5000"

    # Tampered payload or wrong CRC must fail
    tampered = frame.replace("45", "95")
    assert strip_and_verify_crc(tampered) == (None, False)
    assert strip_and_verify_crc("CV,12,1,R,45,5000") == (None, False)
    assert strip_and_verify_crc("CV,12,1,R,45,5000", require_crc=False) == ("CV,12,1,R,45,5000", True)

    # Parsers
    id_line = append_crc(f"ID,AGV_PLC_MEGA2560,{PROTOCOL_VERSION}").decode("ascii")
    assert parse_device_identity(id_line) == ("AGV_PLC_MEGA2560", PROTOCOL_VERSION)

    ack_line = append_crc("ACK,7,CV,OK").decode("ascii")
    ack = parse_ack(ack_line)
    assert ack is not None and ack.ok and ack.sequence == 7 and ack.command == "CV" and ack.detail == "OK"

    nack_line = append_crc("NACK,8,CV,SAFETY_ACTIVE").decode("ascii")
    nack = parse_ack(nack_line)
    assert nack is not None and (not nack.ok) and nack.detail == "SAFETY_ACTIVE"

    pstat_line = append_crc("PSTAT,3,1500,5,2,1,0,1,3,1,0,9,1,0,0,0").decode("ascii")
    st = parse_plc_status(pstat_line)
    assert st is not None
    assert st.sensor(1) and not st.sensor(2) and st.sensor(3)
    assert not st.bumper("left") and st.bumper("right")
    assert st.emergency_stop and st.stop_button and not st.start_button
    assert st.cargo(1) and st.cargo(2) and not st.cargo(3)
    assert st.running(1) and st.mode_name(1) == "receive"

    lstat_line = append_crc("LSTAT,1500,1,42,10,99,2,1").decode("ascii")
    ls = parse_link_status(lstat_line)
    assert ls is not None and ls.online and ls.crc_error_count == 1 and ls.nack_count == 2

    fstat_line = append_crc("FSTAT,4,-1,0,1,0,0").decode("ascii")
    fs = parse_fork_status(fstat_line)
    assert fs is not None and fs["height_counts"] == -1 and fs["bottom"] and not fs["top"]

    comm_line = append_crc("COMM,ONLINE,1234").decode("ascii")
    assert parse_comm_event(comm_line) == ("ONLINE", 1234)


class FakePlcSerial:
    """In-memory RS485 Mega2560 v0.6.0 slave emulator."""
    def __init__(self, drop_crc_once=False, start_link_down=False):
        self.is_open = True
        self._rx = collections.deque()
        self.tx_log = []
        self.drop_crc_once = drop_crc_once
        self.comm_online = not start_link_down
        self.last_seq = None
        self.last_frame = None
        self.emg = 0
        self.bumper = 0
        self.stop_btn = 0
        self.led_mask = 0
        self.aux_mask = 0
        self.stopped_all_count = 0
        self.cv_exec_count = 0

    def reset_input_buffer(self):
        self._rx.clear()

    def flush(self):
        pass

    def close(self):
        self.is_open = False

    def _emit(self, payload: str):
        self._rx.append(append_crc(payload))

    def write(self, data: bytes):
        line = data.decode("ascii").strip()
        self.tx_log.append(line)

        if self.drop_crc_once and line.startswith("CV,"):
            self.drop_crc_once = False
            self._emit("NACK,0,CRC,BAD_CRC")
            return len(data)

        payload, ok = strip_and_verify_crc(line, require_crc=True)
        if not ok or payload is None:
            self._emit("NACK,0,CRC,BAD_CRC")
            return len(data)

        parts = payload.split(",")
        cmd, seq = parts[0], int(parts[1])

        if cmd == "DISCOVER":
            self._emit(f"ACK,{seq},DISCOVER,OK")
            self._emit(f"ID,AGV_PLC_MEGA2560,{PROTOCOL_VERSION}")
        elif cmd == "POLL":
            self.comm_online = True
            self.last_seq, self.last_frame = seq, payload
            self._emit(f"ACK,{seq},POLL,OK")
            self._emit(f"PSTAT,1,2000,1,{self.bumper},{self.emg},0,{self.stop_btn},1,0,0,{self.led_mask},0,0,0,0")
            self._emit(f"LSTAT,2000,1,10,{seq},5,0,0")
        elif cmd == "STOPALL":
            self.stopped_all_count += 1
            self._emit(f"ACK,{seq},STOPALL,OK")
        elif not self.comm_online:
            self._emit(f"NACK,{seq},{cmd},LINK_DOWN")
        elif cmd == "CV":
            if self.last_seq == seq and self.last_frame == payload:
                self._emit(f"ACK,{seq},CV,DUPLICATE")
            else:
                self.last_seq, self.last_frame = seq, payload
                self.cv_exec_count += 1
                self._emit(f"ACK,{seq},CV,OK")
        elif cmd == "LED":
            self.last_seq, self.last_frame = seq, payload
            self.led_mask = int(parts[2])
            self._emit(f"ACK,{seq},LED,OK")
        elif cmd == "AUX":
            self.last_seq, self.last_frame = seq, payload
            self.aux_mask = int(parts[2])
            self._emit(f"ACK,{seq},AUX,OK")
        return len(data)

    def readline(self):
        return self._rx.popleft() if self._rx else b""


def test_bridge_rs485_transactions_retries_and_stopall():
    # Prevent background thread from opening real serial ports during unit test.
    orig_start = Mega2560PlcBridgeNode.__init__
    node = Mega2560PlcBridgeNode()
    node._running = False
    if node._io_thread.is_alive():
        node._io_thread.join(timeout=1.0)
    node._running = True

    # 1) POLL + BAD_CRC retry with same seq + STOPALL
    fake = FakePlcSerial(drop_crc_once=True)
    node._serial = fake
    node._active_port = "/dev/fake_plc"

    assert node._do_poll(fake) is True
    assert node._last_status is not None and node._last_status.sensor(1)

    node._conveyor_cmd_callback(M.String(json.dumps({"conveyor_id": 1, "mode": "receive", "speed": 40, "duration": 2.0})))
    item = node._pop_command()
    assert item is not None and item.cmd == "CV"
    assert node._send_with_retries(fake, item) is True
    assert fake.cv_exec_count == 1
    assert node._host_retries == 1  # retried once after BAD_CRC

    # 2) LINK_DOWN automatic recovery via POLL + resequenced command
    fake2 = FakePlcSerial(start_link_down=True)
    node._light_cmd_callback(M.String(json.dumps({"mask": 5})))
    led_item = node._pop_command()
    assert node._send_with_retries(fake2, led_item) is True
    assert fake2.led_mask == 5

    # 3) STOPALL priority & execution
    node._stop_all_callback(M.Bool(True))
    stop_item = node._pop_command()
    assert stop_item is not None and stop_item.priority and stop_item.cmd == "STOPALL"
    assert node._send_with_retries(fake2, stop_item) is True
    assert fake2.stopped_all_count == 1

    # 4) 4.29: còi có lệnh riêng HORN (tự tắt); AUX chỉ còn cho PIO / io
    node._conveyor_cmd_callback(M.String(json.dumps({"type": "buzzer", "on": True})))
    horn = node._pop_command()
    assert horn is not None and horn.cmd == "HORN" and b",500*" in horn.frame
    node._conveyor_cmd_callback(M.String(json.dumps({"type": "io", "mask": 1})))
    aux_item = node._pop_command()
    assert aux_item is not None and aux_item.cmd == "AUX"
    assert node._send_with_retries(fake2, aux_item) is True
    assert fake2.aux_mask == 1

    # 5) Health timer reports online then offline
    node._serial = fake
    node._last_status_monotonic = time.monotonic()
    node._health_timer_callback()
    assert node.connection_pub.sent[-1].data == "online"
    node._last_status_monotonic = time.monotonic() - 5.0
    node._health_timer_callback()
    assert node.connection_pub.sent[-1].data == "offline"
    node._running = False


def test_safety_monitor_plc_interlocks():
    d = tempfile.mkdtemp()
    prof = os.path.join(d, "robot_profile.json")
    P = {
        "length_m": 1.8, "width_m": 0.7, "lidar_x_m": 0.9, "lidar_y_m": 0.0,
        "stop": {"front": 0.25, "rear": 0.25, "left": 0.1, "right": 0.1},
        "slow": {"front": 1.0, "rear": 0.6, "left": 0.4, "right": 0.4},
    }
    json.dump({"active": "AGV", "profiles": {"AGV": P}}, open(prof, "w"))

    orig_decl = M.Node.declare_parameter
    def _decl(s, name, val):
        if name == "profile_file":
            val = prof
        elif name == "use_tf":
            val = False
        elif name == "bumper_hold_s":
            val = 0.05
        elif name == "plc_timeout_s":
            val = 0.5
        s._p[name] = val
    M.Node.declare_parameter = _decl
    try:
        n = SafetyMonitorNode()
    finally:
        M.Node.declare_parameter = orig_decl

    def clear_scan():
        s = M.Scan()
        s.header.frame_id = "laser"
        s.angle_min = -np.pi
        s.angle_increment = np.pi / 180
        s.range_min = 0.05
        s.range_max = 20.0
        s.ranges = [15.0] * 360
        return s

    def cmd(lin, ang):
        tw = M.Twist()
        tw.linear.x, tw.angular.z = lin, ang
        n._cmd_cb(tw)

    def out():
        n._tick()
        o = n.out_pub.sent[-1]
        return round(o.linear.x, 3), round(o.angular.z, 3)

    n._scan_cb(clear_scan())
    n._plc_connection_cb(M.String("online"))
    cmd(0.5, 0.1)
    assert n._mode() == "ok" and out() == (0.5, 0.1)

    # 1) Bumper blocks motion and CANNOT be bypassed by engineer LiDAR override
    n._override_cb(M.String(json.dumps({"id": "hmi_teleop", "active": True, "ttl": 1.5})))
    n._bumper_cb(M.String(json.dumps({"side": "left", "triggered": True})))
    assert n._mode() == "bumper" and out() == (0.0, 0.0)
    n._bumper_cb(M.String(json.dumps({"side": "left", "triggered": False})))
    assert n._mode() == "bumper"  # still held during bumper_hold_s
    time.sleep(0.07)
    n._override_cb(M.String(json.dumps({"id": "hmi_teleop", "active": False})))
    assert n._mode() == "ok" and out() == (0.5, 0.1)

    # 2) Physical E-stop and stop button block motion
    n._estop_cb(M.Bool(True))
    assert n._mode() == "estop" and out() == (0.0, 0.0)
    n._estop_cb(M.Bool(False))
    assert n._mode() == "ok" and out() == (0.5, 0.1)

    n._stop_button_cb(M.Bool(True))
    assert n._mode() == "stop_button" and out() == (0.0, 0.0)
    n._stop_button_cb(M.Bool(False))
    assert n._mode() == "ok" and out() == (0.5, 0.1)

    # 3) PLC going offline after being seen online blocks motion
    n._plc_connection_cb(M.String("offline"))
    assert n._mode() == "plc_offline" and out() == (0.0, 0.0)
    n._plc_connection_cb(M.String("online"))
    assert n._mode() == "ok" and out() == (0.5, 0.1)

    # 4) Stale PLC heartbeat (> plc_timeout_s) blocks motion
    n._plc_last_t = time.monotonic() - 1.0
    assert n._mode() == "plc_offline" and out() == (0.0, 0.0)
    n._publish_state()
    st = json.loads(n.state_pub.sent[-1].data)
    assert st["interlock_reason"] == "plc_offline" and st["plc_online"] is False


if __name__ == "__main__":
    test_crc8_and_protocol_codecs()
    test_bridge_rs485_transactions_retries_and_stopall()
    test_safety_monitor_plc_interlocks()
    print("PLC v0.6.0 + SAFETY INTERLOCK TESTS OK")
