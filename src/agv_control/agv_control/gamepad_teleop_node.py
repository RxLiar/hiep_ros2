"""gamepad_teleop_node.py (5.2.0) — lái xe bằng tay cầm PS5 cắm vào máy trên xe (USB hoặc Bluetooth).

    ros2 launch agv_control gamepad.launch.py          (control.launch.py đã tự mở sẵn, tắt bằng gamepad:=false)

Đường lệnh:  tay cầm -> /cmd_vel_teleop -> mode_manager -> /cmd_vel -> safety_monitor -> /cmd_vel_safe -> KEYA.
Dừng khẩn, nút STOP luôn chặn. Lái tay mà sát vật, chạm bumper hoặc mất lidar thì safety_monitor cho chạy rất chậm. Không có mode_manager thì gửi thẳng /cmd_vel.
R2 và thả L1 gửi thêm /safety_brake để safety_monitor hãm ở mức phanh, không trôi theo gia tốc êm của hàng.
"""
from __future__ import annotations

import fcntl
import json
import os
import socket
import time

from agv_control import gamepad_core as C
from agv_control.gamepad_dev import PadReader, battery

RATE = 30.0
CFG = "~/.agv/gamepad.json"


def load_cfg(path: str) -> dict:
    try:
        with open(os.path.expanduser(path), encoding="utf-8") as f:
            return C.clean_config(json.load(f))
    except (OSError, ValueError):
        return dict(C.DEFAULT)


def save_cfg(path: str, d: dict) -> None:
    p = os.path.expanduser(path)
    os.makedirs(os.path.dirname(p), exist_ok=True)
    with open(p + ".tmp", "w", encoding="utf-8") as f:
        json.dump(d, f, indent=1)
    os.replace(p + ".tmp", p)


def build_node_class():
    from geometry_msgs.msg import Twist
    from rclpy.node import Node
    from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy
    from std_msgs.msg import String
    from agv_interfaces.msg import MissionState, ModeState
    from agv_interfaces.srv import SetMode

    class GamepadTeleop(Node):
        def __init__(self, reader=None):
            super().__init__("gamepad_teleop")
            self.declare_parameter("config_file", CFG)
            self._file = str(self.get_parameter("config_file").value)
            self.tele = C.Teleop(load_cfg(self._file))
            self.reader = reader or PadReader().start()
            self.robot = C.Robot()
            self._mode_t = self._ms_t = self._out_t = self._hold_t = self._ask_t = self._state_t = self._topic_t = self._bat_t = -1e9
            self._mux = False
            self._refused, self._warned = "", False
            self._last, self._key, self._stopping, self._bat = None, None, False, None
            latched = QoSProfile(depth=1, reliability=ReliabilityPolicy.RELIABLE, durability=DurabilityPolicy.TRANSIENT_LOCAL)
            self.pub_mux = self.create_publisher(Twist, "/cmd_vel_teleop", 10)
            self.pub_direct = self.create_publisher(Twist, "/cmd_vel", 10)
            self.pub_brake = self.create_publisher(String, "/safety_brake", 10)
            self.pub_escape = self.create_publisher(String, "/safety_escape", 10)
            self.pub_state = self.create_publisher(String, "/agv/gamepad/state", 10)
            self.create_subscription(ModeState, "/agv/mode", self._on_mode, latched)
            self.create_subscription(MissionState, "/agv/mission/state", self._on_mission, 10)
            self.create_subscription(String, "/agv/gamepad/config", self._on_cfg, 10)
            self.create_subscription(String, "/agv/gamepad/hold", self._on_hold, 10)
            self.create_subscription(Twist, "/cmd_vel_safe", self._on_out, 10)
            self.cli = self.create_client(SetMode, "/agv/mode/set")
            self._SetMode = SetMode
            self._Twist, self._String = Twist, String
            self.create_timer(1.0 / RATE, self.tick)
            self.get_logger().info("Tay cầm: giữ L1 để lái, L1+R1 chạy nhanh, R2 phanh. Đang tìm tay cầm...")

        # -- vào ------------------------------------------------------------
        def _on_mode(self, m):
            self.robot.mode, self._mode_t = int(m.mode), time.monotonic()

        def _on_mission(self, m):
            self.robot.mission, self._ms_t = int(m.state), time.monotonic()

        def _on_out(self, m):
            self.robot.still, self._out_t = abs(m.linear.x) < 0.005 and abs(m.angular.z) < 0.01, time.monotonic()

        def _on_hold(self, m):
            """HMI đang tự điều phối một chuyến và xe đang chuyển hàng: không cho lái."""
            try:
                self.robot.hold = str(json.loads(m.data).get("why", ""))[:40]
                self._hold_t = time.monotonic()
            except (ValueError, AttributeError):
                pass

        def _on_cfg(self, m):
            try:
                d = json.loads(m.data)
            except ValueError:
                return
            new = C.clean_config(d, self.tele.cfg)
            if new != self.tele.cfg:
                self.tele.cfg = new
                try:
                    save_cfg(self._file, new)
                except OSError as exc:
                    self.get_logger().warning(f"không ghi được {self._file}: {exc}")
            self._state_t = -1e9

        # -- vòng chính ------------------------------------------------------
        def tick(self):
            now = time.monotonic()
            dt = 0.0 if self._last is None else now - self._last
            self._last = now
            if now - self._topic_t > 0.5:
                # 5.2.1: không đếm người nghe /cmd_vel_teleop, vì behavior_server của Nav2 (AssistedTeleop) cũng nghe topic đó
                self._topic_t, self._mux = now, self.count_publishers("/agv/mode") > 0
                if not self._warned and self.reader.get().present and self.count_publishers("/joy") > 0:
                    self._warned = True
                    self.get_logger().warning("Đang có joy_node chạy cùng lúc. Tắt joy_node / teleop_twist_joy cũ đi, nếu không một tay cầm gửi lệnh theo hai đường.")
            r = self.robot
            if now - self._mode_t > 3.0 and not self._mux:
                r.mode = None                                  # mode_manager đã tắt
            if now - self._ms_t > 3.0:
                r.mission = 0
            if now - self._out_t > 0.5:
                r.still = False                                # không biết thì cứ hãm đủ thời gian
            if now - self._hold_t > 2.0:
                r.hold = ""
            self.reader.swap = self.tele.cfg["swap"]
            pad = self.reader.get()
            o = self.tele.step(pad, r, dt)
            if o.want_manual and now - self._ask_t > 0.4:
                self._ask_t = now; self._ask_manual()
            if o.publish:
                t = self._Twist(); t.linear.x, t.angular.z = float(o.lin), float(o.ang)
                (self.pub_mux if self._mux else self.pub_direct).publish(t)
                if o.lin or o.ang:
                    self.pub_escape.publish(self._String(data='{"id": "gamepad", "active": true, "ttl": 0.4}'))
            # lease: đang lái mà chương trình này chết hoặc mất mạng thì safety_monitor tự hãm
            if o.publish or o.stop or self._stopping:
                live = bool(o.lin or o.ang)
                self.pub_brake.publish(self._String(data=json.dumps({"id": "gamepad", "active": o.stop, "ttl": 0.4, "lease": 0.4 if live else 0})))
            self._stopping = o.stop
            self._report(pad, o, now)

        def _ask_manual(self):
            if not self.cli.service_is_ready():
                self._refused = "mode_manager"; return
            q = self._SetMode.Request(); q.mode, q.requested_by = C.MANUAL, "hmi:gamepad"

            def done(f):
                try:
                    a = f.result(); self._refused = "" if a.accepted else str(a.reason)
                except Exception as exc:
                    self._refused = str(exc)
            self.cli.call_async(q).add_done_callback(done)

        def _report(self, pad, o, now):
            dev = self.reader.dev or {}
            if now - self._bat_t > 5.0:
                self._bat_t, self._bat = now, battery(dev.get("uniq", ""))
            if not pad.present:
                self._bat = None
            why = o.why
            if why in ("", "none") and not pad.present and self.reader.problem:
                why = self.reader.problem if self.reader.problem in ("permission", "driver") else "error"
            d = {"connected": pad.present, "link": pad.present and o.why != "lost", "layout": dev.get("layout", ""), "name": dev.get("model", ""), "bus": dev.get("bus", ""), "beat": pad.beat,
                 "battery": self._bat, "l1": pad.l1, "r1": pad.r1, "r2": round(pad.r2, 1), "driving": o.driving, "fast": o.fast, "brake": o.brake,
                 "why": why, "detail": self._refused if why == "mode" else self.reader.problem, "cfg": self.tele.cfg, "host": socket.gethostname()}
            key = json.dumps(d)
            if (key != self._key and now - self._state_t >= 0.09) or now - self._state_t >= 1.0:
                if self._key is not None and json.loads(self._key)["connected"] != d["connected"]:
                    self.get_logger().info(f"Đã nối {d['name']} ({d['bus']})" if d["connected"] else "Tay cầm đã ngắt")
                self._key, self._state_t = key, now
                self.pub_state.publish(self._String(data=key))

        def destroy_node(self):
            self.reader.stop()
            return super().destroy_node()

    return GamepadTeleop


def main():
    import rclpy
    path = os.path.expanduser("~/.agv/gamepad.lock")
    os.makedirs(os.path.dirname(path), exist_ok=True)
    lock = open(path, "w")
    try:
        fcntl.flock(lock, fcntl.LOCK_EX | fcntl.LOCK_NB)
    except OSError:
        print("gamepad_teleop đã chạy sẵn trên máy này (control.launch.py tự mở). Không mở thêm bản thứ hai.")
        raise SystemExit(3)                                    # HMI đọc mã này (gamepad_proc.EXIT_BUSY)
    rclpy.init()
    node = build_node_class()()
    if os.environ.get("AGV_GAMEPAD_CHILD"):                    # 5.2.1: HMI mở. HMI chết thì thoát theo, safety_monitor tự hãm nếu đang lái
        parent = os.getppid()

        def watch():
            if os.getppid() != parent:
                raise KeyboardInterrupt
        node.create_timer(0.5, watch)
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, rclpy.executors.ExternalShutdownException):
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == "__main__":
    main()
