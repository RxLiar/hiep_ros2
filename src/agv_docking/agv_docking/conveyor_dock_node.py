"""conveyor_dock_node (4.23) — docking chính xác vào băng tải. Lõi ở dock_core.py / detect.py (thuần Python).

Giao tiếp (JSON trong std_msgs/String, giống phong cách các node khác của AGV):
  /agv/dock/command  {"id": "...", "cmd": "dock"|"undock"|"teach"|"cancel", "profile": {...ghi đè hồ sơ...}}
  /agv/dock/status   {"id", "cmd", "state": RUNNING|DONE|FAILED|CANCELLED|TAUGHT, "phase", "error_code", "detail",
                      "result": {...}, "measure": {"ok", "lateral_m", "angle_deg", "reflector_x_m", "n"}}
Vào: /scan (LaserScan, gộp trước/sau — khung lấy theo tf nếu có, không thì tham số laser_x/y/yaw),
     /odom, /agv/plc/io_state (PIO vào: bit ``ready_bit`` = băng tải sẵn sàng, mặc định HO_AVBL = bit 1).
Ra:  cmd_vel_topic (mặc định /cmd_vel; khi bật mux của agv_control dùng /cmd_vel_fork — nguồn ưu tiên hơn Nav2).

AN TOÀN: docking đi chậm (≤ 0.1 m/s) và VẪN qua safety_monitor (/cmd_vel -> /cmd_vel_safe). 4.24.1: trong lúc docking
node gửi /safety_bypass (làm mới 0.6 s, hết hạn tự tắt) cho ĐÚNG dải sát mặt băng tải (dock_core.bypass_rect), kèm giới hạn
tốc độ docking — các hướng khác vẫn được bảo vệ đầy đủ. Vùng an toàn theo tốc độ: bản 4.25.
"""
from __future__ import annotations

import json
import math
import time

import rclpy
from geometry_msgs.msg import Twist
from nav_msgs.msg import Odometry
from rclpy.node import Node
from sensor_msgs.msg import LaserScan
from std_msgs.msg import String

from agv_docking import dock_core as dc
from agv_docking.detect import LidarLineDetector, Measurement, scan_to_points
from agv_docking.profile import DockProfile

try:
    from agv_interfaces.msg import PlcIoState
except ImportError:          # chạy thử không có agv_interfaces
    PlcIoState = None

try:
    import tf2_ros
except ImportError:
    tf2_ros = None


def _yaw(q) -> float:
    return math.atan2(2.0 * (q.w * q.z + q.x * q.y), 1.0 - 2.0 * (q.y * q.y + q.z * q.z))


class ConveyorDockNode(Node):
    def __init__(self) -> None:
        super().__init__("conveyor_dock")
        dp = self.declare_parameter
        for name, default in (("scan_topic", "/scan"), ("odom_topic", "/odom"), ("cmd_vel_topic", "/cmd_vel"),
                              ("io_state_topic", "/agv/plc/io_state"), ("ready_bit", 1), ("rate_hz", 20.0),
                              ("base_frame", "base_footprint"), ("laser_x", 0.0), ("laser_y", 0.0), ("laser_yaw", 0.0),
                              ("profile_json", ""), ("sim_mode", False), ("half_length_m", 0.95),
                              ("half_width_m", 0.40), ("bypass_topic", "/safety_bypass"), ("bypass_enabled", True)):
            dp(name, default)
        gp = lambda n: self.get_parameter(n).value  # noqa: E731
        self.base_profile = DockProfile.from_dict(json.loads(gp("profile_json") or "{}"))
        self.sim_mode = bool(gp("sim_mode"))
        self.ready_bit = int(gp("ready_bit"))
        self.base_frame = str(gp("base_frame"))
        self.laser_pose = (float(gp("laser_x")), float(gp("laser_y")), float(gp("laser_yaw")))
        self.half_len, self.half_w = float(gp("half_length_m")), float(gp("half_width_m"))

        self.cmd_pub = self.create_publisher(Twist, str(gp("cmd_vel_topic")), 10)
        self.status_pub = self.create_publisher(String, "/agv/dock/status", 10)
        self.bypass_pub = self.create_publisher(String, str(gp("bypass_topic")), 10)       # 4.24.1
        self.bypass_enabled = bool(gp("bypass_enabled"))
        self.create_subscription(String, "/agv/dock/command", self._on_cmd, 10)
        self.create_subscription(LaserScan, str(gp("scan_topic")), self._on_scan, 10)
        self.create_subscription(Odometry, str(gp("odom_topic")), self._on_odom, 10)
        if PlcIoState is not None:
            self.create_subscription(PlcIoState, str(gp("io_state_topic")), self._on_io, 10)
        self._tf_buf = None
        if tf2_ros is not None and not self.sim_mode:
            try:
                self._tf_buf = tf2_ros.Buffer()
                self._tf_listener = tf2_ros.TransformListener(self._tf_buf, self)
            except Exception:
                self._tf_buf = None

        self._pts: list = []
        self._scan_t = 0.0
        self._odom: tuple[float, float, float] | None = None
        self._ready: bool | None = None
        self._ctl: dc.DockController | None = None
        self._det: LidarLineDetector | None = None
        self._job: dict = {}
        self._last_pub = 0.0
        self.create_timer(1.0 / float(gp("rate_hz")), self._tick)

    # ------------------------------------------------------------------ vào
    def _on_odom(self, m) -> None:
        p = m.pose.pose
        self._odom = (float(p.position.x), float(p.position.y), _yaw(p.orientation))

    def _on_io(self, m) -> None:
        if self.ready_bit >= 0:
            self._ready = bool(int(m.pio_in_mask) & (1 << self.ready_bit))

    def _laser_pose_for(self, frame: str) -> tuple[float, float, float]:
        if self._tf_buf is None or not frame or frame == self.base_frame:
            return self.laser_pose
        try:
            from rclpy.time import Time as RosTime
            t = self._tf_buf.lookup_transform(self.base_frame, frame, RosTime())
            tr = t.transform
            return (tr.translation.x, tr.translation.y, _yaw(tr.rotation))
        except Exception:
            return self.laser_pose

    def _on_scan(self, m) -> None:
        pose = self._laser_pose_for(getattr(m.header, "frame_id", ""))
        self._pts = scan_to_points(list(m.ranges), float(m.angle_min), float(m.angle_increment),
                                   list(getattr(m, "intensities", []) or []), pose,
                                   float(getattr(m, "range_min", 0.05)), float(getattr(m, "range_max", 30.0)))
        self._scan_t = time.monotonic()

    def _on_cmd(self, msg: String) -> None:
        try:
            d = json.loads(msg.data)
        except ValueError:
            return
        cmd = str(d.get("cmd", ""))
        jid = str(d.get("id", ""))
        if cmd == "cancel":
            if self._ctl is not None:
                self._stop()
                self._status(jid or self._job.get("id", ""), self._job.get("cmd", ""), "CANCELLED", "", "đã huỷ")
            self._ctl = None
            return
        prof = DockProfile.from_dict(d.get("profile") or {}, base=self.base_profile)
        if self.sim_mode and "allow_blind" not in (d.get("profile") or {}):
            prof.allow_blind = True
            prof.require_ready = False
        det = LidarLineDetector(prof)
        if cmd == "teach":
            m = det.measure(self._pts) if self._fresh() else Measurement(False, detail="chưa có scan mới")
            r = dc.DockController(prof).teach(m)
            self._status(jid, cmd, "TAUGHT" if r["ok"] else "FAILED", "" if r["ok"] else "D02", r.get("detail", ""),
                         result=r, meas=m)
            return
        if cmd not in ("dock", "undock"):
            return
        if self._odom is None:
            self._status(jid, cmd, "FAILED", "D05", "chưa có /odom")
            return
        self._ctl, self._det, self._job = dc.DockController(prof), det, {"id": jid, "cmd": cmd}
        now = time.monotonic()
        (self._ctl.start_dock if cmd == "dock" else self._ctl.start_undock)(now, self._odom)
        self._status(jid, cmd, "RUNNING", "", "bắt đầu")

    # ------------------------------------------------------------------ vòng
    def _fresh(self) -> bool:
        return time.monotonic() - self._scan_t < 0.5

    def _tick(self) -> None:
        if self._ctl is None or self._odom is None:
            return
        now = time.monotonic()
        meas = self._det.measure(self._pts) if self._fresh() else Measurement(False, detail="scan cũ/không có")
        direction = (self._ctl.p.dir_sign if self._ctl.state != dc.UNDOCKING else -self._ctl.p.dir_sign)
        toward_face = self._ctl.p.is_end and self._ctl.state != dc.UNDOCKING   # đầu/đuôi: băng tải nằm ngay hướng đi
        obstacle = self._fresh() and not toward_face and \
            dc.corridor_blocked(self._pts, direction, self._ctl.p, self.half_len, self.half_w)
        self._send_bypass(True)
        out = self._ctl.step(now, self._odom, meas, ready=self._ready, obstacle=obstacle)
        tw = Twist()
        tw.linear.x, tw.angular.z = float(out.v), float(out.w)
        self.cmd_pub.publish(tw)
        if out.state in (dc.DONE, dc.FAILED):
            self._send_bypass(False)
            st = "DONE" if out.state == dc.DONE else "FAILED"
            self._status(self._job["id"], self._job["cmd"], st, self._ctl.error_code, out.detail,
                         result=self._ctl.result, meas=meas)
            self._ctl = None
        elif now - self._last_pub > 0.5:
            self._status(self._job["id"], self._job["cmd"], "RUNNING", "", out.detail, phase=out.state, meas=meas)

    def _stop(self) -> None:
        self.cmd_pub.publish(Twist())
        self._send_bypass(False)

    def _send_bypass(self, on: bool) -> None:
        if not self.bypass_enabled or self._ctl is None:
            return
        p = self._ctl.p
        x0, x1, y0, y1 = dc.bypass_rect(p, self.half_len, self.half_w)
        self.bypass_pub.publish(String(data=json.dumps({
            "id": "dock_conveyor", "active": bool(on), "ttl": 0.6, "rects": [[x0, x1, y0, y1]],
            "max_linear": min(0.30, p.v_max), "max_angular": min(1.0, p.w_max)})))

    def _status(self, jid, cmd, state, code, detail, result=None, meas: Measurement | None = None, phase="") -> None:
        self._last_pub = time.monotonic()
        d = {"id": jid, "cmd": cmd, "state": state, "phase": phase or state, "error_code": code, "detail": detail,
             "result": result or {}}
        if meas is not None:
            d["measure"] = {"ok": meas.ok, "n": meas.n_points,
                            "lateral_m": None if not meas.ok else round(meas.lateral_m, 4),
                            "angle_deg": None if not meas.ok else round(math.degrees(meas.angle_rad), 3),
                            "reflector_x_m": meas.reflector_x_m}
        self.status_pub.publish(String(data=json.dumps(d, ensure_ascii=False)))


def main(args=None) -> None:
    rclpy.init(args=args)
    node = ConveyorDockNode()
    try:
        rclpy.spin(node)
    finally:
        node.destroy_node()
        rclpy.shutdown()
