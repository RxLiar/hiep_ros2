"""conveyor_dock_node (4.23) — docking chính xác vào băng tải. Lõi ở dock_core.py / detect.py (thuần Python).

Giao tiếp (JSON trong std_msgs/String, giống phong cách các node khác của AGV):
  /agv/dock/command  {"id": "...", "cmd": "dock"|"undock"|"teach"|"cancel", "profile": {...ghi đè hồ sơ...}}
      5.5.0: profile có khoá "station" (hồ sơ điểm nhận hàng, station_geom.py) thì chạy bằng station_ctl.StationController, không dùng luật cũ.
      {"cmd": "scan_mirrors", "side": "left", "ratio": 3.0}  xe đang đứng đúng chỗ: đo gương quanh xe -> TAUGHT, result = landmarks.teach
      {"cmd": "leave", profile.station}  (5.5.1) đang ở trong giá thì chạy đường ra từ chỗ đang đứng, không ở trong thì DONE ngay
      {"cmd": "watch", "station": {...} | null, "ttl": 2.0}  phát trực tiếp gương đang thấy và vị trí xe so với mốc (state WATCH), cho HMI vẽ
  /agv/dock/watch    (5.5) trả lời của scan_mirrors và watch, tách khỏi /agv/dock/status để không chen vào tin DONE mà executive đang chờ
  /agv/dock/status   {"id", "cmd", "state": RUNNING|DONE|FAILED|CANCELLED|TAUGHT, "phase", "error_code", "detail",
                      "result": {...}, "measure": {"ok", "lateral_m", "angle_deg", "reflector_x_m", "n"}}
Vào: /scan (LaserScan, gộp trước/sau — khung lấy theo tf nếu có, không thì tham số laser_x/y/yaw),
     /odom, /agv/plc/io_state (PIO vào: bit ``ready_bit`` = băng tải sẵn sàng, mặc định HO_AVBL = bit 1).
Ra:  cmd_vel_topic (mặc định "auto": /cmd_vel_fork nếu mode_manager đang chạy — nguồn ưu tiên hơn Nav2 — không thì /cmd_vel).

AN TOÀN: docking đi chậm (≤ 0.1 m/s) và VẪN qua safety_monitor (/cmd_vel -> /cmd_vel_safe). 4.24.1: trong lúc docking
node gửi /safety_bypass (làm mới 0.6 s, hết hạn tự tắt) cho ĐÚNG dải sát mặt băng tải (dock_core.bypass_rect), kèm giới hạn
tốc độ docking — các hướng khác vẫn được bảo vệ đầy đủ. Vùng an toàn theo tốc độ: bản 4.25.
"""
from __future__ import annotations

import json
import math
import os
import time

import rclpy
from geometry_msgs.msg import Twist
from nav_msgs.msg import Odometry
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import LaserScan
from std_msgs.msg import String

from agv_docking import dock_core as dc
from agv_docking import landmarks as LM
from agv_docking import station_geom as G
from agv_docking.station_ctl import StationController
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
        for name, default in (("scan_topic", "/scan"), ("odom_topic", "/odom"), ("cmd_vel_topic", "auto"),
                              ("io_state_topic", "/agv/plc/io_state"), ("ready_bit", 1), ("rate_hz", 20.0),
                              ("base_frame", "base_footprint"), ("laser_x", 0.0), ("laser_y", 0.0), ("laser_yaw", 0.0),
                              ("profile_json", ""), ("sim_mode", False), ("half_length_m", 0.95),
                              ("half_width_m", 0.40), ("bypass_topic", "/safety_bypass"), ("bypass_enabled", True),
                              ("map_frame", "map"), ("max_start_offset_m", 0.30),
                              ("landmark_scans", ["/front_lidar/scan", "/rear_lidar/scan"])):      # 5.5: scan gốc mịn hơn scan gộp; không có thì dùng scan_topic
            dp(name, default)
        gp = lambda n: self.get_parameter(n).value  # noqa: E731
        self.base_profile = DockProfile.from_dict(json.loads(gp("profile_json") or "{}"))
        self.sim_mode = bool(gp("sim_mode"))
        self.ready_bit = int(gp("ready_bit"))
        self.base_frame = str(gp("base_frame"))
        self.map_frame, self.max_start_offset = str(gp("map_frame")), float(gp("max_start_offset_m"))
        self.laser_pose = (float(gp("laser_x")), float(gp("laser_y")), float(gp("laser_yaw")))
        self.half_len, self.half_w = float(gp("half_length_m")), float(gp("half_width_m"))

        # 4.32: xe thật chạy bộ phân xử lệnh (mode_manager phát /cmd_vel 30 Hz, không có nguồn thì phát 0). Docking phát thẳng vào
        # /cmd_vel là hai nơi tranh nhau: xe giật. "auto": có ai nghe /cmd_vel_fork thì đi đường đó.
        topic = str(gp("cmd_vel_topic"))
        self._auto_topic = topic == "auto"
        self.cmd_pub = self.create_publisher(Twist, "/cmd_vel" if self._auto_topic else topic, 10)
        self._mux_pub = self.create_publisher(Twist, "/cmd_vel_fork", 10) if self._auto_topic else None
        self.status_pub = self.create_publisher(String, "/agv/dock/status", 10)
        # 5.5: xem trực tiếp và quét gương đi đường riêng. agv_executive chỉ giữ tin /agv/dock/status MỚI NHẤT, chen tin khác vào là mất tin DONE.
        self.watch_pub = self.create_publisher(String, "/agv/dock/watch", 10)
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

        for t in [str(t) for t in (gp("landmark_scans") or []) if str(t)]:
            self.create_subscription(LaserScan, t, lambda m, t=t: self._on_raw(t, m), qos_profile_sensor_data)
        self._raw: dict = {}                                 # topic -> (lúc nhận, điểm khung xe)
        self._raw_n, self._used_n, self._used_t = 0, 0, 0.0
        self._last_T = None                                  # 5.5.1: (khung trạm trên bản đồ, F <- odom) của lần vào giá gần nhất
        self._scan_job = self._watch = None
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

    # ------------------------------------------------------------------ 5.5.0: điểm nhận hàng
    def _on_raw(self, topic: str, m) -> None:
        if self._watch is None and self._scan_job is None and not isinstance(self._ctl, StationController):
            return                                             # không ai cần: khỏi tốn CPU đổi từng điểm của hai lidar
        inten = list(getattr(m, "intensities", []) or [])
        pose, flip = self._laser_pose_for(getattr(m.header, "frame_id", "")), self._flipped(getattr(m.header, "frame_id", ""))
        s = -1.0 if flip else 1.0
        self._raw[topic] = (time.monotonic(), scan_to_points(list(m.ranges), s * float(m.angle_min), s * float(m.angle_increment), inten, pose,
                                                            float(m.range_min), min(12.0, float(m.range_max))), bool(inten) and max(inten) > 0)
        self._raw_n += 1

    def _flipped(self, frame: str) -> bool:
        if self._tf_buf is None or not frame:
            return False
        try:
            from rclpy.time import Time as RosTime
            q = self._tf_buf.lookup_transform(self.base_frame, frame, RosTime()).transform.rotation
            return 1.0 - 2.0 * (q.x * q.x + q.y * q.y) < 0.0
        except Exception:
            return False

    def _landmark_pts(self, new_only: bool = True):
        """Điểm lidar để đo mốc: gộp các scan gốc còn mới; không có thì dùng scan gộp. None = chưa có lần quét mới."""
        now = time.monotonic()
        fresh = [v for v in self._raw.values() if now - v[0] < 0.3]
        if fresh:
            if new_only and self._raw_n - self._used_n < len(fresh):
                return None
            self._used_n = self._raw_n
            return [p for v in fresh for p in v[1]]
        if not self._fresh() or (new_only and self._scan_t == self._used_t):
            return None
        self._used_t = self._scan_t                          # đếm riêng với scan gốc: trước đây dùng chung một biến, chuyển qua lại là kẹt
        return self._pts

    def _map_pose(self):
        if self._tf_buf is None:
            return None
        try:
            from rclpy.time import Time as RosTime
            t = self._tf_buf.lookup_transform(self.map_frame, self.base_frame, RosTime()).transform
            return (float(t.translation.x), float(t.translation.y), _yaw(t.rotation))
        except Exception:
            return None

    def _pose_in(self, st: dict):
        """Xe trong khung trạm theo bản đồ; None khi không biết."""
        m, f = self._map_pose(), st.get("map")
        if m is None or not (isinstance(f, (list, tuple)) and len(f) == 3):
            return None
        return G.compose(G.inverse(tuple(float(v) for v in f)), m)

    def _undock_pose(self, st: dict):
        """5.5.1: vừa vào đúng giá này thì vị trí đo theo mốc đúng hơn vị trí bản đồ."""
        p, old = self._pose_in(st), self._last_T
        if old and old[0] is not None and old[0] == st.get("map"):
            q = G.compose(old[1], self._odom)
            if p is None or math.hypot(q[0] - p[0], q[1] - p[1]) < 0.35:
                return q
        return p

    def _start_station(self, jid: str, cmd: str, st: dict) -> None:
        body = st.get("body") or []
        hl, hw = (float(body[0]), float(body[1])) if len(body) == 2 else (self.half_len, self.half_w)
        c = StationController(st, hl, hw)
        self._ctl, self._det, self._job = c, None, {"id": jid, "cmd": cmd}
        now = time.monotonic()
        p = self._pose_in(c.st) if cmd == "dock" else self._undock_pose(c.st)
        (c.start_dock if cmd == "dock" else c.start_undock)(now, self._odom, p)
        self._status(jid, cmd, "RUNNING", "", "bắt đầu")

    def _tick_station(self, now: float) -> None:
        c = self._ctl
        fresh = self._fresh() or any(now - v[0] < 0.5 for v in self._raw.values())
        obst = False
        if fresh and c.move_dir() and c.T is not None:
            pts = self._pts if self._fresh() else (self._landmark_pts(False) or [])
            obst = dc.corridor_blocked(c.expected_side_clear(pts, self._odom), c.move_dir(), self.base_profile, c.half_len, c.half_w)
        self._station_bypass(True)
        out = c.step(now, self._odom, self._landmark_pts(), ready=self._ready, obstacle=obst)
        tw = Twist()
        if fresh:                                                                  # mất lidar: đứng yên (hết giờ thì báo lỗi)
            tw.linear.x, tw.angular.z = float(out.v), float(out.w)
        self._send_cmd(tw)
        extra = {"pose": [round(v, 4) for v in c.pose(self._odom)] if c.T is not None else None, "seg": c.seg_no, "seen": list(c.fix.seen) if c.fix else []}
        if self._job["cmd"] == "dock" and c.T is not None and c.any_fix:
            self._last_T = (c.st.get("map"), c.T)
        if out.state in (dc.DONE, dc.FAILED):
            self._send_cmd(Twist())
            self._station_bypass(False)
            self._status(self._job["id"], self._job["cmd"], "DONE" if out.state == dc.DONE else "FAILED", c.error_code, out.detail, result=c.result, extra=extra)
            self._ctl = None
        elif now - self._last_pub > 0.2:
            self._status(self._job["id"], self._job["cmd"], "RUNNING", "", out.detail, phase=out.state, extra=extra)

    def _station_bypass(self, on: bool) -> None:
        if not self.bypass_enabled or self._ctl is None:
            return
        r = self._ctl.bypass_rect(self._odom) if on else None
        self.bypass_pub.publish(String(data=json.dumps({
            "id": "dock_conveyor", "active": r is not None, "ttl": 0.6, "rects": [list(r)] if r else [],
            "max_linear": min(G.V_MAX, max(0.05, self._ctl.speed_cap)), "max_angular": G.W_MAX})))

    def _tick_aux(self, now: float) -> None:
        """Quét gương và phát trực tiếp cho HMI; không điều khiển xe."""
        j = self._scan_job
        if j is not None:
            pts = self._landmark_pts()
            if pts is not None:
                j["obs"].append(LM.clusters(pts, j["ratio"], j["width"]))
            if (len(j["obs"]) >= 15 and (self._map_pose() is not None or self._tf_buf is None)) or now - j["t"] > 4.0:      # node vừa mở: chờ có vị trí bản đồ
                self._scan_job = None
                lit = any(v[2] for v in self._raw.values()) or any(p[2] > 0 for p in self._pts)
                found = LM.average(j["obs"])
                r = LM.teach(found, j["side"]) if j["obs"] else {"ok": False, "detail": "chưa có dữ liệu lidar", "no_data": True}
                if j["obs"] and not lit:
                    r = {"ok": False, "detail": "lidar không gửi độ sáng (intensity)", "no_intensity": True}
                r["found"] = [[round(v, 3) for v in f[:3]] for f in found]
                m = self._map_pose()
                r["map_pose"] = [round(v, 4) for v in m] if m else None
                self._status(j["id"], "scan_mirrors", "TAUGHT" if r["ok"] else "FAILED", "" if r["ok"] else "D02", r.get("detail", ""), result=r)
        w = self._watch
        if w is not None and self._ctl is None:
            if now > w["until"]:
                self._watch = None
                return
            if now - w["last"] < 0.2:
                return
            pts = self._landmark_pts()
            if pts is None:
                return
            w["last"] = now
            st, ex = w["st"], {}
            L = (st or {}).get("landmark") or {}
            obs = LM.clusters(pts, float(L.get("ratio") or 3.0), float(L.get("width_m") or 0.08))
            ex["found"] = [[round(v, 3) for v in o[:3]] for o in obs[:12]]
            m = self._map_pose()
            ex["map_pose"] = [round(v, 4) for v in m] if m else None
            if st is not None:
                p = w["pose"] if w["pose"] is not None else self._pose_in(st)
                f = LM.measure(pts, st, p, 1.0, math.radians(35)) if p is not None else None
                if f is not None and f.ok and f.kind != "partial":
                    w["ext"].add(obs, f.pose, L.get("points") or [], float(L.get("half_width_m") or 1.0))
                    ex.update(pose=[round(v, 4) for v in f.pose], seen=f.seen, measured=True, extra=w["ext"].list(10))
                    w["pose"] = f.pose
                else:
                    w["pose"] = None                          # đo lại từ vị trí bản đồ, không bám theo số cũ
                    ex.update(pose=[round(v, 4) for v in p] if p is not None else None, seen=f.seen if f else [], measured=False)
            self._status("watch", "watch", "WATCH", "", "", extra=ex)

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
        if cmd == "scan_mirrors":
            if self._ctl is None:
                self._scan_job = {"id": jid, "side": d.get("side") if d.get("side") in G.SIDE_YAW else "left", "ratio": float(d.get("ratio") or 3.0),
                                  "width": float(d.get("width_m") or 0.08), "obs": [], "t": time.monotonic()}
            else:
                self._status(jid, cmd, "FAILED", "D06", "xe đang chạy vào hoặc ra khỏi giá")
            return
        if cmd == "watch":
            st = d.get("station")
            old = self._watch or {}
            self._watch = {"st": G.normalize(st) if isinstance(st, dict) else None, "until": time.monotonic() + min(5.0, float(d.get("ttl") or 2.0)),
                           "last": old.get("last", 0.0), "pose": old.get("pose"), "ext": old.get("ext") if old.get("key") == json.dumps(st, sort_keys=True) else LM.Extras(),
                           "key": json.dumps(st, sort_keys=True)}
            return
        st = (d.get("profile") or {}).get("station")
        if isinstance(st, dict) and cmd == "leave":           # 5.5.1: ra khỏi giá NẾU đang ở trong; đã ở ngoài thì xong ngay
            s, p = G.normalize(st), None
            if self._ctl is None and self._odom is not None:
                b = s.get("body") or [self.half_len, self.half_w]
                p = self._undock_pose(s)
                if p is not None and not G.inside(s, p, float(b[0]), float(b[1])):
                    self._status(jid, cmd, "DONE", "", "xe không ở trong giá")
                    return
            if p is None and self._ctl is None:
                self._status(jid, cmd, "FAILED", "D06", "chưa biết xe đứng ở đâu so với giá")
                return
        if isinstance(st, dict) and cmd in ("dock", "undock", "leave"):
            if self._ctl is not None and jid and jid == self._job.get("id"):      # bên gửi nhắc lại vì chưa nghe trả lời
                return
            if self._odom is None:
                self._status(jid, cmd, "FAILED", "D05", "chưa có /odom")
            else:
                self._start_station(jid, cmd, st)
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
        extra = self._start_offset(d.get("wait_pose"), prof) if cmd == "dock" else 0.0
        if cmd == "dock":
            self._ctl.start_dock(now, self._odom, extra)
        else:
            self._ctl.start_undock(now, self._odom)
        self._status(jid, cmd, "RUNNING", "", f"bắt đầu (bù điểm chờ {extra * 100:+.1f} cm)" if extra else "bắt đầu")

    def _start_offset(self, wait_pose, prof) -> float:
        """4.32: Nav2 dừng cách điểm chờ vài cm. Biết điểm chờ (executive gửi kèm) và vị trí xe trên map -> bù phần lệch dọc,
        nếu không docking lùi đủ quãng từ chỗ đang đứng và mang nguyên sai số đó vào băng tải."""
        if not wait_pose or self._tf_buf is None:
            return 0.0
        try:
            from rclpy.time import Time as RosTime
            t = self._tf_buf.lookup_transform(self.map_frame, self.base_frame, RosTime()).transform.translation
            x, y, yaw = (float(v) for v in wait_pose[:3])
        except Exception as exc:
            self.get_logger().warning(f"Không bù được lệch điểm chờ: {exc}")
            return 0.0
        ahead = (t.x - x) * math.cos(yaw) + (t.y - y) * math.sin(yaw)      # + = xe đứng quá điểm chờ về phía đầu xe
        extra = -prof.dir_sign * ahead
        # âm nhiều = xe đã vào được một đoạn (làm lại sau khi docking lỗi giữa chừng): chỉ đi nốt phần còn lại
        if extra > self.max_start_offset or extra < -(prof.approach_dist_m + 0.10):
            self.get_logger().warning(f"Xe lệch điểm chờ {extra:.2f} m (> {self.max_start_offset:.2f}): không bù, kiểm tra điểm chờ")
            return 0.0
        return extra

    # ------------------------------------------------------------------ vòng
    def _fresh(self) -> bool:
        return time.monotonic() - self._scan_t < 0.5

    def _tick(self) -> None:
        now = time.monotonic()
        self._tick_aux(now)
        if self._ctl is None or self._odom is None:
            return
        if isinstance(self._ctl, StationController):
            self._tick_station(now)
            return
        meas = self._det.measure(self._pts) if self._fresh() else Measurement(False, detail="scan cũ/không có")
        direction = (self._ctl.p.dir_sign if self._ctl.state != dc.UNDOCKING else -self._ctl.p.dir_sign)
        toward_face = self._ctl.p.is_end and self._ctl.state != dc.UNDOCKING   # đầu/đuôi: băng tải nằm ngay hướng đi
        obstacle = self._fresh() and not toward_face and \
            dc.corridor_blocked(self._pts, direction, self._ctl.p, self.half_len, self.half_w)
        self._send_bypass(True)
        out = self._ctl.step(now, self._odom, meas, ready=self._ready, obstacle=obstacle)
        tw = Twist()
        tw.linear.x, tw.angular.z = float(out.v), float(out.w)
        self._send_cmd(tw)
        if out.state in (dc.DONE, dc.FAILED):
            self._send_bypass(False)
            st = "DONE" if out.state == dc.DONE else "FAILED"
            self._status(self._job["id"], self._job["cmd"], st, self._ctl.error_code, out.detail,
                         result=self._ctl.result, meas=meas)
            self._ctl = None
        elif now - self._last_pub > 0.5:
            self._status(self._job["id"], self._job["cmd"], "RUNNING", "", out.detail, phase=out.state, meas=meas)

    def _send_cmd(self, tw) -> None:
        mux = self._mux_pub is not None and self._mux_pub.get_subscription_count() > 0
        (self._mux_pub if mux else self.cmd_pub).publish(tw)

    def _stop(self) -> None:
        self._send_cmd(Twist())
        (self._station_bypass if isinstance(self._ctl, StationController) else self._send_bypass)(False)

    def _send_bypass(self, on: bool) -> None:
        if not self.bypass_enabled or self._ctl is None:
            return
        p = self._ctl.p
        x0, x1, y0, y1 = dc.bypass_rect(p, self.half_len, self.half_w)
        self.bypass_pub.publish(String(data=json.dumps({
            "id": "dock_conveyor", "active": bool(on), "ttl": 0.6, "rects": [[x0, x1, y0, y1]],
            "max_linear": min(0.30, p.v_max), "max_angular": min(1.0, p.w_max)})))

    def _status(self, jid, cmd, state, code, detail, result=None, meas: Measurement | None = None, phase="", extra=None) -> None:
        aux = cmd in ("watch", "scan_mirrors")
        if not aux:
            self._last_pub = time.monotonic()
        d = {"id": jid, "cmd": cmd, "state": state, "phase": phase or state, "error_code": code, "detail": detail,
             "result": result or {}, **(extra or {})}
        if meas is not None:
            d["measure"] = {"ok": meas.ok, "n": meas.n_points,
                            "lateral_m": None if not meas.ok else round(meas.lateral_m, 4),
                            "angle_deg": None if not meas.ok else round(math.degrees(meas.angle_rad), 3),
                            "reflector_x_m": meas.reflector_x_m}
        (self.watch_pub if aux else self.status_pub).publish(String(data=json.dumps(d, ensure_ascii=False)))


def main(args=None) -> None:
    rclpy.init(args=args)
    node = ConveyorDockNode()
    if os.environ.get("AGV_DOCK_CHILD"):                       # 5.5: HMI mở; HMI đóng hoặc chết thì tự thoát
        parent = os.getppid()

        def watch():
            if os.getppid() != parent:
                raise SystemExit(0)
        node.create_timer(1.0, watch)
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, SystemExit):
        pass
    except Exception as e:                                     # Ctrl-C của ros2 launch: không in lỗi
        if type(e).__name__ != "ExternalShutdownException":
            raise
    finally:
        if rclpy.ok() and node._ctl is not None:
            node._stop()
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == "__main__":
    main()
