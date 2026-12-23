"""localization_monitor_node (4.25) — phát /localization/quality (JSON, 2 Hz):

    {"state": "ok|degraded|lost|unknown", "match": 0..1, "cov_m": m, "inst": trạng thái tức thời,
     "points": n, "reason": "..."}

Nguồn: /map (OccupancyGrid, latched), /amcl_pose (hiệp phương sai), scan (mặc định /scan đã gộp) + TF map <- khung scan.
Người dùng: safety_monitor (giới hạn tốc độ), agv_executive (PAUSE khi lost), HMI (kiểm tra trước khi chạy).
"""
from __future__ import annotations

import json
import math
import time

import rclpy
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, HistoryPolicy, QoSProfile, ReliabilityPolicy
from rclpy.time import Time
from geometry_msgs.msg import PoseWithCovarianceStamped
from nav_msgs.msg import OccupancyGrid
from sensor_msgs.msg import LaserScan
from std_msgs.msg import String

from hiep_robot2 import loc_quality as LQ


def _yaw(q) -> float:
    return math.atan2(2.0 * (q.w * q.z + q.x * q.y), 1.0 - 2.0 * (q.y * q.y + q.z * q.z))


class LocalizationMonitor(Node):
    def __init__(self) -> None:
        super().__init__("localization_monitor")
        c = LQ.LocCfg()
        for k, v in c.__dict__.items():
            self.declare_parameter(k, v)
        self.declare_parameter("map_topic", "/map")
        self.declare_parameter("pose_topic", "/amcl_pose")
        self.declare_parameter("scan_topic", "/scan")
        self.declare_parameter("map_frame", "map")
        self.declare_parameter("pose_timeout_s", 30.0)       # AMCL chỉ phát khi xe di chuyển: cho phép lâu
        self.declare_parameter("scan_timeout_s", 1.0)
        gp = lambda n: self.get_parameter(n).value
        self.cfg = LQ.LocCfg(**{k: type(v)(gp(k)) for k, v in c.__dict__.items()})
        self.map_frame = str(gp("map_frame"))
        self.pose_timeout, self.scan_timeout = float(gp("pose_timeout_s")), float(gp("scan_timeout_s"))
        self.hyst = LQ.Hysteresis(self.cfg)
        self.index = None
        self.cov, self.cov_t = None, -1e9
        self.scan, self.scan_t = None, -1e9
        self.last = {"state": "unknown"}

        from tf2_ros import Buffer, TransformListener
        self.tf = Buffer()
        self._tfl = TransformListener(self.tf, self)
        latched = QoSProfile(reliability=ReliabilityPolicy.RELIABLE, durability=DurabilityPolicy.TRANSIENT_LOCAL,
                             history=HistoryPolicy.KEEP_LAST, depth=1)
        sensor = QoSProfile(reliability=ReliabilityPolicy.BEST_EFFORT, history=HistoryPolicy.KEEP_LAST, depth=5)
        self.create_subscription(OccupancyGrid, str(gp("map_topic")), self._map_cb, latched)
        self.create_subscription(PoseWithCovarianceStamped, str(gp("pose_topic")), self._pose_cb, 10)
        self.create_subscription(LaserScan, str(gp("scan_topic")), self._scan_cb, sensor)
        self.pub = self.create_publisher(String, "/localization/quality", latched)
        self.create_timer(0.5, self._tick)

    def _map_cb(self, m: OccupancyGrid) -> None:
        i = m.info
        self.index = LQ.MapIndex(m.data, i.width, i.height, i.resolution, i.origin.position.x, i.origin.position.y,
                                 _yaw(i.origin.orientation), self.cfg.tol_m)
        self.get_logger().info(f"Map {i.width}x{i.height} @ {i.resolution} m, {self.index.n_occ} ô có vật")

    def _pose_cb(self, m: PoseWithCovarianceStamped) -> None:
        c = m.pose.covariance
        self.cov, self.cov_t = math.sqrt(max(c[0], c[7], 0.0)), time.monotonic()

    def _scan_cb(self, m: LaserScan) -> None:
        self.scan, self.scan_t = m, time.monotonic()

    def _evaluate(self, now: float):
        if self.index is None:
            return None, None, 0, "chưa có map"
        if self.cov is None:             # 4.32: xe đứng yên AMCL không phát tin mới -> dùng độ bất định cuối, vẫn chấm theo scan
            return None, None, 0, "chưa có /amcl_pose (chưa đặt vị trí ban đầu?)"
        if self.scan is None or now - self.scan_t > self.scan_timeout:
            return None, self.cov, 0, "không có scan"
        s = self.scan
        try:
            t = self.tf.lookup_transform(self.map_frame, s.header.frame_id, Time())
        except Exception as exc:
            return None, self.cov, 0, f"TF {self.map_frame}<-{s.header.frame_id}: {exc}"
        tr = t.transform
        pose = (tr.translation.x, tr.translation.y, _yaw(tr.rotation))
        pts = LQ.scan_points_in_map(s.ranges, s.angle_min, s.angle_increment, s.range_min, s.range_max,
                                    pose, self.cfg.max_range_m)
        return LQ.match_ratio(self.index, pts, self.cfg.min_points), self.cov, len(pts), ""

    def _tick(self) -> None:
        now = time.monotonic()
        match, cov, n, reason = self._evaluate(now)
        inst = LQ.instant_state(match, cov, self.cfg)
        state = self.hyst.update(now, inst)
        if state != self.last.get("state"):
            text = f"Định vị: {self.last.get('state')} -> {state} (match={match}, cov={cov}) {reason}"
            if state in ("degraded", "lost"):              # 4.32: hai dòng gọi riêng — rclpy ném ValueError (node chết) nếu cùng
                self.get_logger().warning(text)            # một dòng lệnh đổi mức log giữa các lần gọi
            else:
                self.get_logger().info(text)
        self.last = {"state": state, "inst": inst, "match": None if match is None else round(match, 3),
                     "cov_m": None if cov is None else round(cov, 3), "points": n, "reason": reason}
        self.pub.publish(String(data=json.dumps(self.last, ensure_ascii=False)))


def main(args=None) -> None:
    rclpy.init(args=args)
    node = LocalizationMonitor()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()
