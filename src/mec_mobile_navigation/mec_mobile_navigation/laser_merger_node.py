#!/usr/bin/env python3
"""laser_merger — /front_lidar/scan + /rear_lidar/scan -> /scan (khung base_footprint).

4.32: tính bằng numpy (merge_core), giữ cường độ phản xạ, phân biệt "nhìn mà không gặp gì" (inf) với "không nhìn thấy" (nan).
Một lidar mất tín hiệu quá ``single_timeout_s`` -> KHÔNG phát scan chỉ có một nửa: safety_monitor sẽ dừng xe vì mất scan.
"""
import math

import rclpy
import tf2_ros
from message_filters import ApproximateTimeSynchronizer, Subscriber
from rclpy.duration import Duration
from rclpy.node import Node
from rclpy.qos import HistoryPolicy, QoSProfile, ReliabilityPolicy
from rclpy.time import Time
from sensor_msgs.msg import LaserScan

from mec_mobile_navigation.merge_core import merge


class LaserMerger(Node):

    def __init__(self):
        super().__init__('laser_merger')
        self.target_frame = str(self.declare_parameter('target_frame', 'base_footprint').value)
        front = str(self.declare_parameter('front_topic', '/front_lidar/scan').value)
        rear = str(self.declare_parameter('rear_topic', '/rear_lidar/scan').value)
        slop = float(self.declare_parameter('slop_s', 0.03).value)
        self.tf_buffer = tf2_ros.Buffer()
        self.tf_listener = tf2_ros.TransformListener(self.tf_buffer, self)
        self._pose = {}                          # lidar gắn cứng trên xe: chỉ cần tra TF một lần
        qos = QoSProfile(reliability=ReliabilityPolicy.BEST_EFFORT, history=HistoryPolicy.KEEP_LAST, depth=20)
        self.front_sub = Subscriber(self, LaserScan, front, qos_profile=qos)
        self.rear_sub = Subscriber(self, LaserScan, rear, qos_profile=qos)
        self.sync = ApproximateTimeSynchronizer([self.front_sub, self.rear_sub], queue_size=20, slop=slop)
        self.sync.registerCallback(self.on_scans)
        self.pub = self.create_publisher(LaserScan, '/scan', 10)
        self.get_logger().info(f'Laser merger started: {front} + {rear} -> /scan')

    def lidar_pose(self, frame):
        if frame not in self._pose:
            try:
                t = self.tf_buffer.lookup_transform(self.target_frame, frame, Time(), timeout=Duration(seconds=0.0)).transform
            except Exception as exc:
                self.get_logger().warning(f'Chưa có TF {self.target_frame} <- {frame} (robot_state_publisher đã chạy chưa?): {exc}',
                                          throttle_duration_sec=5.0)
                return None
            q = t.rotation
            # lidar có thể lắp úp: trục z chúi xuống thì góc quét đảo chiều
            up = 1.0 - 2.0 * (q.x * q.x + q.y * q.y)
            yaw = math.atan2(2.0 * (q.w * q.z + q.x * q.y), 1.0 - 2.0 * (q.y * q.y + q.z * q.z))
            self._pose[frame] = (t.translation.x, t.translation.y, yaw, 1.0 if up >= 0.0 else -1.0)
        return self._pose[frame]

    def on_scans(self, front, rear):
        parts = []
        for s in (front, rear):
            p = self.lidar_pose(s.header.frame_id)
            if p is None:
                return
            x, y, yaw, up = p
            parts.append((s.ranges, s.intensities, s.angle_min * up, s.angle_increment * up, (x, y, yaw)))
        rmin, rmax = min(front.range_min, rear.range_min), max(front.range_max, rear.range_max)
        a0, da, ranges, inten = merge(parts, abs(front.angle_increment), rmin, rmax)
        m = LaserScan()
        m.header.stamp = front.header.stamp
        m.header.frame_id = self.target_frame
        m.angle_min, m.angle_increment = a0, da
        m.angle_max = a0 + da * (len(ranges) - 1)
        m.scan_time = front.scan_time
        m.range_min, m.range_max = rmin, rmax
        m.ranges = ranges.astype('float32').tolist()
        if inten is not None:
            m.intensities = inten.astype('float32').tolist()
        self.pub.publish(m)


def main():
    rclpy.init()
    node = LaserMerger()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    node.destroy_node()
    rclpy.try_shutdown()


if __name__ == '__main__':
    main()
