"""nav_metrics (4.23) — đo chất lượng di chuyển trên mô phỏng / xe thật để so sánh trước-sau khi chỉnh Nav2.

    ros2 run agv_docking nav_metrics --ros-args -p out:=/tmp/run1.json
    (chạy một lộ trình trên HMI, xong bấm Ctrl+C) -> in bảng số + ghi JSON

Đo từ /odom (vận tốc thật của robot): thời gian chạy, quãng đường, tốc độ trung bình, số lần dừng giữa đường,
thời gian xoay tại chỗ, tổng góc xoay, gia tốc lớn nhất, "độ giật" (RMS thay đổi gia tốc), số lần đổi chiều tăng/giảm tốc.
"""
from __future__ import annotations

import json
import math
from typing import Iterable


def compute_metrics(samples: Iterable[tuple[float, float, float, float, float]]) -> dict:
    """samples: (t, x, y, v, w) theo thời gian (v, w từ odom)."""
    s = list(samples)
    if len(s) < 3:
        return {"ok": False, "detail": "ít mẫu"}
    # bỏ đoạn đứng yên đầu/cuối
    moving = [i for i, q in enumerate(s) if abs(q[3]) > 0.02 or abs(q[4]) > 0.05]
    if not moving:
        return {"ok": False, "detail": "robot không chạy"}
    s = s[moving[0]:moving[-1] + 1]
    dist = rot = spin_t = 0.0
    stops = 0
    stopped_t = 0.0
    acc, jerk = [], []
    sign_flips = 0
    last_sign = 0
    for (t0, x0, y0, v0, w0), (t1, x1, y1, v1, w1) in zip(s, s[1:]):
        dt = max(t1 - t0, 1e-3)
        dist += math.hypot(x1 - x0, y1 - y0)
        rot += abs(w1) * dt
        if abs(v1) < 0.03 and abs(w1) > 0.1:
            spin_t += dt
        if abs(v1) < 0.02 and abs(w1) < 0.05:
            stopped_t += dt
        else:
            if stopped_t >= 0.3:
                stops += 1
            stopped_t = 0.0
        a = (v1 - v0) / dt
        acc.append((t1, a))
        sg = 1 if a > 0.05 else -1 if a < -0.05 else 0
        if sg and last_sign and sg != last_sign:
            sign_flips += 1
        if sg:
            last_sign = sg
    for (ta, a0), (tb, a1) in zip(acc, acc[1:]):
        jerk.append((a1 - a0) / max(tb - ta, 1e-3))
    dur = s[-1][0] - s[0][0]
    return {"ok": True, "duration_s": round(dur, 2), "distance_m": round(dist, 2),
            "avg_speed_mps": round(dist / dur, 3) if dur > 0 else 0.0,
            "stops_midway": stops, "spin_in_place_s": round(spin_t, 2), "total_rotation_deg": round(math.degrees(rot), 1),
            "max_abs_accel_mps2": round(max(abs(a) for _, a in acc), 3),
            "jerk_rms_mps3": round(math.sqrt(sum(j * j for j in jerk) / max(len(jerk), 1)), 3),
            "accel_sign_flips_per_m": round(sign_flips / dist, 2) if dist > 0.1 else None}


def main(args=None) -> None:
    import rclpy
    from nav_msgs.msg import Odometry
    from rclpy.node import Node

    rclpy.init(args=args)
    node = Node("nav_metrics")
    out = node.declare_parameter("out", "/tmp/nav_metrics.json").value
    topic = node.declare_parameter("odom_topic", "/odom").value
    samples: list = []

    def on_odom(m) -> None:
        t = m.header.stamp.sec + m.header.stamp.nanosec * 1e-9
        samples.append((t, m.pose.pose.position.x, m.pose.pose.position.y, m.twist.twist.linear.x,
                        m.twist.twist.angular.z))

    node.create_subscription(Odometry, topic, on_odom, 50)
    node.get_logger().info(f"Đang ghi {topic}... chạy lộ trình rồi Ctrl+C")
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    res = compute_metrics(samples)
    with open(out, "w", encoding="utf-8") as f:
        json.dump(res, f, ensure_ascii=False, indent=1)
    print(json.dumps(res, ensure_ascii=False, indent=1))
    print(f"-> {out}")
    node.destroy_node()
    try:
        rclpy.shutdown()
    except Exception:
        pass
