"""Xe giả: nghe /cmd_vel_safe, phát odom bánh xe, IMU, hai lidar như trên xe. Có trễ, giới hạn gia tốc, sai số bánh, nhiễu laser.

/sim/ctl (String JSON): {"pose": [x, y, yaw]} đặt lại xe · {"init": 1} gửi vị trí ban đầu cho AMCL · {"obst": [[x, y, nửa_cạnh], ...]} vật cản
 {"keya_loi": [motor 0/1, bit]} · {"keya_dut": true/false} đứt dây (chỉ khi keya:=true)
/sim/truth (String JSON): [t, x, y, yaw, v, w, lệnh_v, lệnh_w] vị trí THẬT, để đo sai số.
"""
import json
import math

import numpy as np
import rclpy
from rclpy.node import Node
from geometry_msgs.msg import Twist, PoseWithCovarianceStamped
from nav_msgs.msg import Odometry
from sensor_msgs.msg import BatteryState, Imu, LaserScan
from std_msgs.msg import String
from agv_interfaces.msg import PlcIoState

from agv_sim import world as G
from agv_sim.keya_gia import KeyaGia


class Xe(Node):
    def __init__(self):
        super().__init__("fake_robot")
        P = lambda n, d: self.declare_parameter(n, d).value
        self.x, self.y, self.yaw = P("x", 0.0), P("y", 0.0), P("yaw", 0.0)
        self.tau, self.amax, self.alpha = P("tau", 0.15), P("amax", 1.0), P("alphamax", 2.0)
        self.kr, self.ks = P("sai_ban_kinh", 1.005), P("sai_khoang_banh", 1.01)
        self.noise = P("nhieu_laser", 0.01)
        self.imu_on, self.odom_topics = P("imu", True), P("odom_topics", ["/odom"])
        # 4.33: keya=true -> node KEYA thật lái xe qua driver giả trên /tmp/keya_gia; xe giả không tự phát /odom nữa
        self.keya = KeyaGia(P("keya_transport", "rs485"), tau=self.tau, ramp_s=P("keya_ramp_s", 1.0)) if P("keya", False) else None
        self.gear, self.rad, self.sep = P("gear_ratio", 10.0), P("wheel_radius", 0.10), P("wheel_separation", 0.50)
        self.v = self.w = 0.0; self.cmd = (0.0, 0.0); self.cmd_t = -9.0
        self.ox = self.oy = self.oyaw = 0.0
        self.GU = np.array(G.guong()); self.che = set(); self.S0 = G.segments(); self.obst = []; self.S = self.S0
        self.rng = np.random.default_rng(1)
        self.lid = {"front_lidar": (0.9, 0.35, 0.7854), "rear_lidar": (-0.9, -0.35, 3.927)}
        self.po = [self.create_publisher(Odometry, t, 20) for t in self.odom_topics]
        self.pi = self.create_publisher(Imu, "/imu", 20)
        self.pl = {k: self.create_publisher(LaserScan, f"/{k}/scan", 10) for k in self.lid}
        self.pt = self.create_publisher(String, "/sim/truth", 20)
        self.pio = self.create_publisher(PlcIoState, "/agv/plc/io_state", 5)
        self.pb = self.create_publisher(BatteryState, "/agv/battery", 5); self.pct = P("pin", 0.85); self.amp = 0.0
        self.pinit = self.create_publisher(PoseWithCovarianceStamped, "/initialpose", 1)
        self.create_subscription(Twist, "/cmd_vel_safe", self.on_cmd, 10)
        self.create_subscription(String, "/sim/ctl", self.on_ctl, 10)
        self.t = self.now(); self.k = 0
        self.create_timer(0.02, self.tick); self.create_timer(0.05, self.scan)

    def now(self): return self.get_clock().now().nanoseconds * 1e-9

    def on_cmd(self, m): self.cmd = (m.linear.x, m.angular.z); self.cmd_t = self.now()

    def on_ctl(self, m):
        d = json.loads(m.data)
        self.pct = min(1.0, max(0.0, float(d.get("pin", self.pct))))      # 5.1: thử tự về sạc: {"pin": 0.2}, {"dong": 5.0} = đang sạc 5 A
        self.amp = float(d.get("dong", self.amp))
        if "obst" in d:
            self.obst = d["obst"]; s = [self.S0]
            for x, y, r in self.obst:
                s.append(np.array([[a[0], a[1], b[0], b[1]] for a, b in G.box(x - r, y - r, x + r, y + r)]))
            self.S = np.concatenate(s)
        if "che_guong" in d:                                     # 5.5: {"che_guong": [0, 5]} = che các gương này (số thứ tự trong world.guong())
            self.che = {int(i) for i in d["che_guong"]}
        if self.keya and "keya_loi" in d:
            i, b = d["keya_loi"]; self.keya.fault[i] = 0 if b < 0 else 1 << b
        if self.keya and "keya_dut" in d:
            self.keya.cut = bool(d["keya_dut"])
        if "pose" in d:
            self.x, self.y, self.yaw = d["pose"]; self.v = self.w = 0.0
        if d.get("init"):
            p = PoseWithCovarianceStamped(); p.header.frame_id = "map"; p.header.stamp = self.get_clock().now().to_msg()
            e = d.get("err", [0, 0, 0])
            p.pose.pose.position.x, p.pose.pose.position.y = self.x + e[0], self.y + e[1]
            p.pose.pose.orientation.z, p.pose.pose.orientation.w = math.sin((self.yaw + e[2]) / 2), math.cos((self.yaw + e[2]) / 2)
            p.pose.covariance[0] = p.pose.covariance[7] = 0.04; p.pose.covariance[35] = 0.01
            self.pinit.publish(p)

    def tick(self):
        t = self.now(); dt = min(0.1, max(1e-4, t - self.t)); self.t = t; self.k += 1
        cv, cw = self.cmd if t - self.cmd_t < 0.25 else (0.0, 0.0)       # KEYA: command_timeout 0.25
        if self.keya:
            self.keya.step(dt)
            l, r = (n / self.gear / 60.0 * 2 * math.pi * self.rad for n in self.keya.rpm)
            self.v, self.w = (l + r) / 2 / self.kr, (r - l) / self.sep / self.ks      # encoder đo dư kr, ks lần so với thật
        else:
            a = 1 - math.exp(-dt / self.tau)
            self.v += max(-self.amax * dt, min(self.amax * dt, (cv - self.v) * a))
            self.w += max(-self.alpha * dt, min(self.alpha * dt, (cw - self.w) * a))
        ym = self.yaw + self.w * dt / 2
        self.x += self.v * math.cos(ym) * dt; self.y += self.v * math.sin(ym) * dt
        self.yaw = math.atan2(math.sin(self.yaw + self.w * dt), math.cos(self.yaw + self.w * dt))
        mv = self.v * self.kr + self.rng.normal(0, .002) * (abs(self.v) > .001); mw = self.w * self.ks + self.rng.normal(0, .002) * (abs(self.w) > .001)
        self.oyaw += mw * dt; self.ox += mv * math.cos(self.oyaw) * dt; self.oy += mv * math.sin(self.oyaw) * dt
        st = self.get_clock().now().to_msg()
        o = Odometry(); o.header.stamp = st; o.header.frame_id = "odom"; o.child_frame_id = "base_footprint"
        o.pose.pose.position.x, o.pose.pose.position.y = self.ox, self.oy
        o.pose.pose.orientation.z, o.pose.pose.orientation.w = math.sin(self.oyaw / 2), math.cos(self.oyaw / 2)
        o.twist.twist.linear.x, o.twist.twist.angular.z = mv, mw
        o.twist.covariance[0], o.twist.covariance[35] = .02, .05
        for p in (() if self.keya else self.po): p.publish(o)
        if self.imu_on:
            i = Imu(); i.header.stamp = st; i.header.frame_id = "imu_link"; i.angular_velocity.z = self.w + self.rng.normal(0, .002)
            i.angular_velocity_covariance[8] = .0004; self.pi.publish(i)
        self.pt.publish(String(data=json.dumps([round(t, 3), round(self.x, 4), round(self.y, 4), round(self.yaw, 5), round(self.v, 4), round(self.w, 4), cv, cw])))
        if self.k % 10 == 0:
            m = PlcIoState()
            if hasattr(m, "pio_in_mask"): m.pio_in_mask = 2
            self.pio.publish(m)
            b = BatteryState(); b.percentage = self.pct; b.voltage = 26.0; b.current = self.amp; b.present = True; self.pb.publish(b)

    def scan(self):
        n = 320; a = np.linspace(-2.35619, 2.35619, n); c, s = math.cos(self.yaw), math.sin(self.yaw); st = self.get_clock().now().to_msg()
        for k, (lx, ly, lw) in self.lid.items():
            gu = np.array([g for i, g in enumerate(self.GU) if i not in self.che]).reshape(-1, 4); th = a + self.yaw + lw
            r, ix = G.raycast(np.concatenate([gu, self.S]), self.x + c * lx - s * ly, self.y + s * lx + c * ly, th, 20.0, idx=True)
            sang = np.where(ix < len(gu), 900.0 * np.sin(th) ** 2, 40.0) * np.isfinite(r)      # gương phẳng: nhìn xiên thì tối (mọi mặt băng tải song song trục x)
            r = r + self.rng.normal(0, self.noise, n)
            m = LaserScan(); m.header.stamp = st; m.header.frame_id = k
            m.angle_min, m.angle_max, m.angle_increment = -2.35619, 2.35619, 4.71238 / (n - 1)
            m.scan_time, m.range_min, m.range_max = 0.05, 0.1, 20.0
            m.ranges = np.where(np.isfinite(r), r, np.inf).astype(np.float32).tolist()
            m.intensities = np.maximum(0.0, sang + self.rng.normal(0, 4.0, n)).astype(np.float32).tolist(); self.pl[k].publish(m)


def main(args=None):
    rclpy.init(args=args)
    node = Xe()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    node.destroy_node()
    rclpy.try_shutdown()


if __name__ == "__main__":
    main()
