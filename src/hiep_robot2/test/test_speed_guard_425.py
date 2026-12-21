"""4.25 — tốc độ theo khoảng trống (speed_guard) + tích hợp safety_monitor (mock ROS)."""
import json, math, os, sys, tempfile, types
HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, os.path.join(HERE, "..")); sys.path.insert(0, HERE)
import numpy as np
from hiep_robot2 import speed_guard as SG

g = SG.GuardCfg()                                       # 0.3 m/s², 0.3 s, lề 0.15 m, tầm 3 m
# quãng dừng và nghịch đảo khớp nhau
for v in (0.3, 0.8, 1.2, 2.0):
    d = SG.stopping_distance(v, g)
    assert abs(SG.allowed_speed(d, g) - v) < 1e-9, v
assert SG.allowed_speed(0.10, g) == 0.0, "trong lề: phải dừng"
c = SG.speed_ceiling(g); print("trần với 0.3 m/s², tầm 3 m: %.3f m/s" % c)
assert 1.21 < c < 1.23
g2 = SG.GuardCfg.from_dict({"decel_mps2": 1.0})
print("trần với 1.0 m/s²: %.3f m/s" % SG.speed_ceiling(g2)); assert SG.speed_ceiling(g2) >= 1.99
assert SG.GuardCfg.from_dict({"decel_mps2": 99, "range_m": -1}).decel_mps2 == 3.0

# hành lang: chỉ vật trong đường đi của thân xe
fp = (-0.9, 0.9, -0.35, 0.35)
pts = np.array([[2.0, 0.0], [1.2, 0.8], [-1.5, 0.3], [5.0, 0.0]])
df, dr = SG.clearances(pts, fp, 0.10, 3.0)
assert abs(df - 1.1) < 1e-9 and abs(dr - 0.6) < 1e-9, (df, dr)
assert SG.clearances(None, fp, 0.1, 3.0) == (3.0, 3.0)

# guard: chỉ hạ, đúng chiều, tốc độ đo vượt -> 0
lin, ang, info = SG.guard(2.0, 0.3, 3.0, 3.0, g)
assert abs(lin - c) < 1e-3 and ang == 0.3 and info["limited"]
lin, _, _ = SG.guard(0.5, 0.0, 3.0, 3.0, g); assert lin == 0.5
lin, _, _ = SG.guard(-0.5, 0.0, 3.0, 0.3, g); assert -0.5 < lin < 0 , lin
lin, _, _ = SG.guard(0.4, 0.0, 0.3, 3.0, g); assert lin < 0.4
lin, _, info = SG.guard(0.3, 0.0, 0.6, 3.0, g, measured_lin=1.0); assert lin == 0.0 and info["overspeed"]
lin, _, _ = SG.guard(1.0, 0.0, 3.0, 3.0, g, extra_cap=0.5); assert lin == 0.5
lin, _, _ = SG.guard(1.5, 0.0, 0.2, 0.2, SG.GuardCfg.from_dict({"enabled": False})); assert lin == 1.5

# ---------------------------------------------------------------- node (mock ROS)
import mock_ros as M
M.install()
from hiep_robot2.safety_monitor_node import SafetyMonitorNode
from hiep_robot2.safety_logic import Profile
d = tempfile.mkdtemp(); prof = d + "/robot_profile.json"
P = {"length_m": 1.8, "width_m": 0.7, "lidar_x_m": 0.0, "lidar_y_m": 0.0,
     "stop": {"front": 0.25, "rear": 0.25, "left": 0.1, "right": 0.1}, "slow": {"front": 1.0, "rear": 0.6, "left": 0.4, "right": 0.4},
     "speed_guard": {"decel_mps2": 1.0, "range_m": 3.0}}
json.dump({"active": "A", "profiles": {"A": P}}, open(prof, "w"))
M.Node.declare_parameter = lambda s, n, v: s._p.__setitem__(n, prof if n == "profile_file" else (False if n == "use_tf" else v))
n = SafetyMonitorNode()
n.debounce.__init__(0.0)
assert n.profile.speed_guard["decel_mps2"] == 1.0
sig0 = n.profile.signature()
assert Profile.from_dict(dict(P, speed_guard={"decel_mps2": 0.5})).signature() != sig0, "đổi giảm tốc phải đổi chữ ký"


def scan(front_m=None):
    s = M.Scan(); s.header.frame_id = "laser"
    s.angle_min = -np.pi; s.angle_increment = np.pi / 180; s.range_min = 0.05; s.range_max = 20.0
    r = np.full(360, 15.0)
    if front_m is not None: r[178:183] = front_m
    s.ranges = list(r); return s
def command(lin, ang=0.0):
    m = M.Twist(); m.linear.x, m.angular.z = lin, ang; n._cmd_cb(m)
def out():
    n._tick(); o = n.out_pub.sent[-1]; return round(o.linear.x, 3), round(o.angular.z, 3)

n._scan_cb(scan()); command(2.0); o = out(); print("đường trống, lệnh 2.0 ->", o)
assert 1.99 <= o[0] <= 2.0
n._scan_cb(scan(front_m=0.9 + 2.0)); command(2.0); o = out(); print("người cách mũi xe 2.0 m ->", o)
assert 1.2 < o[0] < 1.8
n._scan_cb(scan(front_m=0.9 + 1.2)); command(2.0); o = out(); print("người cách 1.2 m (vùng tĩnh chưa chạm) ->", o)
assert 0.15 < o[0] < 1.2
# tốc độ đo còn cao hơn mức cho phép -> lệnh 0
n._odom_cb(types.SimpleNamespace(twist=types.SimpleNamespace(twist=types.SimpleNamespace(linear=types.SimpleNamespace(x=1.9)))))
command(2.0); assert out()[0] == 0.0
n._odom_lin = None
# bypass (docking) loại vật trong vùng bypass khỏi phép tính
import time as _t
n.bypass.update(_t.monotonic(), {"id": "dock", "active": True, "ttl": 2.0, "rects": [[0.9, 2.5, -0.5, 0.5]], "max_linear": 0.3})
command(0.2); o = out(); print("đang docking, vật nằm trong vùng bypass ->", o); assert o[0] == 0.2
n.bypass.update(_t.monotonic(), {"id": "dock", "active": False})
# định vị kém / mất
n._scan_cb(scan()); n._loc_cb(M.String(json.dumps({"state": "degraded"}))); command(2.0); assert out()[0] == 0.5
n._loc_cb(M.String(json.dumps({"state": "lost"}))); command(2.0); assert out()[0] == n.profile.slow_linear_mps
n._loc_cb(M.String(json.dumps({"state": "ok"}))); command(2.0); assert out()[0] > 1.9
n._publish_state(); st = json.loads(n.state_pub.sent[-1].data)
assert st["guard"]["ceiling"] >= 1.99 and st["localization"] == "ok" and "d_front" in st["guard"], st["guard"]
print("SPEED GUARD OK")
