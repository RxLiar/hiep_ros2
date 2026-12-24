"""Chạy riêng tiến trình vì mock_ros thay rclpy."""
import os, sys, types
HERE = os.path.dirname(os.path.abspath(__file__)); sys.path.insert(0, os.path.join(HERE, "..")); sys.path.insert(0, HERE)
import mock_ros as M
M.install()
import numpy as np
M.Node.declare_parameter = lambda s, n, v: s._p.__setitem__(n, "/khong/co.json" if n == "profile_file" else (False if n == "use_tf" else v))
from hiep_robot2.safety_monitor_node import SafetyMonitorNode
from hiep_robot2.safety_logic import Profile
n = SafetyMonitorNode(); n.base_frame = "laser"
n.profile = Profile.from_dict({"name": "t", "length_m": 1.8, "width_m": 0.7, "stop": {"front": 0.25, "rear": 0.25, "left": 0.1, "right": 0.1}, "slow": {"front": 1, "rear": .6, "left": .4, "right": .4}}); n.debounce.__init__(0.0)
class Buf:
    def lookup_transform(s, *a): raise RuntimeError
n._tf_buffer = Buf()
s = M.Scan(); s.header.frame_id = "laser"; s.angle_min = -np.pi; s.angle_increment = np.pi / 360; s.range_min = .05; s.range_max = 20.
y = n.profile.footprint_rect()[3] + .07; a = s.angle_min + s.angle_increment * np.arange(720); s.ranges = [float(y / np.sin(t)) if np.sin(t) > .05 else 15. for t in a]
def out(lin, ang, esc, manual):
    n._manual = manual; n.escape._items.clear(); n._scan_cb(s); m = M.Twist(); m.linear.x, m.angular.z = lin, ang; n._cmd_cb(m)
    if esc: n._escape_cb(M.String('{"id":"hmi_teleop","active":true,"ttl":0.4}'))
    n._tick(); o = n.out_pub.sent[-1]; return round(o.linear.x, 3), round(o.angular.z, 3)
assert n._mode() == "no_scan"; print(out(.5, 0, False, True), n._mode())
assert n._mode() == "stop" and out(.5, 0, False, True) == (0, 0), "không có yêu cầu thoát kẹt: đứng yên như cũ"
assert out(.5, 0, True, False) == (0, 0), "xe đang AUTO: Nav2 không được hưởng"
v = out(.5, 0, True, True)[0]; assert 0 < v <= .15, v
assert 0 < out(.5, 0, True, None)[0] <= .15, "không có mode_manager vẫn thoát được"
assert out(0, .5, True, True) == (0, .2), "5.2.2: quay về phía tường vẫn được, chậm hơn"
n._bumper["left"] = True; assert out(.5, 0, True, True) == (.1, 0) and out(-.5, .5, True, None) == (-.1, .2), "chạm bumper: lái tay được, chậm"
assert out(.5, 0, True, False) == (0, 0) and out(.5, 0, False, True) == (0, 0), "AUTO hoặc không giữ joystick: bumper vẫn chặn"
n._plc_seen = True; n.stop_if_plc_lost_after_seen = True; assert out(.5, 0, True, True) == (0, 0), "mất PLC: không biết dừng khẩn, vẫn chặn"; n._plc_seen = False; n.require_plc_online = False
n._stop_button_active = True; assert out(.5, 0, True, True) == (0, 0); n._stop_button_active = False
n._bumper["left"] = False; n._bumper_hold_until = 0
import time as _t; n._scan_keep = dict(n._scans); cb = n._scan_cb; n._scan_cb = lambda s: None; n._scans.clear()
assert n._mode() == "no_scan" and out(.5, 0, True, True) == (.1, 0) and out(.5, 0, True, False) == (0, 0), "mất lidar: lái tay chậm, AUTO chặn"; n._scan_cb = cb
n._publish_state()
n._estop_active = True; assert out(.5, 0, True, True) == (0, 0); print("ESCAPE NODE OK")
