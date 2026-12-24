"""Chạy riêng tiến trình vì mock_ros thay rclpy. 5.2.0: phanh tay cầm trong safety_monitor thật."""
import os, sys, json, time
HERE = os.path.dirname(os.path.abspath(__file__)); sys.path.insert(0, os.path.join(HERE, "..")); sys.path.insert(0, HERE)
import mock_ros as M
M.install()
import numpy as np
M.Node.declare_parameter = lambda s, n, v: s._p.__setitem__(n, "/khong/co.json" if n in ("profile_file", "motion_profile_file") else (False if n == "use_tf" else v))
from hiep_robot2 import safety_monitor_node as S
from hiep_robot2.safety_logic import Profile
clk = [50.0]; S.time = type("T", (), {"monotonic": staticmethod(lambda: clk[0]), "time": staticmethod(time.time)})
n = S.SafetyMonitorNode(); n.base_frame = "laser"; n.profile = Profile.from_dict({"name": "t", "length_m": 1.0, "width_m": 0.7}); n.profile.speed_guard["enabled"] = False
class Buf:
    def lookup_transform(s, *a): raise RuntimeError
n._tf_buffer = Buf(); s = M.Scan(); s.header.frame_id = "laser"; s.angle_min = -np.pi; s.angle_increment = np.pi / 360; s.range_min = .05; s.range_max = 20.; s.ranges = [15.] * 720
def run(sec, cmd=.8, brake=None):
    for _ in range(round(sec / .05)):
        clk[0] += .05; n._scan_cb(s); m = M.Twist(); m.linear.x = cmd; n._cmd_cb(m)
        if brake: n._brake_cb(M.String(json.dumps(brake)))
        n._tick()
    return n.out_pub.sent[-1].linear.x
for prof in (None, {"accel_mps2": .3, "decel_mps2": .3, "decel_coef": .8, "decel_ramp_s": 2.0}):
    if prof: n.shaper.set_profile(prof)
    v = run(6); assert abs(v - .8) < 1e-6, v
    k = len(n.out_pub.sent); v = run(.3, brake={"id": "gamepad", "active": True, "ttl": .4}); assert .3 < v < .6, ("hãm có dốc, không giật", v)
    assert run(.5, brake={"id": "gamepad", "active": True, "ttl": .4}) == 0, "Nav2 vẫn gửi 0,8 mà xe đứng"
    assert max(o.linear.x for o in n.out_pub.sent[k:]) <= .8; assert run(.3) == 0 and run(3) > .5, "hết phanh (quá ttl) xe chạy lại"
run(4); run(.5, brake={"id": "gamepad", "active": False, "lease": .4}); assert n.out_pub.sent[-1].linear.x > .7
assert run(1.5) == 0, "đang cầm lái mà chương trình tay cầm chết: tự hãm"; assert run(3) > .3, "chỉ giữ 2 giây"
run(1, brake={"id": "gamepad", "active": False, "lease": .4}); run(.05, brake={"id": "gamepad", "active": False, "lease": 0}); assert run(1) > .5, "thả đúng cách: không hãm oan"
for bad in ("[]", '{"active":true,"ttl":"x"}', "zz", '{"active":true,"ttl":NaN}'): n._brake_cb(M.String(bad))
assert not n.brake.is_on(clk[0]); n._publish_state(); assert json.loads(n.state_pub.sent[-1].data)["brake"] is False; print("BRAKE NODE OK")
