"""4.27.0 — safety_monitor + motion_shaper: hãm êm theo hồ sơ, an toàn vẫn cắt NGAY, docking bỏ hệ số."""
import json, os, sys, tempfile, types
HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, os.path.join(HERE, "..")); sys.path.insert(0, HERE)
import mock_ros as M
M.install()
import numpy as np
import hiep_robot2.safety_monitor_node as SMN

CLOCK = [100.0]
DT = 1.0 / 30.0
_REAL_TIME = SMN.time


def _fake_clock(fn):
    """Đồng hồ giả CHỈ trong lúc chạy test này (các test dạng script khác dùng chung tiến trình)."""
    def wrapper(*a, **k):
        SMN.time = types.SimpleNamespace(monotonic=lambda: CLOCK[0])
        try:
            return fn(*a, **k)
        finally:
            SMN.time = _REAL_TIME
    wrapper.__name__ = fn.__name__
    return wrapper


def _node(motion_file):
    d = tempfile.mkdtemp(); prof = d + "/robot_profile.json"
    P = {"length_m": 1.8, "width_m": 0.7, "lidar_x_m": 0.9, "lidar_y_m": 0.0,
         "stop": {"front": 0.25, "rear": 0.25, "left": 0.1, "right": 0.1},
         "slow": {"front": 1.0, "rear": 0.6, "left": 0.4, "right": 0.4},
         "speed_guard": {"enabled": False}}
    json.dump({"active": "A", "profiles": {"A": P}}, open(prof, "w"))
    vals = {"profile_file": prof, "use_tf": False, "motion_profile_file": motion_file, "hold_s": 0.0}
    M.Node.declare_parameter = lambda s, n, v: s._p.__setitem__(n, vals.get(n, v))
    return SMN.SafetyMonitorNode()


def scan(front_m=None):
    s = M.Scan(); s.header.frame_id = "laser"
    s.angle_min = -np.pi; s.angle_increment = np.pi / 180; s.range_min = 0.05; s.range_max = 20.0
    r = np.full(360, 15.0)
    if front_m is not None:
        r[178:183] = front_m
    s.ranges = list(r); return s


def tick(n, lin, ang=0.0, front=None):
    CLOCK[0] += DT
    n._scan_cb(scan(front))
    m = M.Twist(); m.linear.x, m.angular.z = lin, ang; n._cmd_cb(m)
    n._tick()
    o = n.out_pub.sent[-1]
    return o.linear.x, o.angular.z


@_fake_clock
def test_without_profile_file_behaviour_unchanged():
    n = _node("/nonexistent/motion_profile.json")
    assert not n.shaper.active
    tick(n, 0.0)
    assert tick(n, 0.5, 0.2) == (0.5, 0.2)


@_fake_clock
def test_soft_profile_then_hard_safety_cut_then_soft_restart():
    f = tempfile.mkdtemp() + "/motion_profile.json"
    json.dump({"active": "tall", "profiles": [
        {"id": "empty", "name": "Không tải", "accel_mps2": 0.5, "decel_mps2": 0.5},
        {"id": "tall", "name": "Hàng cao", "accel_mps2": 0.5, "decel_mps2": 0.5, "angular_accel_rps2": 1.0,
         "accel_coef": 1.0, "decel_coef": 1.0, "accel_ramp_s": 1.0, "decel_ramp_s": 1.0}]}, open(f, "w"))
    n = _node(f)
    assert n.shaper.active and n.shaper.p["name"] == "Hàng cao"
    tick(n, 0.0)
    v = [tick(n, 0.8)[0] for _ in range(90)]
    assert v[0] < 0.005 and 0.0 < v[10] < v[40] < 0.8 and v[-1] == 0.8, v[:5]
    # người bước vào vùng dừng: cắt NGAY về 0 (không làm êm)
    assert tick(n, 0.8, front=0.15)[0] == 0.0
    # hết vật cản: tăng tốc lại từ 0, êm
    assert tick(n, 0.8)[0] < 0.005
    # mất nguồn lệnh khi đang chạy: hãm thẳng ở mức max (không theo hệ số 1)
    for _ in range(90):
        tick(n, 0.8)
    for _ in range(16):                               # 0.53 s không có lệnh mới (> cmd_timeout 0.5 s)
        CLOCK[0] += DT
        n._scan_cb(scan()); n._tick()
    v = []
    for _ in range(3):
        CLOCK[0] += DT
        n._scan_cb(scan()); n._tick()
        v.append(n.out_pub.sent[-1].linear.x)
    assert abs((v[0] - v[2]) - 2 * 0.5 * DT) < 1e-3, "lệnh quá hạn -> giảm tốc max ngay, không theo hệ số"
    n._publish_state()
    st = json.loads(n.state_pub.sent[-1].data)
    assert st["motion"]["profile"] == "Hàng cao"


@_fake_clock
def test_live_profile_topic_and_docking_precise():
    n = _node("/nonexistent/motion_profile.json")
    msg = M.String() if hasattr(M, "String") else types.SimpleNamespace()
    msg.data = json.dumps({"name": "Hàng nhẹ", "accel_mps2": 0.5, "decel_mps2": 0.5,
                           "accel_coef": 1.0, "decel_coef": 1.0})
    n._motion_cb(msg)
    assert n.shaper.active and n.shaper.p["name"] == "Hàng nhẹ"
    tick(n, 0.0)
    n.bypass.update(CLOCK[0], {"id": "dock", "ttl": 3.0, "rects": [[0, 1, 0.3, 0.6]], "max_linear": 0.1})
    v = tick(n, 0.08)[0]
    assert abs(v - 0.5 * DT) < 1e-6, "docking: bỏ hệ số, dùng ngay gia tốc max"


if __name__ == "__main__":
    test_without_profile_file_behaviour_unchanged()
    test_soft_profile_then_hard_safety_cut_then_soft_restart()
    test_live_profile_topic_and_docking_precise()
    print("OK")
