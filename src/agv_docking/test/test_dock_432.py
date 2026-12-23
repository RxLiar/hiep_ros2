"""4.32 — bù lệch điểm chờ, làm lại khi đã vào nửa đường, đi đường của bộ phân xử lệnh khi có mode_manager."""
import json, math, os, sys, types
HERE = os.path.dirname(__file__)
sys.path.insert(0, HERE); sys.path.insert(0, os.path.join(HERE, ".."))
from test_dock_node import M, N, World, make, odom, run, status
from agv_docking.profile import DockProfile

PROF = json.dumps({"target_lateral_m": 0.8, "approach_dist_m": 1.0, "require_ready": False})


def tf_at(n, x, y):
    tr = types.SimpleNamespace(translation=types.SimpleNamespace(x=x, y=y), rotation=None)
    n._tf_buf = types.SimpleNamespace(lookup_transform=lambda *a, **k: types.SimpleNamespace(transform=tr))
    sys.modules.setdefault("rclpy.time", types.SimpleNamespace(Time=lambda: None))


def dock(n, pose, wait=None):
    odom(n, pose)
    n.subs["/agv/dock/command"](M.String(data=json.dumps({"id": "A", "cmd": "dock", "wait_pose": wait})))
    n._tf_buf = None
    p = run(n, World(face_y=0.8), pose)
    assert status(n)[-1]["state"] == "DONE", status(n)[-1]
    return p


def test_overshoot_of_waiting_point_is_compensated():
    for off in (0.07, -0.06):
        n = make(profile_json=PROF); tf_at(n, 5.0 + off, 2.0)
        p = dock(n, (off, 0.0, 0.0), wait=[5.0, 2.0, 0.0])
        assert abs(p[0] - (-1.0)) < 0.01, "phải tới đúng vị trí nhận hàng dù dừng lệch điểm chờ"


def test_without_wait_pose_behaves_as_before():
    n = make(profile_json=PROF)
    assert abs(dock(n, (0.07, 0.0, 0.0))[0] - (-0.93)) < 0.01


def test_retry_from_half_way_does_not_go_too_deep():
    n = make(profile_json=PROF); tf_at(n, 4.4, 2.0)             # lần trước lỗi khi đã lùi 0,6 m
    p = dock(n, (-0.6, 0.0, 0.0), wait=[5.0, 2.0, 0.0])
    assert abs(p[0] - (-1.0)) < 0.01, "trước 4.32: lùi thêm đủ 1 m nữa, đâm quá vị trí"


def test_offset_sign_and_limit():
    n = make()
    rev, fwd = DockProfile(), DockProfile(approach="forward")
    tf_at(n, 1.0, 0.10)
    assert abs(n._start_offset([1.0, 0.0, math.pi / 2], rev) - 0.10) < 1e-9
    assert abs(n._start_offset([1.0, 0.0, math.pi / 2], fwd) + 0.10) < 1e-9
    assert n._start_offset([1.0, -0.5, math.pi / 2], rev) == 0.0, "lệch quá xa: không bù"


def test_uses_arbiter_topic_when_mode_manager_listens():
    n = make(profile_json=PROF)
    n._mux_pub.n_subs = 1
    odom(n, (0.0, 0.0, 0.0))
    n.subs["/agv/dock/command"](M.String(data=json.dumps({"id": "A", "cmd": "dock"})))
    from test_dock_node import scan
    scan(n, World(face_y=0.8), (0.0, 0.0, 0.0)); n.timers[0][1]()
    assert len(n.pubs["/cmd_vel_fork"].sent) == 1 and not n.pubs["/cmd_vel"].sent


def test_final_angle_is_real_with_motor_lag_and_noisy_lidar():
    """Động cơ trễ 0,3 s + laser nhiễu 2 cm: trước 4.32 báo đạt nhưng thật lệch 0,6-0,9°."""
    from agv_docking import dock_core as dc
    from agv_docking.detect import LidarLineDetector
    from sim_util import drive
    DT, bad = 0.05, []
    for seed in range(6):
        p = DockProfile(target_lateral_m=0.80, approach_dist_m=1.0, require_ready=False, max_fit_rms_m=0.03)
        ctl, det, w = dc.DockController(p), LidarLineDetector(p, inlier_m=0.05), World(face_y=0.80, noise=0.02, seed=seed)
        pose, t, v, wz = (0.0, 0.03 * (-1) ** seed, math.radians(2.0 - seed * 0.7)), 0.0, 0.0, 0.0
        ctl.start_dock(0, pose)
        while t < 90:
            out = ctl.step(t, pose, det.measure(w.scan(pose)), ready=True)
            if out.state in (dc.DONE, dc.FAILED):
                break
            v += (out.v - v) * DT / 0.3
            wz += (out.w - wz) * DT / 0.3
            pose, t = drive(pose, v, wz, DT), t + DT
        for _ in range(40):                                   # xe trôi nốt sau khi docking kết luận
            v, wz = v * (1 - DT / 0.3), wz * (1 - DT / 0.3)
            pose = drive(pose, v, wz, DT)
        assert out.state == dc.DONE, (seed, ctl.error_code, ctl.detail)
        bad.append(abs(math.degrees(pose[2])))
    assert max(bad) <= 0.55, bad
