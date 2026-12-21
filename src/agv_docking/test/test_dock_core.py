"""4.23 — lõi docking: dò mặt băng tải, lùi song song đạt 2 cm / 0.5°, các lỗi D01–D05, undock."""
import math, os, sys
sys.path.insert(0, os.path.dirname(__file__)); sys.path.insert(0, os.path.join(os.path.dirname(__file__), ".."))
from agv_docking.detect import LidarLineDetector, QrDetector
from agv_docking import dock_core as dc
from agv_docking.profile import DockProfile
from sim_util import World, drive

DT = 0.05


def run(ctl, det, world, pose, ready=True, obstacle=lambda t: False, tmax=120.0, undock=False):
    t = 0.0
    (ctl.start_undock if undock else ctl.start_dock)(t, pose)
    while t < tmax:
        m = det.measure(world.scan(pose))
        out = ctl.step(t, pose, m, ready=ready, obstacle=obstacle(t))
        if out.state in (dc.DONE, dc.FAILED):
            return pose, out
        pose = drive(pose, out.v, out.w, DT)
        t += DT
    return pose, out


def test_detector_measures_face():
    p = DockProfile()
    m = LidarLineDetector(p).measure(World(face_y=0.80).scan((0.0, 0.0, math.radians(3))))
    assert m.ok and abs(m.lateral_m - 0.80 * math.cos(math.radians(3))) < 0.005
    assert abs(m.angle_rad - math.radians(-3)) < math.radians(0.3), "robot quay trái 3° -> mặt băng tải nghiêng -3°"
    assert not LidarLineDetector(DockProfile(side="right")).measure(World().scan((0, 0, 0))).ok, "sai phía"
    assert QrDetector().measure().ok is False


def test_reverse_dock_reaches_2cm_05deg_from_offset_start():
    p = DockProfile(target_lateral_m=0.80, approach_dist_m=1.2, require_ready=False)
    pose, out = run(dc.DockController(p), LidarLineDetector(p), World(face_y=0.80), (0.0, -0.06, math.radians(2.5)))
    lat = 0.80 - pose[1]
    assert out.state == dc.DONE, out
    assert abs(lat - 0.80) <= 0.02 and abs(math.degrees(pose[2])) <= 0.5, (pose, out)
    assert abs(pose[0] - (-1.2 * math.cos(math.radians(2.5)))) < 0.05, "đã lùi (x giảm)"


def test_reflector_sets_longitudinal_stop():
    # dạy: robot đứng đúng chỗ tại x = -1.0, phản quang ở x_world = -0.3 -> x trong khung robot = +0.7
    p = DockProfile(target_lateral_m=0.80, approach_dist_m=1.6, reflector_intensity_min=100, require_ready=False)
    w = World(face_y=0.80, refl_x=-0.3)
    taught = dc.DockController(p).teach(LidarLineDetector(p).measure(w.scan((-1.0, 0.0, 0.0))))
    assert taught["ok"] and abs(taught["target_reflector_x_m"] - 0.7) < 0.02
    p2 = DockProfile.from_dict(taught, base=p)
    pose, out = run(dc.DockController(p2), LidarLineDetector(p2), w, (0.0, 0.02, 0.0))
    assert out.state == dc.DONE and abs(pose[0] - (-1.0)) <= 0.02, (pose, out)


def test_right_side_and_forward():
    p = DockProfile(side="right", approach="forward", target_lateral_m=0.9, require_ready=False)
    pose, out = run(dc.DockController(p), LidarLineDetector(p), World(face_y=0.9, side=-1), (0.0, 0.04, math.radians(-2)))
    assert out.state == dc.DONE and abs(pose[1]) <= 0.02 and pose[0] > 0.9, (pose, out)


def test_failures():
    p = DockProfile(require_ready=True, ready_timeout_s=2)
    _, out = run(dc.DockController(p), LidarLineDetector(p), World(), (0, 0, 0), ready=False)
    assert out.state == dc.FAILED and dc.DockController  # D01
    p = DockProfile(require_ready=False)
    _, out = run(dc.DockController(p), LidarLineDetector(p), World(face_y=5.0), (0, 0, 0))
    ctl = dc.DockController(p)
    run(ctl, LidarLineDetector(p), World(face_y=5.0), (0, 0, 0))
    assert ctl.error_code == "D02"
    ctl = dc.DockController(DockProfile(require_ready=False, obstacle_timeout_s=1, target_lateral_m=0.8))
    run(ctl, LidarLineDetector(ctl.p), World(), (0, 0, 0), obstacle=lambda t: t > 0.5)
    assert ctl.error_code == "D04"
    ctl = dc.DockController(DockProfile(v_max=0.5))
    ctl.start_dock(0, (0, 0, 0))
    assert ctl.error_code == "D06"


def test_blind_mode_and_undock():
    p = DockProfile(require_ready=False, allow_blind=True, approach_dist_m=0.8)
    pose, out = run(dc.DockController(p), LidarLineDetector(p), World(face_y=9.0), (0, 0, 0))
    assert out.state == dc.DONE and abs(pose[0] + 0.8) <= 0.02
    pose2, out2 = run(dc.DockController(p), LidarLineDetector(p), World(face_y=9.0), pose, undock=True)
    assert out2.state == dc.DONE and abs(pose2[0]) <= 0.02


def test_corridor():
    p = DockProfile()
    assert dc.corridor_blocked([(-1.05, 0.1, 0)] * 3, -1, p)
    assert not dc.corridor_blocked([(-1.05, 0.8, 0)] * 3, -1, p), "băng tải ở hông không tính là vật cản"
    assert not dc.corridor_blocked([(1.05, 0.1, 0)] * 3, -1, p)


def test_with_actuator_lag_and_noisier_lidar():
    """Trễ chấp hành 0.2 s + giới hạn gia tốc 0.3 m/s² + nhiễu laser 8 mm: vẫn đạt (có thể phải thử lại)."""
    p = DockProfile(target_lateral_m=0.80, approach_dist_m=1.2, require_ready=False)
    ctl, det, w = dc.DockController(p), LidarLineDetector(p), World(face_y=0.80, noise=0.008, seed=3)
    pose, t, v, wz, q = (0.0, 0.07, math.radians(-3)), 0.0, 0.0, 0.0, []
    ctl.start_dock(0, pose)
    while t < 120:
        out = ctl.step(t, pose, det.measure(w.scan(pose)), ready=True)
        if out.state in (dc.DONE, dc.FAILED):
            break
        q.append((out.v, out.w))
        cv, cw = q.pop(0) if len(q) > 4 else (0.0, 0.0)
        v += max(-0.3 * DT, min(0.3 * DT, cv - v))
        wz += max(-1.0 * DT, min(1.0 * DT, cw - wz))
        pose = drive(pose, v, wz, DT)
        t += DT
    assert out.state == dc.DONE, (out, ctl.error_code, ctl.detail)
    assert abs(0.8 - pose[1] - 0.8) <= 0.02 and abs(math.degrees(pose[2])) <= 0.5, (pose, ctl.result)


def test_rear_end_docking_reverse_into_conveyor_end():
    """Đuôi xe lùi thẳng vào đầu băng tải (mặt vuông góc phía sau)."""
    import random as _r

    def scan_end(pose, face_x=-3.0, half=0.45, cy=0.05):
        x, y, yaw = pose
        pts = []
        rng = _r.Random(5)
        for k in range(120):
            wy = cy - half + 2 * half * k / 119
            dx, dy = face_x - x, wy - y
            c, s = math.cos(-yaw), math.sin(-yaw)
            pts.append((c * dx - s * dy + rng.gauss(0, 0.003), s * dx + c * dy + rng.gauss(0, 0.003), 10.0))
        return pts
    p = DockProfile(side="rear", approach="reverse", target_lateral_m=1.05, target_center_m=0.0, target_angle_rad=0.0,
                    require_ready=False, roi_lateral_m=(0.3, 2.5))
    det = LidarLineDetector(p)
    m = det.measure(scan_end((0.0, 0.0, 0.0)))
    assert m.ok and abs(m.lateral_m - 3.0) < 0.01 and abs(m.center_m - 0.05) < 0.01
    ctl = dc.DockController(p)
    pose, t = (0.0, 0.0, math.radians(2.0)), 0.0
    ctl.start_dock(0, pose)
    while t < 120:
        out = ctl.step(t, pose, det.measure(scan_end(pose)), ready=True)
        if out.state in (dc.DONE, dc.FAILED):
            break
        pose = drive(pose, out.v, out.w, DT)
        t += DT
    assert out.state == dc.DONE, (out, ctl.error_code, ctl.detail)
    assert abs(pose[0] - (-3.0 + 1.05)) <= 0.02 and abs(pose[1] - 0.05) <= 0.02 and abs(math.degrees(pose[2])) <= 0.5, pose
    assert dc.DockController(DockProfile(side="rear", approach="forward")).p.validate()


def test_bypass_rect_only_covers_conveyor_band():
    left = dc.bypass_rect(DockProfile(side="left"), 0.95, 0.40)
    assert left[2] > 0.3 and left[3] < 0.9 and left[0] < -0.95 and left[1] > 0.95
    right = dc.bypass_rect(DockProfile(side="right"), 0.95, 0.40)
    assert right[3] < -0.3
    rear = dc.bypass_rect(DockProfile(side="rear", approach="reverse", approach_dist_m=1.0), 0.95, 0.40)
    assert rear[1] < -0.9 and rear[0] < -2.0 and rear[2] == -0.6
