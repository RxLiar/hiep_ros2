"""4.27.0 — bù sai số docking (dọc / ngang / góc) theo từng tác vụ, không cần dạy lại."""
import math, os, sys
sys.path.insert(0, os.path.dirname(__file__)); sys.path.insert(0, os.path.join(os.path.dirname(__file__), ".."))
from agv_docking.detect import LidarLineDetector
from agv_docking import dock_core as dc
from agv_docking.profile import DockProfile
from sim_util import World, drive
from test_dock_core import run

TIGHT = dict(tol_lateral_m=0.006, tol_long_m=0.006, require_ready=False, max_retries=3)


def test_lateral_offset_moves_robot_closer_to_conveyor():
    base = DockProfile(target_lateral_m=0.80, approach_dist_m=1.2, **TIGHT)
    off = DockProfile.from_dict({"offset_lat_m": 0.02}, base=base)
    res = {}
    for name, p in (("base", base), ("off", off)):
        pose, out = run(dc.DockController(p), LidarLineDetector(p), World(face_y=0.80, noise=0.001), (0.0, 0.0, 0.0))
        assert out.state == dc.DONE, (name, out)
        res[name] = 0.80 - pose[1]                     # khoảng cách tâm robot -> mặt băng tải
    assert abs(res["base"] - 0.80) <= 0.008 and abs(res["off"] - 0.78) <= 0.008, res


def test_long_offset_odom_and_undock_back_to_wait_point():
    p = DockProfile(target_lateral_m=0.80, approach_dist_m=1.2, offset_long_m=0.05, **TIGHT)
    ctl = dc.DockController(p)
    pose, out = run(ctl, LidarLineDetector(p), World(face_y=0.80, noise=0.001), (0.0, 0.0, 0.0))
    assert out.state == dc.DONE and abs(pose[0] - (-1.25)) <= 0.01, (pose, out)
    pose2, out2 = run(ctl, LidarLineDetector(p), World(face_y=0.80), pose, undock=True)
    assert out2.state == dc.DONE and abs(pose2[0]) <= 0.01, pose2


def test_long_offset_with_reflector():
    p = DockProfile(target_lateral_m=0.80, approach_dist_m=1.6, reflector_intensity_min=100, **TIGHT)
    w = World(face_y=0.80, refl_x=-0.3, noise=0.001)
    taught = dc.DockController(p).teach(LidarLineDetector(p).measure(w.scan((-1.0, 0.0, 0.0))))
    p2 = DockProfile.from_dict(dict(taught, offset_long_m=-0.03), base=p)      # dừng SỚM hơn 3 cm (lùi ít hơn)
    pose, out = run(dc.DockController(p2), LidarLineDetector(p2), w, (0.0, 0.0, 0.0))
    assert out.state == dc.DONE and abs(pose[0] - (-0.97)) <= 0.01, (pose, out)


def test_yaw_offset_turns_left():
    p = DockProfile(target_lateral_m=0.80, approach_dist_m=1.2, offset_yaw_deg=1.0, **TIGHT)
    pose, out = run(dc.DockController(p), LidarLineDetector(p), World(face_y=0.80, noise=0.001), (0.0, 0.0, 0.0))
    assert out.state == dc.DONE and abs(math.degrees(pose[2]) - 1.0) <= 0.4, (math.degrees(pose[2]), out)


def test_offset_limits_and_result_reports_against_offset_target():
    assert DockProfile(offset_long_m=0.2).validate() and DockProfile(offset_yaw_deg=-5).validate()
    assert not DockProfile(offset_long_m=0.1, offset_lat_m=-0.05, offset_yaw_deg=3).validate()
    p = DockProfile(target_lateral_m=0.80, approach_dist_m=1.2, offset_lat_m=0.02, **TIGHT)
    ctl = dc.DockController(p)
    _, out = run(ctl, LidarLineDetector(p), World(face_y=0.80, noise=0.001), (0.0, 0.0, 0.0))
    assert abs(ctl.result["lateral_err_m"]) <= 0.006, "sai số báo về tính theo đích ĐÃ bù"
