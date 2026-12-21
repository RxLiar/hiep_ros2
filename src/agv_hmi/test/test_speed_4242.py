"""4.24.2 — tốc độ trên HMI: lưu, giới hạn, đặt đúng tham số Nav2 (RPP + velocity_smoother), tự áp lại."""
import json
import os

import pytest

from agv_hmi.core import speed_config as SC

LIM = {"max_linear_mps": 1.0, "max_reverse_mps": 0.5, "max_angular_rps": 0.8}


def test_normalize_clamps_and_rotate_not_above_angular():
    cfg, notes = SC.normalize({"max_linear_mps": 2.0, "max_reverse_mps": -1, "max_angular_rps": 0.5,
                               "rotate_angular_rps": 0.7}, LIM)
    assert cfg["max_linear_mps"] == 1.0 and cfg["max_reverse_mps"] == 0.0
    assert cfg["rotate_angular_rps"] == 0.5
    assert len(notes) == 3
    cfg2, notes2 = SC.normalize({}, LIM)
    assert cfg2["max_linear_mps"] == 0.8 and cfg2["rotate_angular_rps"] == 0.6 and not notes2   # = yaml cũ


def test_nav2_plan_uses_rpp_and_smoother_names_and_valid_arrays():
    cfg, _ = SC.normalize({"max_linear_mps": 0.6, "max_reverse_mps": 0.2, "max_angular_rps": 0.7,
                           "rotate_angular_rps": 0.4}, LIM)
    plan = SC.nav2_plan(cfg)
    ctl = dict(plan["/controller_server"])
    assert ctl == {"FollowPath.desired_linear_vel": 0.6, "FollowPath.rotate_to_heading_angular_vel": 0.4}
    assert "FollowPath.max_vel_x" not in ctl                       # tên DWB cũ (sai) đã bỏ
    sm = dict(plan["/velocity_smoother"])
    assert sm["max_velocity"] == [0.6, 0.0, 0.7] and sm["min_velocity"] == [-0.2, 0.0, -0.7]
    # điều kiện velocity_smoother (Jazzy) chấp nhận khi đổi lúc chạy: 3 phần tử, max >= 0, min <= 0
    assert len(sm["max_velocity"]) == 3 and all(v >= 0 for v in sm["max_velocity"])
    assert len(sm["min_velocity"]) == 3 and all(v <= 0 for v in sm["min_velocity"])


def test_save_load_roundtrip(tmp_path):
    f = str(tmp_path / "s.json")
    assert SC.load(f) is None
    cfg, _ = SC.normalize({"max_linear_mps": 0.55}, LIM)
    SC.save(cfg, f)
    d = SC.load(f)
    assert d["max_linear_mps"] == 0.55 and d["version"] == 1 and "saved_at" in d


def test_stop_zone_warning():
    prof = {"slow_linear_mps": 0.15, "stop": {"front": 0.25, "rear": 0.25}, "slow": {"front": 1.0, "rear": 0.6}}
    slow_cfg, _ = SC.normalize({"max_linear_mps": 0.5, "max_reverse_mps": 0.2}, LIM)
    assert SC.stop_zone_warning(slow_cfg, prof) == ""
    fast, _ = SC.normalize({"max_linear_mps": 1.0, "max_reverse_mps": 0.5}, LIM)
    w = SC.stop_zone_warning(fast, prof)
    assert "trước" in w and "sau" in w


def test_limits_fallback_when_no_agv_config():
    lim, src = SC.limits_from_agv_config("KHONG_CO_ROBOT_NAY")
    assert lim == SC.FALLBACK_LIMITS and "dự phòng" in src or "không đọc" in src


def test_limits_from_agv_config_real_robot():
    pytest.importorskip("agv_config")
    lim, src = SC.limits_from_agv_config("TBD_AMR_01_RSA")
    assert src.startswith("agv_config") and lim["max_linear_mps"] > 0


# ------------------------------------------------------------------ bộ điều khiển + panel (Qt)
@pytest.fixture
def qapp():
    os.environ.setdefault("QT_QPA_PLATFORM", "offscreen")
    from PyQt6.QtWidgets import QApplication
    return QApplication.instance() or QApplication([])


def _fake_ros(accept=True):
    from PyQt6.QtCore import QObject, pyqtSignal

    class FakeRos(QObject):
        param_result_signal = pyqtSignal(str)

        def __init__(self):
            super().__init__()
            self.calls, self.ready = [], True

        def node_params_ready(self, node):
            return self.ready

        def set_node_parameters(self, node, params, tag=""):
            self.calls.append((node, list(params)))
            ok = accept or node != SC.SMOOTHER_NODE
            self.param_result_signal.emit(json.dumps({"node": node, "ok": ok, "tag": tag,
                                                      "reason": "" if ok else "max_velocity: bị từ chối"}))
    return FakeRos()


@pytest.fixture
def ctl(qapp, tmp_path, monkeypatch):
    monkeypatch.setattr(SC, "SPEED_FILE", str(tmp_path / "speed.json"))
    from agv_hmi.ui.speed_control import SpeedController
    monkeypatch.setattr(SpeedController, "_inst", None)
    return SpeedController.instance()


def test_controller_not_configured_pushes_nothing(ctl):
    ros = _fake_ros()
    ctl.attach_ros(ros)
    ctl.tick()
    assert ros.calls == [] and ctl.last_state == "none"


def test_controller_apply_saves_and_reports_only_when_nav2_accepts(ctl):
    ros = _fake_ros()
    ctl.attach_ros(ros)
    ctl.apply({"max_linear_mps": 0.6, "rotate_angular_rps": 0.4})
    assert SC.load()["max_linear_mps"] == 0.6
    assert {c[0] for c in ros.calls} == {SC.CONTROLLER_NODE, SC.SMOOTHER_NODE}
    assert ctl.last_state == "ok"
    ros2 = _fake_ros(accept=False)
    ctl.attach_ros(ros2)
    ctl.apply({"max_linear_mps": 0.5})
    assert ctl.last_state == "partial" and "bị từ chối" in ctl.last_text


def test_controller_reapplies_when_nav2_restarts(ctl):
    ros = _fake_ros()
    ctl.attach_ros(ros)
    ctl.apply({"max_linear_mps": 0.6})
    n = len(ros.calls)
    ctl.tick(); assert len(ros.calls) == n + 2       # lần đầu thấy Nav2 sẵn sàng -> đẩy giá trị đã lưu
    ctl.tick(); assert len(ros.calls) == n + 2       # vẫn chạy -> không đẩy lại
    ros.ready = False; ctl.tick()
    ros.ready = True; ctl.tick()                     # Nav2 khởi động lại -> đẩy lại
    assert len(ros.calls) == n + 4


def test_controller_offline_message(ctl):
    ctl.apply({"max_linear_mps": 0.7})
    assert ctl.last_state == "offline" and SC.load()["max_linear_mps"] == 0.7


def test_saved_values_survive_restart(ctl, monkeypatch):
    ctl.apply({"max_linear_mps": 0.45, "max_angular_rps": 0.6})
    from agv_hmi.ui.speed_control import SpeedController
    monkeypatch.setattr(SpeedController, "_inst", None)
    c2 = SpeedController.instance()
    assert c2.configured and c2.cfg["max_linear_mps"] == 0.45 and c2.cfg["max_angular_rps"] == 0.6


def test_two_panels_stay_in_sync_and_drive_joystick(ctl):
    from agv_hmi.ui.velocity_input import VelocityInputPanel
    a, b = VelocityInputPanel(ctl), VelocityInputPanel(ctl)
    got = []
    b.max_velocity_changed.connect(lambda l, w: got.append((l, w)))
    a._spins["max_linear_mps"].setValue(0.35)
    a._spins["max_angular_rps"].setValue(0.5)
    a._apply()
    assert b._spins["max_linear_mps"].value() == pytest.approx(0.35)
    assert got[-1] == (pytest.approx(0.35), pytest.approx(0.5))
    assert b.get_values() == (pytest.approx(0.35), pytest.approx(0.5))
    assert b._spins["rotate_angular_rps"].maximum() <= 0.5 + 1e-9
