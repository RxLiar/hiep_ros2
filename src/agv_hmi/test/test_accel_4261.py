"""4.26.1 — gia tốc / giảm tốc: lõi speed_config, khung ở trang Cài đặt, dốc joystick."""
import json
import os
import tempfile

import pytest

os.environ.setdefault("QT_QPA_PLATFORM", "offscreen")

from agv_hmi.core import speed_config as SC   # noqa: E402

LIM = {"max_linear_mps": 2.0, "max_reverse_mps": 0.5, "max_angular_rps": 0.8,
       "accel_mps2": 0.5, "decel_mps2": 0.6, "angular_accel_rps2": 1.2}


def test_old_4242_file_keeps_yaml_accel_and_clamps():
    old = {"version": 1, "max_linear_mps": 1.0, "max_reverse_mps": 0.3, "max_angular_rps": 0.8, "rotate_angular_rps": 0.5}
    cfg, notes = SC.normalize(old, LIM)
    assert (cfg["accel_mps2"], cfg["decel_mps2"], cfg["angular_accel_rps2"]) == (0.3, 0.3, 1.0) and not notes
    cfg, notes = SC.normalize(dict(old, accel_mps2=2.0, decel_mps2=0.01), LIM)
    assert cfg["accel_mps2"] == 0.5 and cfg["decel_mps2"] == SC.LOWER["decel_mps2"] and len(notes) == 2


def test_limits_from_agv_config_model():
    lim, src = SC.limits_from_agv_config("amr_01")
    if "agv_config" not in src:
        pytest.skip("không có robots/amr_01.yaml trong agv_config")
    assert lim["accel_mps2"] > 0 and lim["decel_mps2"] > 0 and lim["angular_accel_rps2"] > 0


def test_nav2_plan_signs_and_sizes():
    cfg, _ = SC.normalize({"accel_mps2": 0.4, "decel_mps2": 0.5, "angular_accel_rps2": 1.1}, LIM)
    sm = dict(SC.nav2_plan(cfg)[SC.SMOOTHER_NODE])
    assert sm["max_accel"] == [0.4, 0.0, 1.1] and sm["max_decel"] == [-0.5, 0.0, -1.1]
    for name in ("max_accel", "max_decel", "max_velocity", "min_velocity"):
        assert len(sm[name]) == 3          # Jazzy từ chối mảng khác 3 phần tử
    assert all(x >= 0 for x in sm["max_accel"]) and all(x <= 0 for x in sm["max_decel"])


def test_save_load_roundtrip(tmp_path):
    cfg, _ = SC.normalize({"accel_mps2": 0.45}, LIM)
    p = str(tmp_path / "s.json")
    SC.save(cfg, p)
    assert SC.load(p)["accel_mps2"] == 0.45 and json.load(open(p))["decel_mps2"] == 0.3


def test_accel_warnings():
    cfg, _ = SC.normalize({"max_linear_mps": 2.0, "accel_mps2": 0.3, "decel_mps2": 0.6}, LIM)
    w = SC.accel_warnings(cfg, {"decel_mps2": 0.4})
    assert len(w) == 2                           # giảm tốc > hãm đo được; 0->2 m/s mất 6.7 s
    cfg, _ = SC.normalize({"max_linear_mps": 1.0, "accel_mps2": 0.5, "decel_mps2": 0.3}, LIM)
    assert SC.accel_warnings(cfg, {"decel_mps2": 0.4}) == []


def test_ramp():
    assert SC.ramp(0.0, 1.0, 0.5, 1.0, 0.1) == pytest.approx(0.05)       # tăng theo accel
    assert SC.ramp(1.0, 0.0, 0.5, 1.0, 0.1) == pytest.approx(0.9)        # giảm theo decel
    assert SC.ramp(0.03, -1.0, 0.5, 1.0, 0.1) == 0.0                     # đổi chiều: về 0 trước
    assert SC.ramp(0.0, 1.0, 0.0, 0.0, 0.1) == 1.0                       # 0 = không dốc


# ---------------------------------------------------------------- Qt
class FakeRos:
    from PyQt6.QtCore import QObject, pyqtSignal

    class _S(QObject):
        from PyQt6.QtCore import pyqtSignal
        sig = pyqtSignal(str)

    def __init__(self):
        self._s = self._S()
        self.param_result_signal = self._s.sig
        self.sent = []

    def set_node_parameters(self, node, params, tag=""):
        self.sent.append((node, dict(params)))
        self.param_result_signal.emit(json.dumps({"tag": tag, "node": node, "ok": True}))

    def node_params_ready(self, node):
        return True


@pytest.fixture(scope="module")
def qt():
    from PyQt6.QtWidgets import QApplication
    app = QApplication.instance() or QApplication([])
    SC.SPEED_FILE = os.path.join(tempfile.mkdtemp(), "speed_config.json")
    return app


def _ctl():
    from agv_hmi.ui.speed_control import SpeedController
    c = SpeedController()
    c.limits = dict(LIM)
    c.cfg, _ = SC.normalize(c.cfg, c.limits)
    return c


def test_settings_box_engineer_applies_to_nav2(qt, tmp_path):
    """4.27: khung giờ là hồ sơ theo loại hàng; chọn hồ sơ -> gia tốc max vào Nav2 như 4.26.1."""
    from agv_hmi.ui.accel_settings import AccelSettingsBox
    c = _ctl()
    ros = FakeRos()
    c.attach_ros(ros)
    box = AccelSettingsBox("engineer", controller=c, path=str(tmp_path / "mp.json"))
    box._sp["accel_mps2"].setValue(0.45)
    box._sp["decel_mps2"].setValue(0.55)
    box.save_current()                                  # hồ sơ đang dùng -> áp dụng luôn
    sm = dict(ros.sent)[SC.SMOOTHER_NODE]
    al = box.edited()["angular_accel_rps2"]
    assert sm["max_accel"] == [0.45, 0.0, al] and sm["max_decel"] == [-0.55, 0.0, -al]
    assert c.last_state == "ok" and SC.load()["decel_mps2"] == 0.55
    c.apply({"max_linear_mps": 1.2})
    assert c.cfg["accel_mps2"] == 0.45 and box._sp["accel_mps2"].maximum() == 0.5


def test_settings_box_operator_readonly(qt, tmp_path):
    from agv_hmi.ui.accel_settings import AccelSettingsBox
    c = _ctl()
    box = AccelSettingsBox("operator", controller=c, path=str(tmp_path / "mp.json"))
    assert not box._sp["decel_mps2"].isEnabled() and box._save_btn.isHidden()
    assert box.save_current() == []


def test_joystick_ramps_up_and_down(qt):
    from PyQt6.QtCore import QPointF
    from agv_hmi.ui.joystick_widget import JoystickWidget
    j = JoystickWidget()
    j.set_max_velocity(1.0, 1.0)
    j.set_accel_limits({"accel_mps2": 0.5, "decel_mps2": 1.0, "angular_accel_rps2": 1.0})
    out = []
    j.velocity_signal.connect(lambda l, a: out.append(l))
    j._pressed = True
    j._knob = QPointF(j._center.x(), j._center.y() - j.RADIUS)       # đẩy hết về phía trước
    for _ in range(10):
        j._emit_velocity()
    assert out[0] == pytest.approx(0.025) and out[-1] == pytest.approx(0.25)   # 0.5 m/s² × 0.5 s
    j._pressed = False                                                 # nhả tay
    j._knob = QPointF(j._center)
    n = len(out)
    for _ in range(10):
        j._emit_velocity()
    assert out[n] == pytest.approx(0.2) and out[-1] == 0.0 and not j.is_moving()
    j._out_lin = 0.8
    j.stop_now()
    assert out[-1] == 0.0 and not j.is_moving()
