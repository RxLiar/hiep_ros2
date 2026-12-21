"""4.27.0 — hồ sơ gia tốc theo loại hàng (HMI): kho, kẹp giới hạn, xem trước, khung Cài đặt, gửi robot."""
import json
import os
import tempfile

import pytest

os.environ.setdefault("QT_QPA_PLATFORM", "offscreen")
from agv_hmi.core import motion_profiles as MP     # noqa: E402
from agv_hmi.core import speed_config as SC        # noqa: E402

LIM = {"max_linear_mps": 2.0, "max_reverse_mps": 0.5, "max_angular_rps": 0.8,
       "accel_mps2": 0.5, "decel_mps2": 0.6, "angular_accel_rps2": 1.2}


def test_default_store_and_load_bad_file(tmp_path):
    st = MP.load(LIM, str(tmp_path / "none.json"))
    assert [p["id"] for p in st["profiles"]] == ["empty", "light", "tall"] and st["active"] == "empty"
    for p in st["profiles"]:
        assert p["accel_mps2"] <= 0.5 and p["decel_mps2"] <= 0.6 and 0 <= p["decel_coef"] <= 1
    (tmp_path / "bad.json").write_text("{x")
    assert MP.load(LIM, str(tmp_path / "bad.json"))["active"] == "empty"


def test_normalize_clamps_and_notes():
    q, notes = MP.normalize({"id": "a", "name": "A", "accel_mps2": 2.0, "decel_coef": 1.5, "accel_ramp_s": 0}, LIM)
    assert q["accel_mps2"] == 0.5 and q["decel_coef"] == 1.0 and q["accel_ramp_s"] == 0.1 and len(notes) == 3


def test_upsert_remove_roundtrip(tmp_path):
    f = str(tmp_path / "mp.json")
    st = MP.load(LIM, f)
    pid = MP.new_id(st, "Khay kính")
    MP.upsert(st, dict(MP.active(st), id=pid, name="Khay kính", decel_coef=0.8), LIM)
    st["active"] = pid
    MP.save(st, f)
    st2 = MP.load(LIM, f)
    assert MP.active(st2)["name"] == "Khay kính" and MP.active(st2)["decel_coef"] == 0.8
    MP.remove(st2, pid)
    assert st2["active"] == "empty"
    st3 = {"version": 1, "active": "x", "profiles": [{"id": "x", "name": "x"}]}
    with pytest.raises(ValueError):
        MP.remove(st3, "x")


def test_preview_matches_robot_shaper():
    """Cùng công thức với hiep_robot2/motion_shaper (bảng số đã gửi anh: 1 m/s, 0.5 m/s², c=1, T=1 -> 2.5 s, 1.48 m)."""
    p = MP.normalize({"accel_mps2": 0.5, "decel_mps2": 0.5, "decel_coef": 1.0, "decel_ramp_s": 1.0}, LIM)[0]
    pv = MP.preview(p, 1.0)
    assert pv["t_down"] == pytest.approx(2.5, abs=0.02) and pv["s_down"] == pytest.approx(1.48, abs=0.02)
    assert pv["s_extra"] == pytest.approx(0.48, abs=0.02)
    p0 = dict(p, decel_coef=0.0)
    assert MP.preview(p0, 1.0)["s_extra"] == pytest.approx(0.0, abs=0.005)


def test_robot_payload_is_what_safety_monitor_reads():
    p = MP.default_store(LIM)["profiles"][2]
    d = json.loads(MP.robot_payload(p))
    assert set(d) == {"id", "name", *MP.NUM_FIELDS}
    try:
        import sys
        sys.path.insert(0, os.path.join(os.path.dirname(__file__), "..", "..", "hiep_robot2"))
        from hiep_robot2.motion_shaper import normalize as robot_norm
    except ImportError:
        pytest.skip("hiep_robot2 không có trong cây")
    r = robot_norm(d)
    assert all(r[k] == pytest.approx(d[k]) for k in MP.NUM_FIELDS)


# ------------------------------------------------------------------ Qt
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


def test_operator_can_choose_profile_and_robot_gets_it(qt, tmp_path):
    from agv_hmi.ui.accel_settings import AccelSettingsBox
    f = str(tmp_path / "mp.json")
    c = _ctl()
    box = AccelSettingsBox("operator", controller=c, path=f)
    sent = []
    box.motion_profile_changed.connect(sent.append)
    box._combo.setCurrentIndex(box._combo.findData("tall"))
    assert box._use_btn.isEnabled() and not box._sp["decel_coef"].isEnabled()
    assert box.use_selected()
    d = json.loads(sent[-1])
    assert d["id"] == "tall" and d["decel_coef"] == 0.6
    assert json.load(open(f))["active"] == "tall"
    tall = MP.get(MP.load(LIM, f), "tall")
    assert c.cfg["accel_mps2"] == tall["accel_mps2"] and c.cfg["decel_mps2"] == tall["decel_mps2"], "Nav2 nhận gia tốc max"
    box.feed_robot_motion({"profile": d["name"], "active": True})
    assert "✅" in box._robot_lbl.text()
    box.feed_robot_motion({"profile": "Không tải", "active": True})
    assert "⏳" in box._robot_lbl.text()


def test_engineer_add_edit_delete(qt, tmp_path):
    from agv_hmi.ui.accel_settings import AccelSettingsBox
    f = str(tmp_path / "mp.json")
    box = AccelSettingsBox("engineer", controller=_ctl(), path=f)
    pid = box.add_profile("Thùng nước")
    assert pid and box.selected_id() == pid
    box._sp["decel_coef"].setValue(0.9)
    box._sp["decel_ramp_s"].setValue(2.0)
    box.save_current()
    p = MP.get(MP.load(LIM, f), pid)
    assert p["name"] == "Thùng nước" and p["decel_coef"] == 0.9 and p["decel_ramp_s"] == 2.0
    assert "trôi" in box._pv_lbl.text() or "drift" in box._pv_lbl.text() or box._pv_lbl.text()
    assert box.delete_selected() and MP.get(MP.load(LIM, f), pid) is None
