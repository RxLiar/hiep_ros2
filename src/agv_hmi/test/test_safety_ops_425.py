"""4.25 HMI — vùng tốc độ theo khoảng trống (cấu hình + chữ ký khớp node), kiểm tra route theo model,
nhớ/khôi phục vị trí có xác nhận, kiểm tra trước khi chạy mở rộng."""
import json
import os
import sys
import time

import pytest

HERE = os.path.dirname(os.path.abspath(__file__))
from agv_hmi.core import robot_profile as RP
from agv_hmi.core import route_checks as RC
from agv_hmi.core import pose_memory as PM
from agv_hmi.core.health_model import HealthModel


def test_guard_normalize_ceiling_and_signature_match_node():
    p = RP.normalize({"speed_guard": {"decel_mps2": 1.0, "range_m": 3.0}})
    assert p["speed_guard"]["decel_mps2"] == 1.0 and p["speed_guard"]["enabled"]
    assert RP.guard_ceiling(p) > 2.0
    assert abs(RP.guard_ceiling(RP.normalize({})) - 1.221) < 1e-3
    assert RP.guard_ceiling(RP.normalize({"speed_guard": {"enabled": False}})) == float("inf")
    sys.path.insert(0, os.path.join(HERE, "..", "..", "hiep_robot2"))
    from hiep_robot2.safety_logic import Profile
    from hiep_robot2 import speed_guard as SG
    for d in ({}, {"speed_guard": {"decel_mps2": 0.8, "reaction_s": 0.2, "range_m": 4.5}}):
        q = RP.normalize(d)
        assert RP.signature(q) == Profile.from_dict(q).signature(), "HMI và safety_monitor phải tính cùng chữ ký"
        g = SG.GuardCfg.from_dict(q["speed_guard"])
        for dist in (0.3, 1.0, 2.5):
            assert abs(RP.guard_allowed_speed(dist, q["speed_guard"]) - SG.allowed_speed(dist, g)) < 1e-9


def test_route_checks_against_model():
    prof = RP.normalize({"name": "M", "transfer": {"devices": [{"id": 1, "name": "BT1", "sides": ["left", "right"]}]}})
    conv = lambda **k: {"label": "T1", "tasks": [dict({"type": "conveyor", "conveyor_ids": [1]}, **k)]}
    assert RC.transfer_issues([conv(side="left")], prof) == []
    assert "phía Đuôi xe" in RC.transfer_issues([conv(side="rear")], prof)[0]
    assert "không có trên model" in RC.transfer_issues([conv(conveyor_ids=[2])], prof)[0]
    assert "docking" in RC.transfer_issues([conv(side="left", dock={"enabled": True, "side": "right"})], prof)[0]
    assert RC.transfer_issues([{"tasks": [{"type": "wait"}]}, conv()], prof) == []    # task cũ không có side


def test_pose_memory(tmp_path):
    m = PM.PoseMemory(str(tmp_path / "p.json"), min_interval_s=1.0)
    assert not m.update(1, 2, 0.5, "/maps/a.yaml", good=False, now=100)
    assert m.update(1, 2, 0.5, "/maps/a.yaml", good=True, now=100)
    assert not m.update(1.5, 2, 0.5, "/maps/a.yaml", good=True, now=100.5), "chưa đủ 1 s"
    assert not m.update(1.01, 2, 0.5, "/maps/a.yaml", good=True, now=105), "chưa nhúc nhích"
    assert m.update(3, 2, 0.5, "/home/u/maps/a.yaml", good=True, now=106)
    c = m.candidate("/other/dir/a.yaml", now=200)
    assert c["x"] == 3 and m.candidate("/maps/b.yaml", now=200) is None
    assert m.candidate("/maps/a.yaml", now=106 + PM.MAX_AGE_S + 1) is None


def test_health_new_checks():
    h = HealthModel()
    h.set_driver_payload(json.dumps({"online": True, "armed": False, "fault": [0, 0]}))
    h.set_loc_quality(json.dumps({"state": "degraded", "match": 0.4, "cov_m": 0.2}))
    h.nav2_ready = False
    h.speed_note = "đặt 2.00 m/s nhưng an toàn chỉ cho ≤ 1.22"
    ck = {c.key: c for c in h.checks()}
    assert not ck["motor"].ok and ck["motor"].blocking
    assert not ck["loc_q"].ok and not ck["loc_q"].blocking, "định vị kém: cảnh báo, không chặn"
    assert not ck["nav2"].ok and ck["nav2"].blocking
    assert not ck["speed"].ok and not ck["speed"].blocking
    h.set_loc_quality(json.dumps({"state": "lost"}))
    assert {c.key: c for c in h.checks()}["loc_q"].blocking
    assert "loc_q" not in {c.key for c in HealthModel().checks()}, "chưa có node giám sát: không thêm mục"


# ------------------------------------------------------------------------------------------------ Qt
@pytest.fixture
def qapp():
    os.environ.setdefault("QT_QPA_PLATFORM", "offscreen")
    from PyQt6.QtWidgets import QApplication
    return QApplication.instance() or QApplication([])


def test_speed_guard_box(qapp):
    from agv_hmi.ui.speed_guard_box import SpeedGuardBox
    b = SpeedGuardBox()
    b.set_guard({"decel_mps2": 0.3})
    assert "1.22" in b._info.text() and "cần giảm tốc" in b._info.text()
    b._sp["decel_mps2"].setValue(1.0)
    assert b.guard()["decel_mps2"] == 1.0 and "2." in b._info.text()
    b._on.setChecked(False)
    assert not b.guard()["enabled"] and "TẮT" in b._info.text()


def test_ops425_restore_needs_confirmation(qapp, tmp_path):
    from PyQt6.QtCore import QObject, pyqtSignal
    from agv_hmi.ui.ops_425 import Ops425

    class Win(QObject):
        pose_estimate_signal = pyqtSignal(float, float, float)

        def __init__(self):
            super().__init__()
            self.health = HealthModel()
            self._nav = type("N", (), {"_selected_map_path": "/maps/a.yaml"})()
            self._safety = type("S", (), {"active_profile": staticmethod(lambda: RP.normalize({}))})()
    w = Win(); sent = []
    w.pose_estimate_signal.connect(lambda *a: sent.append(a))
    mem = PM.PoseMemory(str(tmp_path / "p.json"))
    mem.update(4.0, 5.0, 1.0, "/maps/a.yaml", True, now=time.time())
    answers = []
    ops = Ops425(w, memory=mem, prompt=lambda c: (answers.append(c), False)[1])
    ops.timer.stop()
    w.health.nav2_ready = True
    ops.maybe_offer_restore(now=ops._t0 + 1)
    assert not answers, "đợi vài giây sau khởi động"
    ops.maybe_offer_restore(now=ops._t0 + 10)
    assert len(answers) == 1 and not sent, "người vận hành chọn Không -> không gửi"
    ops.maybe_offer_restore(now=ops._t0 + 20)
    assert len(answers) == 1, "chỉ hỏi một lần"
    ops2 = Ops425(w, memory=mem, prompt=lambda c: True); ops2.timer.stop()
    ops2.maybe_offer_restore(now=ops2._t0 + 10)
    assert sent and sent[-1] == (4.0, 5.0, 1.0)
    ops3 = Ops425(w, memory=mem, prompt=lambda c: True); ops3.timer.stop()
    ops3.on_pose(1, 1, 0)                                 # AMCL đã có vị trí -> không hỏi
    n = len(sent); ops3.maybe_offer_restore(now=ops3._t0 + 10); assert len(sent) == n
    # vị trí chỉ được nhớ khi định vị tốt
    w.health.set_loc_quality(json.dumps({"state": "degraded"}))
    ops3._pose_t = 0; ops3.on_pose(9, 9, 0); assert mem.load()["x"] == 4.0
    w.health.set_loc_quality(json.dumps({"state": "ok"}))
    ops3.mem._last_save = 0; ops3.on_pose(9, 9, 0); assert mem.load()["x"] == 9.0


def test_ops425_speed_note(qapp):
    from agv_hmi.ui.ops_425 import Ops425
    from PyQt6.QtCore import QObject

    class W(QObject):
        health = HealthModel()
        _safety = type("S", (), {"active_profile": staticmethod(lambda: RP.normalize({}))})()
    ops = Ops425(W()); ops.timer.stop()
    ctl = type("C", (), {"configured": True, "cfg": {"max_linear_mps": 2.0}})()
    assert "1.22" in ops.speed_note(ctl)
    ctl.cfg = {"max_linear_mps": 1.0}
    assert ops.speed_note(ctl) == ""
