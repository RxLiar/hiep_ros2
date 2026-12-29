"""4.26 HMI — factsheet model xe cho ACS, bảng người vận hành (trạng thái + nút), báo sự cố."""
import json
import os

import pytest

from agv_hmi.core import exec_mirror as EM
from agv_hmi.core import factsheet as FS
from agv_hmi.core import operator_view as OV
from agv_hmi.core import robot_profile as RP
from agv_hmi.ui import i18n


def test_factsheet_from_profile():
    p = RP.normalize({"name": "M-rear", "length_m": 1.4, "transfer": {"devices": [{"id": 1, "name": "BT đuôi",
                                                                                   "sides": ["rear"]}]}})
    f = FS.build(p, {"max_linear_mps": 1.5}, "4.26.0")
    assert f["model"] == "M-rear" and f["size_m"]["length"] == 1.4
    assert f["transfer"]["devices"] == [{"id": 1, "name": "BT đuôi", "kind": "conveyor", "sides": ["rear"],
                                         "flow": "x", "sensors": 3, "pins": f["transfer"]["devices"][0]["pins"]}]   # 5.4
    assert len(f["transfer"]["devices"][0]["pins"]) == 3
    assert f["transfer"]["sides"] == ["rear"] and f["speed"]["max_linear_mps"] == 1.5
    assert abs(f["speed"]["safety_ceiling_mps"] - 1.221) < 1e-3
    off = FS.build(RP.normalize({"speed_guard": {"enabled": False}}))
    assert off["speed"]["safety_ceiling_mps"] is None and off["speed"]["max_linear_mps"] is None
    json.dumps(f)


def test_reasons_match_acs():
    import sys
    acs = os.path.join(os.path.dirname(os.path.abspath(__file__)), "..", "..", "..", "acs", "acs_server")
    if not os.path.isdir(acs):
        pytest.skip("không có mã ACS bên cạnh")
    sys.path.insert(0, acs)
    from acs_ops.jobs import REPORT_REASONS
    assert set(OV.REPORT_REASONS) == set(REPORT_REASONS)


def test_view_buttons_by_state():
    tr = i18n.tr
    v = OV.view(None, tr)
    assert not any(v["buttons"][k] for k in ("confirm", "pause", "resume")) and v["buttons"]["report"]
    v = OV.view({"state": EM.EXECUTING, "station": "CV-L1", "order_id": "J1", "source": "ACS", "step": 1, "total": 4}, tr)
    assert v["buttons"]["pause"] and not v["buttons"]["resume"] and "CV-L1" in v["headline"] and "2/4" in v["sub"]
    v = OV.view({"state": EM.CONFIRM, "detail": "confirm: Dỡ hàng lên bàn QC"}, tr)
    assert v["buttons"]["confirm"] and "Dỡ hàng lên bàn QC" in v["headline"]
    v = OV.view({"state": EM.PAUSED, "detail": "paused by hmi:local"}, tr)
    assert v["buttons"]["resume"] and not v["resume_hint"]
    v = OV.view({"state": EM.PAUSED, "detail": "paused by safety:localization_lost"}, tr, loc_state="lost")
    assert v["buttons"]["resume"] and v["warn"]
    v = OV.view({"state": EM.PAUSED, "detail": "paused by acs:auto"}, tr, link_ok=False)
    assert not v["buttons"]["resume"] and v["resume_hint"] and v["warn"]


@pytest.fixture
def qapp():
    os.environ.setdefault("QT_QPA_PLATFORM", "offscreen")
    from PyQt6.QtWidgets import QApplication
    return QApplication.instance() or QApplication([])


def test_panel_signals_and_report(qapp):
    from agv_hmi.ui.operator_panel import OperatorPanel, ReportDialog

    class D:
        def exec(self): return True
        def payload(self): return {"reason": "blocked", "note": "pallet"}
    p = OperatorPanel(dialog_factory=D)
    acts, reps = [], []
    p.action_requested.connect(acts.append); p.incident_requested.connect(reps.append)
    p.set_mission({"state": EM.CONFIRM, "detail": "confirm: x"})
    assert p._btn["confirm"].isEnabled() and not p._btn["pause"].isEnabled()
    p._btn["confirm"].click(); p._btn["report"].click()
    assert acts == ["CONFIRM"] and json.loads(reps[0]) == {"reason": "blocked", "note": "pallet"}
    d = ReportDialog()
    assert d.reason.count() == len(OV.REPORT_REASONS) and d.payload()["reason"] == "cargo_jam"
    i18n.set_lang("ko", persist=False)
    try:
        p.retranslate()
        assert p._btn["pause"].text() == "⏸ 일시 정지"
    finally:
        i18n.set_lang("vi", persist=False)
