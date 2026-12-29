"""4.24.1 — cấu hình model xe: thiết bị chuyển hàng, hướng thực tế, chế độ PLC, xuất/nhập, trình sửa task."""
import os

import pytest

from agv_hmi.core import robot_model as RM
from agv_hmi.core import robot_profile as RP
from agv_hmi.core import order_builder as OB


def test_default_model_is_old_hmi_two_side_conveyors():
    p = RP.normalize({})
    devs = RM.devices(p)
    assert [d["name"] for d in devs] == ["BT1", "BT2"]
    assert all(d["sides"] == ["left", "right"] for d in devs)
    # mặc định KHÔNG đổi lệnh PLC so với HMI cũ
    assert RM.plc_mode(p, 1, "right", "receive") == "receive"
    assert RM.plc_mode(p, 2, "left", "send") == "send"


def test_normalize_rejects_bad_devices_and_forces_end_approach():
    t = RM.normalize_transfer({"devices": [{"id": 9}, {"id": 1, "sides": ["up"]}, {"id": 1, "name": "dup"}],
                               "dock": {"front": {"approach": "reverse"}, "rear": {"approach": "forward"},
                                        "left": {"approach_dist_m": 99}}})
    assert [d["id"] for d in t["devices"]] == [1]
    assert t["devices"][0]["sides"] == ["left"]
    assert t["dock"]["front"]["approach"] == "forward" and t["dock"]["rear"]["approach"] == "reverse"
    assert t["dock"]["left"]["approach_dist_m"] == 5.0


def test_allowed_sides_is_intersection_of_selected_devices():
    p = RP.normalize({"transfer": {"devices": [
        {"id": 1, "name": "A", "sides": ["left", "front"]}, {"id": 2, "name": "B", "sides": ["front", "rear"]}]}})
    assert RM.allowed_sides(p, [1]) == ["left", "front"]
    assert RM.allowed_sides(p, [1, 2]) == ["front"]
    assert RM.allowed_sides(p, [3]) == []


def test_resolve_task_maps_plc_mode_per_device():
    p = RP.normalize({"transfer": {"devices": [
        {"id": 1, "sides": ["left", "right"], "plc": {"right": {"receive": "send", "send": "receive"}}},
        {"id": 2, "sides": ["left", "right"]}]}})
    t = RM.resolve_conveyor_task(p, {"type": "conveyor", "conveyor_ids": [1, 2], "side": "right", "operation": "receive"})
    assert t["conveyor_mode"] == "send"
    assert t["conveyor_mode_by_id"] == {"1": "send", "2": "receive"}
    t2 = RM.resolve_conveyor_task(p, {"type": "conveyor", "conveyor_ids": [1, 2], "side": "left", "operation": "send"})
    assert t2["conveyor_mode"] == "send" and "conveyor_mode_by_id" not in t2
    old = {"type": "conveyor", "conveyor_ids": [1], "conveyor_mode": "receive"}    # task cũ: không đụng tới
    assert RM.resolve_conveyor_task(p, old) is old


def test_export_import_roundtrip_and_rejects_other_files():
    p = RP.normalize({"name": "AMR-front", "transfer": RM.PRESETS["front_1bt"][1]})
    q = RM.import_model(RM.export_model(p), RP.normalize)
    assert q["name"] == "AMR-front" and q["transfer"] == p["transfer"] and q["length_m"] == p["length_m"]
    with pytest.raises(ValueError):
        RM.import_model('{"profiles": {}}')
    with pytest.raises(ValueError):
        RM.import_model("not json")


def test_order_builder_keeps_side_and_dock_profile():
    wps = [{"label": "A", "x": 0, "y": 0}, {"label": "B", "x": 2, "y": 0, "tasks": [
        {"type": "conveyor", "conveyor_ids": [1], "conveyor_mode": "receive", "operation": "receive", "side": "rear",
         "duration": 5, "dock": {"enabled": True, "side": "rear", "approach": "reverse", "approach_dist_m": 0.8}}]}]
    order = OB.route_to_order(wps, name="t")
    acts = [s["action"] for s in order["steps"]]
    assert "DOCK_CONVEYOR" in acts and "UNDOCK_CONVEYOR" in acts
    dock = next(s for s in order["steps"] if s["action"] == "DOCK_CONVEYOR")
    assert dock["params"]["profile"]["side"] == "rear"


def test_executive_payload_uses_mode_by_id():
    from agv_executive.order_schema import conveyor_payloads
    pl = conveyor_payloads({"type": "conveyor", "conveyor_ids": [1, 2], "conveyor_mode": "send",
                            "conveyor_mode_by_id": {"1": "send", "2": "receive"}})
    assert [x["mode"] for x in pl] == ["send", "receive"]
    assert [x["mode"] for x in conveyor_payloads({"type": "conveyor", "conveyor_ids": [1, 2],
                                                   "conveyor_mode": "send"})] == ["send", "send"]


# ------------------------------------------------------------------------------------------- giao diện
@pytest.fixture
def qapp():
    os.environ.setdefault("QT_QPA_PLATFORM", "offscreen")
    from PyQt6.QtWidgets import QApplication
    return QApplication.instance() or QApplication([])


def test_task_editor_follows_model(qapp, monkeypatch):
    from agv_hmi.ui import task_editor as TE
    prof = RP.normalize({"name": "M2", "transfer": {"devices": [
        {"id": 1, "name": "Lăn trước", "sides": ["front", "rear"],
         "plc": {"rear": {"receive": "send", "send": "receive"}}}]}})
    monkeypatch.setattr(TE.RP, "load_store", lambda *a, **k: {"active": "M2", "profiles": {"M2": prof}})
    ed = TE.TaskEditor()
    ed.load_tasks([{"type": "conveyor", "conveyor_ids": [1], "conveyor_mode": "receive", "speed": 75, "duration": 5}])
    ed._editing_idx = 0
    ed._load_form(ed._tasks[0])
    assert ed._conv_checks[0].text() == "Lăn trước"
    assert ed._conv_checks[1].isHidden()
    assert [ed._conv_side.itemData(i) for i in range(ed._conv_side.count())] == ["front", "rear"]
    ed._conv_side.setCurrentIndex(1)                 # đuôi xe
    ed._dock_cb.setChecked(True)
    ed._apply_form()
    t = ed.get_tasks()[0]
    assert t["side"] == "rear" and t["operation"] == "receive" and t["conveyor_mode"] == "send"
    assert t["dock"]["side"] == "rear" and t["dock"]["approach"] == "reverse"
    assert "đuôi xe" in TE._task_label(t)


def test_transfer_editor_roundtrip(qapp):
    from agv_hmi.ui.model_transfer import TransferEditor
    w = TransferEditor()
    src = RM.normalize_transfer(RM.PRESETS["front_rear_1bt"][1])
    w.set_transfer(src)
    assert w.transfer() == src
    w._set_count(3)
    assert len(w.transfer()["devices"]) == 3


def test_safety_page_export_import(qapp, tmp_path, monkeypatch):
    from agv_hmi.ui import safety_page as SP
    store = {"active": "A", "profiles": {"A": RP.normalize({"name": "A"})}}
    monkeypatch.setattr(SP.RP, "load_store", lambda *a, **k: store)
    monkeypatch.setattr(SP.RP, "save_store", lambda *a, **k: None)
    pg = SP.SafetyPage()
    f = str(tmp_path / "A.agvmodel.json")
    pg._export_model(f)
    pg._import_model(f)
    assert "A (2)" in pg._store["profiles"]
    bad = tmp_path / "x.json"; bad.write_text("{}")
    pg._import_model(str(bad))
    assert "❌" in pg._status.text()


def test_panels_and_splitters_are_resizable_and_remembered(qapp, monkeypatch):
    from agv_hmi.core import prefs
    from agv_hmi.ui import collapsible as C
    from PyQt6.QtWidgets import QWidget, QLabel
    mem = {}
    monkeypatch.setattr(C.prefs, "get", lambda k, d=None: mem.get(k, d))
    monkeypatch.setattr(C.prefs, "set", lambda k, v: mem.__setitem__(k, v))
    win = QWidget(); win.resize(1366, 768)
    p = C.CollapsiblePanel(QLabel("x"), 300, "right", "t.panel", parent=win)
    p._on_drag_start(); p._on_drag(-120); p._on_drag_end()          # kéo mép trái sang trái = rộng ra
    assert p.expanded_width() == 420 and mem["ui_panel_widths"]["t.panel"] == 420
    p._on_drag_start(); p._on_drag(5000)
    assert p.expanded_width() == C.CollapsiblePanel.DRAG_MIN       # 5.4.2: kéo tay không hẹp hơn mức nội dung bắt đầu bị cắt
    q = C.CollapsiblePanel(QLabel("y"), 300, "right", "t.panel", parent=win)
    assert q.expanded_width() == 420                                 # nhớ độ rộng đã kéo
    sp = C.persistent_splitter("t.split", [QLabel("a"), QLabel("b")], [2, 3])
    sp.resize(1000, 400); sp.setSizes([300, 700]); sp.splitterMoved.emit(300, 1)
    assert mem["ui_splitters"]["t.split"] == sp.sizes()
    assert C.persistent_splitter("t.split", [QLabel("a"), QLabel("b")]).sizes() is not None
