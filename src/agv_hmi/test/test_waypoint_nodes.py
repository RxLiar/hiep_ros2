"""4.15 — loại điểm + nút dùng lại (A→B→A không cần thêm waypoint). Pure + Qt offscreen + hợp đồng executive."""
import json, os, sys, tempfile

HERE = os.path.dirname(os.path.abspath(__file__))
ROOT = os.path.join(HERE, "..")
EXEC = os.environ.get("EXEC_ROOT", os.path.join(ROOT, "..", "agv_executive"))
sys.path.insert(0, ROOT)
os.environ["HOME"] = tempfile.mkdtemp()
os.environ.setdefault("QT_QPA_PLATFORM", "offscreen")

from agv_hmi.core import waypoint_model as WM
from agv_hmi.core import order_builder as OB

R = 0.3
_APP = None


def _qapp():
    global _APP
    from PyQt6.QtWidgets import QApplication
    _APP = QApplication.instance() or QApplication([])
    return _APP


def route_cab():
    """C → A(nút giao) → B → A: A được ghé lại, không tạo điểm mới."""
    w = []
    for xy, t in (((0.0, 0.0), "work"), ((5.0, 0.0), "junction"), ((5.0, 4.0), "work")):
        assert WM.append_click(w, xy[0], xy[1], t, R)[0] == "new"
    act, pos = WM.append_click(w, 5.05, 0.02, "work", R)      # click lại gần A
    assert (act, pos) == ("revisit", 3)
    return w


def test_revisit_junction_reuses_node_no_duplicate_point():
    w = route_cab()
    assert [x["label"] for x in w] == ["1", "2", "3", "4"]
    assert w[1]["node"] == w[3]["node"] and w[1]["type"] == "junction" == w[3]["type"]
    assert (w[3]["x"], w[3]["y"]) == (w[1]["x"], w[1]["y"])       # toạ độ nút gốc, không phải điểm click
    s = WM.summary(w)
    assert (s["visits"], s["nodes"], s["junctions"], s["revisits"]) == (4, 3, 1, 1)
    assert WM.is_revisit(w, 3) and not WM.is_revisit(w, 1)
    assert abs(WM.route_length(w) - (5 + 4 + 4)) < 1e-9


def test_click_same_node_twice_in_a_row_is_ignored():
    w = route_cab()
    n = len(w)
    # lượt cuối đang ở A: click A nữa không thêm
    assert WM.append_click(w, 5.0, 0.0, "work", R) == ("same", n - 1)
    assert len(w) == n


def test_rename_and_retype_propagate_to_every_visit():
    w = route_cab()
    w[1]["name"] = "Ngã 3 A"
    WM.sync_node(w, 1)
    assert w[3]["name"] == "Ngã 3 A"
    w[3]["tasks"] = [{"type": "wait"}]                 # lượt 2 của nút work có task riêng — chỉ khi không phải junction
    assert WM.tasks_that_would_be_lost(w, 1) == 1
    assert WM.set_node_type(w, 1, "work") == 0
    assert w[1]["type"] == w[3]["type"] == "work" and w[3]["tasks"] == [{"type": "wait"}]
    assert WM.set_node_type(w, 1, "junction") == 1     # chuyển sang nút giao xoá task
    assert w[3]["tasks"] == [] and w[1]["type"] == w[3]["type"] == "junction"


def test_end_point_stays_last_and_revisit_goes_before_it():
    w = route_cab()
    w.append({"label": "E", "name": "", "x": 5.0, "y": 4.0, "tasks": [], "type": "end", "node": WM.next_node_id(w)})
    assert WM.append_click(w, 0.0, 0.1, "work", R) == ("revisit", 4)   # ghé lại C trước E
    assert w[-1]["label"] == "E" and [x["label"] for x in w] == ["1", "2", "3", "4", "5", "E"]
    # click gần E không bị coi là nút (E bỏ qua)
    assert WM.find_node_near(w, 5.0, 4.0, R) == 2


def test_normalize_legacy_route_is_backward_compatible():
    legacy = [{"label": "1", "x": 1.0, "y": 1.0, "tasks": []},
              {"label": "2", "x": 2.0, "y": 1.0, "tasks": [{"type": "wait"}]},
              {"label": "E", "x": 2.0, "y": 1.0, "tasks": []}]
    WM.normalize(legacy)
    assert [x["type"] for x in legacy] == ["work", "work", "end"]
    assert len({x["node"] for x in legacy}) == 3          # không tự gộp theo toạ độ
    assert legacy[1]["tasks"] == [{"type": "wait"}]
    WM.normalize(legacy)                                   # idempotent
    assert len({x["node"] for x in legacy}) == 3


def test_order_builder_carries_type_node_and_junction_flags():
    w = route_cab()
    o = OB.route_to_order(w, name="CAB")
    navs = [s for s in o["steps"] if s["action"] == "NAVIGATE"]
    assert len(navs) == 4
    assert navs[1]["meta"]["node"] == navs[3]["meta"]["node"] and navs[1]["meta"]["type"] == "junction"
    strip = lambda p: {k: v for k, v in p.items()
                       if not k.startswith("lane") and k != "corner_speed_mps"}   # 4.28 / 4.28.1: khoá làn
    assert strip(navs[1]["params"]) == {"pass_through": True, "straight": True}
    assert strip(navs[0]["params"]) == {"pass_through": True}, "4.23: điểm làm việc không task cũng đi qua không dừng"
    assert (navs[3]["pose"]["x"], navs[3]["pose"]["y"]) == (5.0, 0.0)
    assert [s["meta"]["wp"] for s in navs] == [0, 1, 2, 3]  # chỉ số theo lượt ghé: ExecMirror không đổi
    if os.path.isdir(EXEC):
        sys.path.insert(0, EXEC)
        from agv_executive.order_schema import parse_order
        for manual in (False, True):
            parse_order(json.dumps(OB.route_to_order(w, manual=manual)))
        parse_order(json.dumps(OB.program_from_route({"name": "x", "waypoints": w})["order"]))


def test_legacy_order_has_no_new_keys():
    legacy = [{"label": "1", "x": 1.0, "y": 1.0, "tasks": []}, {"label": "2", "x": 2.0, "y": 1.0, "tasks": []}]
    o = OB.route_to_order(legacy)
    assert all("type" not in s["meta"] and "node" not in s["meta"] for s in o["steps"])
    # 4.23: điểm 1 (không task, không phải điểm cuối) đi qua; điểm cuối dừng
    p0, p1 = o["steps"][0]["params"], o["steps"][1]["params"]
    assert p0["pass_through"] is True and "pass_through" not in p1
    assert p1["lane"] is True, "4.28: đi theo làn mặc định bật"


def test_navigation_page_ui_flow():
    from PyQt6.QtWidgets import QMessageBox
    _qapp()
    from agv_hmi.ui.navigation_page import NavigationPage
    p = NavigationPage(role="engineer")
    p.resize(1300, 800); p.show()
    # C (work) → A (junction) → B (work) → click lại A
    p._newtype_combo.setCurrentIndex(p._newtype_combo.findData("work")); p._on_newtype_changed(0)
    p._on_map_click(0.0, 0.0)
    p._newtype_combo.setCurrentIndex(p._newtype_combo.findData("junction")); p._on_newtype_changed(0)
    p._on_map_click(5.0, 0.0)
    p._newtype_combo.setCurrentIndex(p._newtype_combo.findData("work")); p._on_newtype_changed(0)
    p._on_map_click(5.0, 4.0)
    p._on_map_click(5.02, 0.01)
    assert len(p._waypoints) == 4 and p._wp_list.count() == 4
    assert p._waypoints[1]["node"] == p._waypoints[3]["node"]
    assert p._wp_list.currentRow() == 3 and "↩" in p._wp_list.item(3).text()
    assert not p._task_editor.isVisibleTo(p._task_box)          # nút giao: không có task
    assert "Nút giao" in p._wp_list.item(1).text()
    # đặt tên nút giao từ một lượt → lượt kia theo
    p._wp_list.setCurrentRow(1)
    p._name_edit.setText("Ngã 3 A"); p._on_name_edited("Ngã 3 A")
    assert p._waypoints[3]["name"] == "Ngã 3 A" and "Ngã 3 A" in p._wp_list.item(3).text()
    # nút "Đi lại điểm này": từ A (đang không phải lượt cuối) → thêm A lần nữa? lượt cuối là A nên bị từ chối
    p._wp_list.setCurrentRow(1); p._revisit_selected()
    assert len(p._waypoints) == 4
    p._wp_list.setCurrentRow(2); p._revisit_selected()           # ghé lại B sau A
    assert len(p._waypoints) == 5 and p._waypoints[4]["node"] == p._waypoints[2]["node"]
    # chế độ chọn: click vào điểm chỉ chọn, không thêm
    p._set_click_mode("select"); p._on_map_click(0.0, 0.0)
    assert len(p._waypoints) == 5 and p._wp_list.currentRow() == 0
    p._set_click_mode("add")
    # điểm kết thúc: vẫn cuối cùng, thêm sau đó chèn trước E
    p._add_end(); p._on_map_click(0.0, 0.0)
    assert p._waypoints[-1]["label"] == "E" and len(p._waypoints) == 7
    # đổi nút giao thành work khi có task được hỏi xác nhận
    p._wp_list.setCurrentRow(2); p._waypoints[2]["tasks"] = [{"type": "wait", "order": "sequential", "delay": 1}]
    p._on_wp_select(2)
    p._type_combo.setCurrentIndex(p._type_combo.findData("junction"))
    orig = QMessageBox.question
    QMessageBox.question = staticmethod(lambda *a, **k: QMessageBox.StandardButton.No)
    p._on_type_activated(0)
    assert p._waypoints[2]["type"] == "work" and p._waypoints[2]["tasks"]
    QMessageBox.question = staticmethod(lambda *a, **k: QMessageBox.StandardButton.Yes)
    p._type_combo.setCurrentIndex(p._type_combo.findData("junction"))
    p._on_type_activated(0)
    QMessageBox.question = orig
    assert p._waypoints[2]["type"] == "junction" == p._waypoints[4]["type"] and not p._waypoints[2]["tasks"]
    # lưu → nạp lại (round-trip JSON)
    got = {}
    p.save_route_signal.connect(lambda n, m, w, i: got.update(w=w))
    p._selected_map_path = __file__
    p._normalize_map_path = lambda x: x
    p._route_name.setText("Tuyến CAB"); p._save_route()
    again = json.loads(json.dumps(got["w"]))
    p2 = NavigationPage(role="engineer")
    p2.load_route_for_edit({"id": "r1", "name": "x", "waypoints": again, "map_path": ""})
    assert [w["node"] for w in p2._waypoints] == [w["node"] for w in again]
    assert WM.summary(p2._waypoints)["revisits"] >= 2


def test_old_route_loads_in_operator_page():
    _qapp()
    from agv_hmi.ui.navigation_page import NavigationPage
    p = NavigationPage(role="operator")
    p.load_route_readonly({"waypoints": [{"label": "1", "x": 0, "y": 0, "tasks": []},
                                         {"label": "2", "x": 1, "y": 0, "tasks": []}]})
    assert p._wp_list.count() == 2 and p._waypoints[0]["type"] == "work"


if __name__ == "__main__":
    import traceback
    bad = 0
    for k, f in list(globals().items()):
        if k.startswith("test_"):
            try:
                f(); print("ok  ", k)
            except Exception:
                bad += 1; print("FAIL", k); traceback.print_exc()
    sys.exit(1 if bad else 0)


import pytest as _pt427


@_pt427.fixture(autouse=True)
def _junction_pass_option_427_3():
    """4.27.3: cua sớm qua giao lộ là TUỲ CHỌN (mặc định tắt). Các test 4.23 ở đây kiểm kiểu cua sớm -> bật."""
    from agv_hmi.core import prefs
    old = prefs.get("route_junction_pass")
    prefs.set("route_junction_pass", True)
    yield
    prefs.set("route_junction_pass", old or False)
