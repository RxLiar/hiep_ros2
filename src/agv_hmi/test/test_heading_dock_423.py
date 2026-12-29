"""4.23 — HMI: hướng robot tại điểm (tự động/cố định), dừng/đi qua, docking băng tải trong order + giao diện."""
import json, math, os, sys, tempfile
HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, os.path.join(HERE, "..")); sys.path.insert(0, HERE)
os.environ.setdefault("QT_QPA_PLATFORM", "offscreen")
if "HOME" not in os.environ or not os.environ["HOME"].startswith(tempfile.gettempdir()):
    os.environ["HOME"] = tempfile.mkdtemp()

from agv_hmi.core import order_builder as OB
from agv_hmi.core import waypoint_model as WM


def wp(label, x, y, **k):
    return {"label": label, "x": x, "y": y, "tasks": [], **k}


def test_auto_heading_rules():
    w = [wp("1", 0, 0), wp("2", 5, 0), wp("3", 5, 5, tasks=[{"type": "wait", "delay": 1}]), wp("4", 0, 5)]
    assert not WM.stops_at(w, 1) and WM.stops_at(w, 2) and WM.stops_at(w, 3)
    assert WM.auto_yaw(w, 0) == 0.0                                    # đi qua: nhìn đoạn kế (sang phải)
    assert abs(WM.auto_yaw(w, 1) - math.pi / 2) < 1e-9                 # điểm 2 đi qua -> nhìn LÊN (đoạn 2->3)
    assert abs(WM.auto_yaw(w, 2) - math.pi / 2) < 1e-9                 # điểm 3 dừng -> giữ hướng đi tới (LÊN)
    assert abs(WM.auto_yaw(w, 3) - math.pi) < 1e-9                     # điểm cuối: hướng đi tới (sang TRÁI)
    w[2]["heading"] = -90
    assert abs(WM.yaw_of(w, 2) + math.pi / 2) < 1e-9 and WM.heading_deg(w[2]) == -90.0
    w[1]["stop"] = True
    assert WM.stops_at(w, 1) and WM.auto_yaw(w, 1) == 0.0, "điểm ép dừng: giữ hướng đi tới"


def test_order_has_real_yaw_pass_through_and_dock_steps():
    conv = {"type": "conveyor", "order": "sequential", "conveyor_ids": [1], "conveyor_mode": "receive",
            "speed": 75, "duration": 5, "dock": {"enabled": True, "side": "left", "approach": "reverse",
                                                 "approach_dist_m": 1.0, "target_lateral_m": 0.62}}
    w = [wp("1", 0, 0), wp("2", 3, 0), wp("3", 3, 4, tasks=[conv]), wp("E", 0, 0, type="end")]
    o = OB.route_to_order(w, name="BT")
    acts = [(s["action"], s["meta"]["wp"]) for s in o["steps"]]
    assert acts == [("NAVIGATE", 0), ("NAVIGATE", 1), ("NAVIGATE", 2), ("DOCK_CONVEYOR", 2), ("LOCAL_TASK", 2),
                    ("UNDOCK_CONVEYOR", 2), ("NAVIGATE", 3)]
    nav = [s for s in o["steps"] if s["action"] == "NAVIGATE"]
    assert [s.get("params", {}).get("pass_through", False) for s in nav] == [True, True, False, False]
    assert abs(nav[1]["pose"]["yaw"] - round(math.pi / 2, 4)) < 1e-4
    assert abs(nav[3]["pose"]["yaw"] - round(math.atan2(-4, -3), 4)) < 1e-4, "điểm cuối: hướng đi tới"
    d = o["steps"][3]["params"]["profile"]
    assert d == {"side": "left", "approach": "reverse", "approach_dist_m": 1.0, "target_lateral_m": 0.62}
    # executive chấp nhận order này
    sys.path.insert(0, os.path.join(HERE, "..", "..", "agv_executive"))
    from agv_executive import order_schema as osch
    osch.parse_order(json.loads(json.dumps(o)))
    # chế độ xác nhận tay: không có điểm đi qua
    assert all("params" not in s or not s["params"].get("pass_through")
               for s in OB.route_to_order(w, manual=True)["steps"] if s["action"] == "NAVIGATE")


def test_navigation_page_heading_ui_and_dock_teach():
    from test_acs_graph_419 import _qapp, _map_file
    _qapp()
    from agv_hmi.ui.navigation_page import NavigationPage
    with tempfile.TemporaryDirectory() as tmp:
        p = NavigationPage(role="engineer")
        assert p.load_map_path(_map_file(tmp))
        for x, y in ((1.0, 1.0), (4.0, 1.0), (4.0, 3.0)):
            p._on_map_click(x, y)
        p._wp_list.setCurrentRow(1)
        p._on_wp_select(1)
        assert p._hd_mode.currentData() == "auto" and not p._hd_spin.isEnabled()
        assert abs(p._hd_spin.value() - 90.0) < 0.1, "điểm 2 đi qua: hướng tự động = đoạn kế (lên)"
        p._hd_mode.setCurrentIndex(1); p._on_heading_changed()
        p._hd_spin.setValue(45.0)
        assert p._waypoints[1]["heading"] == 45.0
        heads = p.map_widget._wp_headings
        assert len(heads) == 3 and heads[1][3] is True and abs(heads[1][2] - math.radians(45)) < 1e-6
        p._stop_combo.setCurrentIndex(1); p._on_stop_changed()
        assert p._waypoints[1]["stop"] is True and p.map_widget._wp_headings[1][4] is True
        p.update_pose(0, 0, 0.7); p.set_map_pose(0, 0, math.radians(-30))      # 5.5: hướng trên bản đồ, không phải odom
        p._heading_from_robot()
        assert p._waypoints[1]["heading"] == -30.0
        # docking trong task băng tải + dạy vị trí
        te = p._task_editor
        p._wp_list.setCurrentRow(2); p._on_wp_select(2)
        te._add_task()
        te._dock_cb.setChecked(True); te._conv_side.setCurrentIndex(te._conv_side.findData("right")); te._dock_dist.setValue(1.2)  # 4.24.1
        sent = []
        p.dock_teach_signal.connect(sent.append)
        te._teach_dock()
        cmd = json.loads(sent[-1])
        assert cmd["cmd"] == "teach" and cmd["profile"]["side"] == "right"
        p.on_dock_status(json.dumps({"id": cmd["id"], "state": "TAUGHT",
                                     "result": {"ok": True, "target_lateral_m": 0.615, "target_angle_rad": 0.002}}))
        assert "61.5 cm" in te._dock_info.text()
        te._apply_form()
        t = p._waypoints[2]["tasks"][0]
        assert t["dock"] == {"enabled": True, "side": "right", "approach": "reverse", "approach_dist_m": 1.2,
                             "target_lateral_m": 0.615, "target_angle_rad": 0.002}
        p._refresh_wp_list(keep=2)
        assert p.map_widget._wp_headings[2][5] is True
        p.map_widget.resize(900, 600)
        img = p.map_widget.grab()                           # vẽ thử (không lỗi)
        assert not img.isNull()


import pytest as _pt427


@_pt427.fixture(autouse=True)
def _junction_pass_option_427_3():
    """4.27.3: cua sớm qua giao lộ là TUỲ CHỌN (mặc định tắt). Các test 4.23 ở đây kiểm kiểu cua sớm -> bật."""
    from agv_hmi.core import prefs
    old = prefs.get("route_junction_pass")
    prefs.set("route_junction_pass", True)
    yield
    prefs.set("route_junction_pass", old or False)
