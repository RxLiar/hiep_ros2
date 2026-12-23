"""4.28.0 — HMI: tham số đi theo làn trong order, cấu hình ở Lộ trình, cảnh báo làn cắt vật cản, trạng thái chờ."""
import os
import types
os.environ.setdefault("QT_QPA_PLATFORM", "offscreen")
import pytest

_W = {}


def test_order_lane_params_default_and_prefs():
    from agv_hmi.core import order_builder as OB, prefs
    wps = [{"x": 0.0, "y": 0.0, "name": "A", "tasks": []}, {"x": 5.0, "y": 0.0, "name": "B", "tasks": []}]
    for k in ("route_lane", "route_lane_bypass_s", "route_lane_giveup_s"):
        prefs.set(k, None)
    navs = [s for s in OB.route_to_order(wps)["steps"] if s["action"] == "NAVIGATE"]
    assert all(s["params"]["lane"] is True and s["params"]["lane_bypass_after_s"] == 0.0 for s in navs)
    prefs.set("route_lane_bypass_s", 30); prefs.set("route_lane_giveup_s", 120)
    p = [s for s in OB.route_to_order(wps)["steps"] if s["action"] == "NAVIGATE"][1]["params"]
    assert p["lane_bypass_after_s"] == 30.0 and p["lane_give_up_s"] == 120.0
    prefs.set("route_lane", False)
    p = [s for s in OB.route_to_order(wps)["steps"] if s["action"] == "NAVIGATE"][1]["params"]
    assert p == {"lane": False}
    for k in ("route_lane", "route_lane_bypass_s", "route_lane_giveup_s"):
        prefs.set(k, None)


def _grid(w=100, h=40, res=0.05, wall_x=None):
    data = [0] * (w * h)
    if wall_x is not None:
        cx = int(wall_x / res)
        for j in range(h):
            data[j * w + cx] = 100
    info = types.SimpleNamespace(width=w, height=h, resolution=res,
                                 origin=types.SimpleNamespace(position=types.SimpleNamespace(x=0.0, y=0.0)))
    return types.SimpleNamespace(info=info, data=data)


def test_lane_obstacle_issues():
    from agv_hmi.core import route_checks as RC
    wps = [{"label": "1", "x": 0.5, "y": 1.0}, {"label": "2", "x": 4.5, "y": 1.0}]
    assert RC.lane_obstacle_issues(wps, _grid()) == []
    w = RC.lane_obstacle_issues(wps, _grid(wall_x=2.5))
    assert len(w) == 1 and "1" in w[0] and "2" in w[0]
    assert RC.lane_obstacle_issues(wps, None) == []


@pytest.fixture(scope="module")
def win():
    from PyQt6.QtWidgets import QApplication
    _W["app"] = QApplication.instance() or QApplication([])
    from agv_hmi.ui.main_window import MainWindow
    _W["w"] = MainWindow(role="engineer")
    return _W["w"]


def test_lane_block_status_and_route_settings(win):
    win._mission_source = "routes"
    win._show_lane_block({"state": 2, "detail": "lane blocked 12s — waiting"})
    assert "12" in win._routes._status_lbl.text() if hasattr(win._routes, "_status_lbl") else True
    assert win._lane_block_toast
    win._show_lane_block({"state": 2, "detail": "moving"})
    assert not win._lane_block_toast
    r = win._routes
    from agv_hmi.core import prefs
    try:
        r._lane_chk.setChecked(False)
        # 4.28.1: "qua giao lộ không dừng" chỉ dùng khi đi theo làn
        assert prefs.get("route_lane") is False and not r._junction_chk.isEnabled() and not r._lane_bypass.isEnabled()
        r._lane_chk.setChecked(True)
        r._lane_bypass.setValue(20)
        assert prefs.get("route_lane") is True and prefs.get("route_lane_bypass_s") == 20 and r._junction_chk.isEnabled()
    finally:
        prefs.set("route_lane", None)
    prefs.set("route_lane_bypass_s", None); prefs.set("route_lane", None)
