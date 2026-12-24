"""4.16 — vẽ lộ trình thống nhất (Navigation / Routes / Fleet), ký hiệu theo loại, tên điểm trong thông báo, Fleet bỏ đồ thị mẫu."""
import os, sys, tempfile

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, os.path.join(HERE, ".."))
os.environ["HOME"] = tempfile.mkdtemp()
os.environ.setdefault("QT_QPA_PLATFORM", "offscreen")

_APP = None


def _qapp():
    global _APP
    from PyQt6.QtWidgets import QApplication
    _APP = QApplication.instance() or QApplication([])
    return _APP


CAB = [
    {"label": "1", "name": "Home", "x": 1.0, "y": 1.0, "type": "home", "node": "n1", "tasks": []},
    {"label": "2", "name": "Ngã 3 A", "x": 5.0, "y": 1.0, "type": "junction", "node": "n2", "tasks": []},
    {"label": "3", "name": "Kho B", "x": 5.0, "y": 4.0, "type": "work", "node": "n3", "tasks": []},
    {"label": "4", "name": "Ngã 3 A", "x": 5.0, "y": 1.0, "type": "junction", "node": "n2", "tasks": []},
    {"label": "5", "name": "Sạc", "x": 9.0, "y": 1.0, "type": "charge", "node": "n4", "tasks": []},
]


def _render(widget, w=700, h=500):
    from PyQt6.QtGui import QImage
    widget.resize(w, h)
    img = QImage(w, h, QImage.Format.Format_ARGB32)
    img.fill(0)
    widget.render(img)
    return img


def test_symbols_are_distinct_shapes_and_colors():
    _qapp()
    from PyQt6.QtGui import QImage, QPainter, QColor
    from agv_hmi.ui import route_style as RS
    seen = {}
    for kind in ("work", "home", "junction", "charge", "end", "elevator"):   # 4.19: thêm cửa thang máy
        img = QImage(60, 60, QImage.Format.Format_ARGB32); img.fill(QColor(235, 238, 242))
        p = QPainter(img); p.setRenderHint(QPainter.RenderHint.Antialiasing)
        RS.draw_symbol(p, 30, 30, kind, 14, RS.TYPE_COLOR[kind], label="" if kind == "charge" else "1"); p.end()
        painted = sum(1 for x in range(60) for y in range(60) if img.pixelColor(x, y) != QColor(235, 238, 242))
        seen[kind] = painted
        assert painted > 150, kind
    assert seen["junction"] != seen["work"] != seen["home"]                 # diện tích khác nhau = hình khác nhau
    cols = {k: RS.TYPE_COLOR[k].name() for k in RS.TYPE_COLOR}
    assert len(set(cols.values())) == len(RS.TYPE_COLOR) == 6           # mỗi loại một màu riêng
    for k in RS.TYPE_COLOR:
        assert not RS.type_icon(k).isNull()


def test_to_items_accepts_legacy_tuples_and_dicts():
    _qapp()
    from agv_hmi.ui import route_style as RS
    it = RS.to_items([(1, 2, "1"), (3, 4, "2", "Kho", "work", "n2"), {"x": 0, "y": 0, "label": "E"}])
    assert it[0]["type"] == "" and it[1]["name"] == "Kho" and it[2]["label"] == "E"
    assert RS.kind_of(it[0], 0) == "work" and RS.kind_of(it[2], 2) == "end"
    assert RS.color_of(it[0], 0) == RS.TYPE_COLOR["home"] and RS.color_of(it[0], 1) == RS.TYPE_COLOR["work"]  # điểm cũ


def test_routes_page_preview_matches_navigation_overlay_and_names():
    _qapp()
    from agv_hmi.ui.routes_page import RoutesPage
    from agv_hmi.ui import route_style as RS
    import copy
    rp = RoutesPage(role="operator") if "role" in RoutesPage.__init__.__code__.co_varnames else RoutesPage()
    assert rp.map_widget._wp_overlay is True                         # đường nối + mũi tên bật
    rp._current_route = {"id": "r", "name": "CAB", "map_path": "", "waypoints": copy.deepcopy(CAB)}
    rp._build_wp_status_list(rp._current_route["waypoints"])
    txt = [l.text() for l in rp._wp_status_labels]
    assert "Ngã 3 A" in txt[1] and "Kho B" in txt[2] and txt[0].startswith("□ 1")
    rp.map_widget.set_waypoints([(w["x"], w["y"], w["label"], w["name"], w["type"], w["node"]) for w in CAB])
    got = []
    rp.wp_progress_signal.connect(lambda i, s: got.append((i, s)))
    rp.set_wp_status(0, "done"); rp.set_wp_status(1, "moving")
    assert rp.map_widget._wp_status == {0: "done", 1: "moving"} and got == [(0, "done"), (1, "moving")]
    rp.set_wp_status(1, "pending")
    assert 1 not in rp.map_widget._wp_status
    img = _render(rp.map_widget)                                     # không ném lỗi khi vẽ
    assert img.width() == 700


def test_map_widget_draws_every_type_with_status_without_error():
    _qapp()
    from agv_hmi.ui.map_widget import MapWidget
    import numpy as np
    from types import SimpleNamespace as NS
    m = MapWidget()
    g = np.zeros((100, 200), dtype=np.int16)
    m.update_map(NS(info=NS(width=200, height=100, resolution=0.05, origin=NS(position=NS(x=0.0, y=0.0))),
                    data=g.flatten().tolist()), reset_view=True)
    m.set_route_overlay(True)
    m.set_waypoints([(w["x"], w["y"], w["label"], w["name"], w["type"], w["node"]) for w in CAB])
    for i, st in enumerate(("done", "moving", "task", "stuck", "pending")):
        m.set_waypoint_status(i, st)
    m.set_selected_waypoint(3)
    img = _render(m)
    assert img.width() == 700
    m.set_waypoints([(1.0, 1.0, "1"), (3.0, 1.0, "E")])              # tuple cũ vẫn vẽ được
    _render(m)


def test_mission_messages_use_names():
    _qapp()
    from agv_hmi.ui.main_window import _wp_disp
    assert _wp_disp({"label": "3", "name": "Kho B"}) == "Kho B"
    assert _wp_disp({"label": "3", "name": "  "}) == "3" and _wp_disp({"label": "3"}) == "3" and _wp_disp({}) == "?"


def test_compact_path_and_fleet_progress_publish():
    _qapp()
    from agv_hmi.core import waypoint_model as WM
    path = WM.compact_path(CAB)
    assert path[1] == [5.0, 1.0, "2", "Ngã 3 A", "junction", "n2"] and len(path) == 5
    assert len(WM.compact_path([{"x": i, "y": 0, "label": str(i)} for i in range(200)])) == WM.MAX_PATH_POINTS
    from agv_hmi.ui.main_window import MainWindow
    w = MainWindow(role="engineer")
    sent = []
    w.set_fleet_map_context_callback(lambda d: sent.append(d) or True)
    w._publish_fleet_route_context({"id": "r1", "name": "CAB", "waypoints": CAB},
                                   {"map_id": "AGV001_20261219_KHO", "map_version": 1, "checksum": "", "active_yaml": "/x.yaml"})
    assert len(sent) == 1 and sent[0]["route_path"][2][3] == "Kho B" and sent[0]["waypoint_current"] == 0
    w._on_wp_progress(0, "moving"); w._on_wp_progress(0, "moving"); w._on_wp_progress(0, "done"); w._on_wp_progress(1, "moving")
    assert [d["waypoint_current"] for d in sent] == [0, 1, 2]        # chỉ publish khi đổi
    w._on_wp_progress(2, "stuck")
    assert len(sent) == 3
    w._fleet_ctx_payload = None
    w._on_wp_progress(3, "moving")                                   # chưa có route gắn Fleet: im lặng
    assert len(sent) == 3


def test_fleet_has_no_sample_graph_and_draws_robot_routes():
    _qapp()
    from agv_hmi.ui.fleet_map_widget import FleetMapWidget
    import agv_hmi.ui.fleet_map_widget as F
    assert not hasattr(F, "DEFAULT_FACTORY_GRAPH")
    fm = FleetMapWidget()
    assert fm.get_graph_nodes() == [] and fm.get_fixed_routes() == [] and not fm.has_graph()
    path = [[w["x"], w["y"], w["label"], w["name"], w["type"], w["node"]] for w in CAB]
    robots = [{"robot_id": "AGV001", "x": 3.0, "y": 1.0, "yaw": 0, "route_path": path, "waypoint_current": 3},
              {"robot_id": "AGV002", "x": 8.0, "y": 8.0, "yaw": 0, "route_path": [[7, 7, "1"], [9, 8, "2"]], "waypoint_current": 1},
              {"robot_id": "AGV003", "x": 0.0, "y": 0.0, "yaw": 0}]
    fm.set_robots(robots)
    assert [r["robot_id"] for r, _ in fm.robot_routes()] == ["AGV001", "AGV002"]
    assert fm.route_color("AGV001") != fm.route_color("AGV002")
    a = _render(fm, 900, 560)
    fm.set_show_robot_routes(False)
    b = _render(fm, 900, 560)
    assert any(a.pixel(x, y) != b.pixel(x, y) for x in range(0, 900, 3) for y in range(0, 560, 3))   # bật/tắt có tác dụng
    fm.set_selected_robot("AGV001"); fm.set_show_robot_routes(True); _render(fm, 900, 560)


def test_fleet_page_hides_lane_graph_controls_without_data():
    _qapp()
    from agv_hmi.ui.fleet_page import FleetPage
    fp = FleetPage()
    fp.show()
    assert not fp._map_widget.has_graph()
    assert all(not c.isVisible() for c in fp._graph_ctrls) and all(not c.isVisible() for c in fp._fixed_ctrls)
    assert "Chưa có đồ thị" in fp._route_info_lbl.text()
    fp._map_widget.set_factory_graph({"nodes": [{"node_id": "A", "x": 0, "y": 0}, {"node_id": "B", "x": 3, "y": 0}],
                                      "edges": [{"src": "A", "dst": "B"}],
                                      "fixed_routes": [{"id": "R1", "name": "n", "from": "A", "via": [], "to": "B"}]}, source="t")
    fp._refresh_graph_ui(); fp._populate_route_combos()
    assert all(c.isVisible() for c in fp._graph_ctrls) and fp._rt_fixed.isVisible() and fp._rt_fixed.count() == 2


def test_fleet_progress_text_shows_waypoint_name():
    _qapp()
    from agv_hmi.ui.fleet_page import FleetPage
    r = {"waypoint_current": 3, "waypoint_total": 5, "route_path": [[0, 0, "1"], [1, 0, "2"], [2, 0, "3", "Kho B"]]}
    assert FleetPage._wp_progress_text(r, 3, 5) == "3/5 · Kho B"
    assert FleetPage._wp_progress_text(r, 2, 5) == "2/5"                       # điểm không tên
    assert FleetPage._wp_progress_text({}, 2, 5) == "2/5" and FleetPage._wp_progress_text({}, 0, 0) == "—"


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
