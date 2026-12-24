"""5.1.2 — icon trên thanh dock; trang Đội xe: làn không khớp bản đồ phải báo, cụm nút không chồng nhau."""
import json, os, re, sys
os.environ.setdefault("QT_QPA_PLATFORM", "offscreen")
HERE = os.path.dirname(os.path.abspath(__file__)); sys.path.insert(0, os.path.join(HERE, ".."))
import numpy as np, pytest
_app = None


@pytest.fixture
def page(tmp_path, monkeypatch):
    global _app
    from PyQt6.QtWidgets import QApplication
    _app = QApplication.instance() or QApplication([])
    from agv_hmi.core import acs_graph as AG
    from agv_hmi.ui.fleet_page import FleetPage
    monkeypatch.setattr(AG, "GRAPH_DIR", tmp_path / "g"); (tmp_path / "g" / "maps").mkdir(parents=True)
    a = np.full((200, 300), 254, np.uint8); a[:, 150] = 0                     # tường dọc giữa map, x = 7,5 m
    (tmp_path / "m.pgm").write_bytes(b"P5\n300 200\n255\n" + a.tobytes()); (tmp_path / "m.yaml").write_text("image: m.pgm\nresolution: 0.05\norigin: [0, 0, 0]\nnegate: 0\n")
    p = FleetPage(); p.resize(1000, 900); p.show(); mw = p._map_widget
    monkeypatch.setattr(mw, "_load_registered_map", lambda mid: mw.load_map_file(str(tmp_path / "m.yaml")))
    p._current_map_filter = "M00001"; p._refresh_view()
    yield p, tmp_path
    from PyQt6 import sip
    p.hide(); sip.delete(p)                                                  # không dọn thì các test đổi giao diện sau đó rất chậm


G = lambda mid, *xs: {"map_id": mid, "nodes": [{"node_id": f"N{i}", "x": x, "y": 5, "label": f"Điểm {i}"} for i, x in enumerate(xs)], "edges": [{"edge_id": "E", "src": "N0", "dst": "N1"}],
                      "fixed_routes": [{"id": f"R{i}", "name": f"Tuyến {i}", "from": "N0", "to": "N1"} for i in range(4)]}


def test_app_name_matches_desktop_file():
    from agv_hmi import install_app as I
    src = open(os.path.join(HERE, "..", "agv_hmi", "main.py"), encoding="utf-8").read()
    assert re.search(r'setApplicationName\("([^"]+)"\)', src).group(1) == re.search(r"StartupWMClass=(\S+)", I.DESKTOP).group(1) == "agv-hmi"


def test_wrong_lane_file_is_reported_and_removable(page):
    p, tmp = page; mw = p._map_widget
    mw.set_factory_graph(G("factory_main", 2, 12), source="/tmp/f.json"); p._refresh_graph_ui()
    assert mw.graph_mismatch() == {"other": "factory_main", "walls": 1, "out": 0}
    assert p._graph_warn.isVisible() and "factory_main" in p._graph_warn.text() and p._btn_drop.isVisible()
    p._btn_drop.click(); assert not mw.has_graph() and not p._graph_warn.isVisible() and not p._btn_drop.isVisible()
    mw.set_factory_graph(G("M00001", 2, 5), source="/tmp/f.json"); p._refresh_graph_ui()
    assert mw.graph_mismatch() == {} and not p._graph_warn.isVisible(), "làn đúng bản đồ thì không báo"


def test_acs_graph_appears_without_reselecting_map(page):
    p, tmp = page; assert not p._rt_from.isVisible()
    g = G("M00001", 2, 5); (tmp / "g" / "maps" / "M00001.json").write_text(json.dumps({**g, "version": 1}))
    p._refresh_view(); assert p._rt_from.isVisible() and p._rt_from.count() == 2 and not p._btn_drop.isVisible()


@pytest.mark.parametrize("w", [560, 1000, 1500])
def test_lane_controls_do_not_overlap(page, w):
    from PyQt6.QtCore import QPoint, QRect
    p, _ = page; p.resize(w, 900); p._table_panel.set_collapsed(True, animate=False, persist=False)
    p._map_widget.set_factory_graph(G("factory_main", 2, 12), source="/tmp/f.json"); p._populate_route_combos(); p._refresh_graph_ui()
    for _ in range(5):
        _app.processEvents()
    ws = [x for x in (*p._graph_ctrls, *p._fixed_ctrls, p._chk_robot_routes, p._btn_drop, p._route_info_lbl, p._graph_warn, p._map_widget) if x.isVisible()]
    rs = [QRect(x.mapTo(p, QPoint(0, 0)), x.size()) for x in ws]
    assert not [(i, j) for i in range(len(rs)) for j in range(i) if rs[i].intersects(rs[j])]
