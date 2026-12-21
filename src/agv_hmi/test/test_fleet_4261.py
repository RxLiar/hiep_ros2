"""4.26.1 — Fleet monitor: nạp JSON đồ thị (cả định dạng ACS 4.19+), không tự nạp factory_map.json MẪU,
tự vẽ đồ thị chung ACS của map đang xem, báo rõ khi máy không có file map."""
import json
import os
import tempfile
from pathlib import Path

import pytest

HOME = tempfile.mkdtemp()
os.environ["HOME"] = HOME
os.environ.setdefault("QT_QPA_PLATFORM", "offscreen")


@pytest.fixture(scope="module")
def W():
    from PyQt6.QtWidgets import QApplication
    app = QApplication.instance() or QApplication([])
    sample = Path(HOME) / "tbd_amra_platform" / "acs_server" / "acs_traffic_control"
    sample.mkdir(parents=True)
    (sample / "factory_map.json").write_text(json.dumps({"nodes": [{"node_id": "ST_HOME_01", "x": 2, "y": 2}],
                                                         "edges": []}))
    from agv_hmi.ui.fleet_map_widget import FleetMapWidget
    return app, FleetMapWidget


def test_sample_factory_map_not_autoloaded(W):
    _, FMW = W
    w = FMW()
    assert not w.has_graph(), "không được tự vẽ đồ thị MẪU của repo ACS lên map thật"


def test_load_list_dict_and_bundle_formats(W, tmp_path):
    _, FMW = W
    w = FMW()
    lst = tmp_path / "a.json"
    lst.write_text(json.dumps({"map_id": "M00001", "nodes": [{"node_id": "A", "x": 0, "y": 0},
                                                             {"node_id": "B", "x": 3, "y": 4}],
                               "edges": [{"edge_id": "E1", "src": "A", "dst": "B"}]}))
    assert w.load_factory_graph(str(lst)) and len(w.get_graph_nodes()) == 2 and w.graph_map_id == "M00001"
    assert w.shortest_path("A", "B") == ["A", "B"] and abs(w.path_distance_m(["A", "B"]) - 5.0) < 1e-9
    dct = tmp_path / "b.json"                       # đồ thị ACS 4.19+: nodes/edges là DICT theo mã
    dct.write_text(json.dumps({"graph": {"nodes": {"N1": {"x": 0, "y": 0, "node_type": "WAYPOINT"},
                                                   "N2": {"x": 1, "y": 0}},
                                         "edges": {"E9": {"src": "N1", "dst": "N2", "bidirectional": True}}},
                               "map_id": "M00002"}))
    assert w.load_factory_graph(str(dct)) and {n["id"] for n in w.get_graph_nodes()} == {"N1", "N2"}
    assert w.shortest_path("N2", "N1") == ["N2", "N1"] and w.graph_map_id == "M00002"
    bad = tmp_path / "c.json"
    bad.write_text(json.dumps({"robots": []}))
    assert not w.load_factory_graph(str(bad)) and "nút" in w.last_graph_error
    assert len(w.get_graph_nodes()) == 2, "file hỏng không xoá đồ thị đang có"
    junk = tmp_path / "d.json"
    junk.write_text("{not json")
    assert not w.load_factory_graph(str(junk)) and "JSON" in w.last_graph_error


def test_acs_graph_cache_overlay_and_missing_map_hint(W):
    _, FMW = W
    from agv_hmi.core import acs_graph as AG
    d = AG.GRAPH_DIR / "maps"
    d.mkdir(parents=True, exist_ok=True)
    (d / "M00007.json").write_text(json.dumps({"map_id": "M00007", "version": 3,
                                               "nodes": [{"node_id": "K1", "x": 1, "y": 1}], "edges": []}))
    w = FMW()
    w.set_map_id("M00007")
    assert [n["id"] for n in w.get_graph_nodes()] == ["K1"], "tự vẽ đồ thị chung ACS của map đang xem"
    assert w.map_image_missing(), "máy chưa có file map -> báo"
    w.set_map_id("M00008")
    assert not w.has_graph()
    w.set_factory_graph({"nodes": [{"node_id": "X", "x": 0, "y": 0}]}, source="/tmp/x.json")
    w.set_map_id("M00007")
    assert [n["id"] for n in w.get_graph_nodes()] == ["X"], "không ghi đè đồ thị người dùng tự nạp"
