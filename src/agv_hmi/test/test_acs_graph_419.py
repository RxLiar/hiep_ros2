"""4.19 — HMI: đồ thị chung ACS (cache), bắt điểm vào nút ACS, đề xuất route, loại điểm cửa thang máy."""
import json
import os
import sys
import tempfile
from pathlib import Path

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, os.path.join(HERE, ".."))
os.environ.setdefault("QT_QPA_PLATFORM", "offscreen")
if "HOME" not in os.environ or not os.environ["HOME"].startswith(tempfile.gettempdir()):
    os.environ["HOME"] = tempfile.mkdtemp()

_APP = None
MAP_ID = "AGV001_20261219_KHO-A"


def _qapp():
    global _APP
    from PyQt6.QtWidgets import QApplication
    _APP = QApplication.instance() or QApplication([])
    return _APP


def _graph_dir(tmp):
    d = Path(tmp) / "acs_graph"
    (d / "maps").mkdir(parents=True)
    (d / "index.json").write_text(json.dumps({"schema": "acs_graph_index_v1", "version": 5,
                                              "maps": {MAP_ID: {"nodes": 3, "edges": 2, "sha256": "s"}}}))
    (d / "maps" / f"{MAP_ID}.json").write_text(json.dumps({
        "schema": "acs_graph_map_v1", "version": 5, "map_id": MAP_ID, "sha256": "s",
        "nodes": [{"id": "N00001", "x": 1.0, "y": 1.0, "type": "HOME", "label": "Home"},
                  {"id": "N00002", "x": 4.0, "y": 1.0, "type": "INTERSECTION", "label": ""},
                  {"id": "N00003", "x": 4.0, "y": 3.0, "type": "ELEVATOR_DOOR", "label": "Thang A"}],
        "edges": [{"id": "E00001", "u": "N00001", "v": "N00002", "bidirectional": True},
                  {"id": "E00002", "u": "N00002", "v": "N00003", "bidirectional": True, "forbidden": True}]}))
    return d


def _map_file(tmp, name=MAP_ID):
    p = Path(tmp) / "maps"
    p.mkdir(exist_ok=True)
    w, h = 120, 100
    (p / f"{name}.pgm").write_bytes(f"P5\n{w} {h}\n255\n".encode() + bytes([254]) * (w * h))
    (p / f"{name}.yaml").write_text(f"image: {name}.pgm\nresolution: 0.05\norigin: [0.0, 0.0, 0.0]\nnegate: 0\n"
                                    "occupied_thresh: 0.65\nfree_thresh: 0.196\n")
    return str(p / f"{name}.yaml")


# --------------------------------------------------------------------------------- lõi
def test_core_cache_snap_and_map_id():
    from agv_hmi.core import acs_graph as AG
    with tempfile.TemporaryDirectory() as tmp:
        gd = _graph_dir(tmp)
        g = AG.load_map(MAP_ID, gd)
        assert g["version"] == 5 and len(g["nodes"]) == 3
        assert AG.load_map("../etc", gd)["nodes"] == [] and AG.load_map("M00009", gd)["nodes"] == []
        x, y, n = AG.snap_point(g["nodes"], 1.2, 0.9)
        assert (x, y, n["id"]) == (1.0, 1.0, "N00001")
        assert AG.snap_point(g["nodes"], 2.5, 2.5)[2] is None
        assert AG.map_id_for_yaml(f"/x/{MAP_ID}.yaml") == MAP_ID
        assert AG.map_id_for_yaml(f"/home/u/.agv_hmi/fleet_maps/{MAP_ID}/active.yaml") == MAP_ID

        class Reg:
            def list_maps(self):
                return [{"map_id": "M00042", "active_yaml": "/nope", "source_yaml": os.path.join(tmp, "kho.yaml")}]
        Path(tmp, "kho.yaml").write_text("image: x\n")
        assert AG.map_id_for_yaml(os.path.join(tmp, "kho.yaml"), Reg()) == "M00042"
        assert AG.map_id_for_yaml(os.path.join(tmp, "khac.yaml"), Reg()) == ""


def test_core_build_proposal_and_ack_mapping():
    from agv_hmi.core import acs_graph as AG
    wps = [{"label": "1", "x": 1, "y": 1, "type": "home", "node": "n1", "name": "Home", "acs_node": "N00001", "tasks": []},
           {"label": "2", "x": 4, "y": 1, "type": "junction", "node": "n2", "tasks": []},
           {"label": "3", "x": 4, "y": 3, "type": "elevator", "node": "n3", "tasks": []},
           {"label": "E", "x": 4, "y": 3, "type": "end", "node": "", "tasks": []}]
    sts = [{"id": "s1", "name": "Sạc 1", "kind": "charge", "x": 0, "y": 5, "yaw": 1.0},
           {"id": "s2", "name": "Bàn", "kind": "normal", "x": 9, "y": 9}]
    p = AG.build_proposal(MAP_ID, wps, route_name="Tuyến A", route_id="r1", stations=sts, base_version=5)
    assert p["schema"] == "acs_route_proposal_v1" and p["base_graph_version"] == 5
    assert [v["type"] for v in p["visits"]] == ["home", "junction", "elevator"], "bỏ điểm E"
    assert p["visits"][0]["acs_node"] == "N00001"
    assert [s["id"] for s in p["stations"]] == ["s1"], "chỉ gửi trạm sạc / home"
    for bad_map in ("", "kho a"):
        try:
            AG.build_proposal(bad_map, wps)
            raise AssertionError("phải báo map chưa có mã")
        except ValueError:
            pass
    try:
        AG.build_proposal(MAP_ID, [wps[-1]])
        raise AssertionError("phải báo lộ trình rỗng")
    except ValueError:
        pass
    n = AG.apply_ack_mapping(wps, {"mapping": {"n2": "N00002", "n3": "N00003", "zz": "N9"}})
    assert n == 2 and wps[1]["acs_node"] == "N00002"
    assert "cần duyệt" in AG.describe_ack({"status": "needs_review", "conflicts": [{"detail": "trùng loại"}]})
    assert "trùng loại" in AG.describe_ack({"status": "needs_review", "conflicts": [{"detail": "trùng loại"}]})


def test_elevator_type_has_no_tasks():
    from agv_hmi.core import waypoint_model as WM
    assert WM.ELEVATOR in WM.PICKABLE and not WM.allows_tasks("elevator")
    wps = WM.normalize([{"label": "1", "x": 0, "y": 0, "type": "elevator", "tasks": [{"type": "wait"}]}])
    assert wps[0]["tasks"] == []
    wps = WM.normalize([{"label": "1", "x": 0, "y": 0, "type": "work", "node": "n1", "tasks": [{"type": "wait"}]}])
    assert WM.set_node_type(wps, 0, WM.ELEVATOR) == 1 and wps[0]["tasks"] == []
    sys.path.insert(0, os.path.join(HERE, "..", "..", "agv_fleet"))
    from agv_fleet.protocol import sanitize_route_path
    assert sanitize_route_path([[0, 0, "1", "", "elevator", "n1"]])[0][4] == "elevator"


# --------------------------------------------------------------------------------- giao diện
def test_navigation_panel_overlay_snap_propose_ack():
    _qapp()
    from agv_hmi.core import acs_graph as AG
    with tempfile.TemporaryDirectory() as tmp:
        AG.GRAPH_DIR = _graph_dir(tmp)
        from agv_hmi.ui.navigation_page import NavigationPage
        p = NavigationPage(role="engineer")
        assert p.load_map_path(_map_file(tmp))
        assert p._acs_panel.map_id == MAP_ID and p._acs_panel.graph["version"] == 5
        assert len(p.map_widget._acs_nodes) == 3 and len(p.map_widget._acs_edges) == 2
        assert "v5" in p._acs_panel._info.text()
        p._on_map_click(1.15, 1.1)                          # gần nút Home => bắt vào nút
        p._on_map_click(2.4, 2.4)                           # chỗ trống => điểm tự do
        p._on_map_click(4.1, 3.2)                           # cửa thang
        w = p._waypoints
        assert (w[0]["x"], w[0]["y"], w[0]["acs_node"], w[0]["name"]) == (1.0, 1.0, "N00001", "Home")
        assert "acs_node" not in w[1] and (w[1]["x"], w[1]["y"]) == (2.4, 2.4)
        assert w[2]["acs_node"] == "N00003" and w[2]["name"] == "Thang A"
        assert w[0]["type"] == "home" and w[2]["type"] == "elevator", "điểm bắt vào nút ACS lấy loại của nút"
        got = []
        p.acs_propose_signal.connect(got.append)
        p._route_name.setText("Tuyến thử")
        p._acs_propose()
        assert got and got[0]["map_id"] == MAP_ID and got[0]["route"]["name"] == "Tuyến thử"
        assert len(got[0]["visits"]) == 3 and got[0]["base_graph_version"] == 5
        p.on_acs_ack({"schema": "acs_route_ack_v1", "status": "merged", "mapping": {w[1]["node"]: "N00009"},
                      "added_nodes": 1, "added_edges": 2})
        assert w[1]["acs_node"] == "N00009"
        assert "bản nháp" in p._acs_panel._result.text()
        p._acs_panel._show.setChecked(False)
        assert p.map_widget._acs_nodes == []
        # đồ thị mới từ cầu MQTT => đọc lại cache
        p.on_acs_graph({"version": 6, "maps": {}, "pending_proposals": 2})
        assert "2 đề xuất" in p._acs_panel._info.text()


def test_navigation_operator_has_no_propose_and_no_snap():
    _qapp()
    from agv_hmi.core import acs_graph as AG
    with tempfile.TemporaryDirectory() as tmp:
        AG.GRAPH_DIR = _graph_dir(tmp)
        from agv_hmi.ui.navigation_page import NavigationPage
        p = NavigationPage(role="operator")
        p.load_map_path(_map_file(tmp))
        assert p._acs_panel._btn.isHidden() and not p._acs_panel.snap_on()
        assert len(p.map_widget._acs_nodes) == 3, "operator vẫn xem được đồ thị"


def test_map_without_id_disables_propose():
    _qapp()
    from agv_hmi.core import acs_graph as AG
    with tempfile.TemporaryDirectory() as tmp:
        AG.GRAPH_DIR = _graph_dir(tmp)
        from agv_hmi.ui.navigation_page import NavigationPage
        p = NavigationPage(role="engineer")
        p.load_map_path(_map_file(tmp, "kho_cu"))
        assert p._acs_panel.map_id == "" and not p._acs_panel._btn.isEnabled()


def test_main_window_wiring_names_exist():
    from agv_hmi.ui.main_window import MainWindow
    for name in ("on_acs_graph", "on_acs_route_ack", "acs_proposal_signal"):
        assert hasattr(MainWindow, name), name
    src = Path(HERE, "..", "agv_hmi", "main.py").read_text(encoding="utf-8")
    assert "acs_route_ack_signal" in src and "publish_acs_route_proposal" in src
