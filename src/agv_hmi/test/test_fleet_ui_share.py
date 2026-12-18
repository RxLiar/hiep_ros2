"""Headless UI tests: Fleet page share button / map-sync row, Share-map dialog, network-check window."""
import os
import random
import sys
from pathlib import Path

import pytest

os.environ.setdefault("QT_QPA_PLATFORM", "offscreen")
HERE = Path(__file__).resolve()
sys.path.insert(0, str(HERE.parents[1]))
for candidate in (HERE.parents[2] / "agv_fleet", HERE.parents[3] / "agv_fleet"):
    if (candidate / "agv_fleet" / "map_share.py").is_file():
        sys.path.insert(0, str(candidate))

pytest.importorskip("PyQt6")
pytest.importorskip("yaml")
pytest.importorskip("agv_fleet.map_share")


@pytest.fixture(scope="module")
def qapp():
    from PyQt6.QtWidgets import QApplication
    return QApplication.instance() or QApplication([])


@pytest.fixture()
def registry(tmp_path):
    from agv_hmi.fleet.map_registry import HmiFleetMapRegistry
    src = tmp_path / "src"
    src.mkdir()
    (src / "kho.pgm").write_bytes(b"P5\n9 9\n255\n" + random.Random(1).randbytes(40000))
    (src / "kho.yaml").write_text(
        "image: kho.pgm\nresolution: 0.05\norigin: [0, 0, 0]\nnegate: 0\noccupied_thresh: 0.65\nfree_thresh: 0.25\n")
    reg = HmiFleetMapRegistry(root=tmp_path / "maps", library_dir=tmp_path / "lib")
    reg.register_new_map(str(src / "kho.yaml"), "Kho goc")
    return reg


def _dialog(qapp, registry, robots=None, agv="AGV001"):
    from agv_hmi.ui.map_share_dialog import MapShareDialog
    robots = robots if robots is not None else [{"robot_id": "AGV001"}, {"robot_id": "AGV002"}]
    dlg = MapShareDialog(lambda: robots, default_agv=agv, registry=registry)
    dlg._timer.stop()
    return dlg, robots


def test_preview_follows_the_naming_rule(qapp, registry):
    dlg, _ = _dialog(qapp, registry)
    assert not dlg._share.isEnabled()                     # no description yet
    dlg._desc.setText("Kho A tầng 1")
    dlg._date.setDate(dlg._date.date().fromString("2026-11-26", "yyyy-MM-dd"))
    assert dlg._preview.text() == "AGV001_20261126_KHO-A-TANG-1" and dlg._share.isEnabled()
    dlg._agv.setCurrentText("agv 002")                    # spaces/case are tolerated
    assert dlg._preview.text().startswith("AGV002_20261126_")
    dlg._agv.setCurrentText("1")                          # invalid AGV code
    assert not dlg._share.isEnabled() and dlg._preview.text().startswith("⚠")


def test_sharing_lists_the_map_with_robot_receipts(qapp, registry):
    dlg, robots = _dialog(qapp, registry)
    dlg._desc.setText("Kho A")
    dlg._date.setDate(dlg._date.date().fromString("2026-11-26", "yyyy-MM-dd"))
    record = registry.register_shared_map(dlg._source.currentData(), "AGV001", "2026-11-26", "Kho A")
    dlg._fill_list()
    assert dlg._table.rowCount() == 1 and dlg._table.item(0, 4).text() == "0/2"
    robots[0]["shared_maps"] = [record["map_id"]]
    dlg._fill_list()
    assert dlg._table.item(0, 4).text() == "1/2"
    robots[1]["shared_maps"] = [record["map_id"]]
    dlg._fill_list()
    assert dlg._table.item(0, 4).text() == "2/2"
    dlg._update_preview()
    assert dlg._preview.text() == "AGV001_20261126_KHO-A-2"       # same inputs again -> unique id


def test_share_button_click_flow(qapp, registry, monkeypatch):
    from PyQt6.QtWidgets import QMessageBox
    dlg, _ = _dialog(qapp, registry)
    shown = []
    monkeypatch.setattr(QMessageBox, "question", lambda *a, **k: QMessageBox.StandardButton.Yes)
    monkeypatch.setattr(QMessageBox, "information", lambda *a, **k: shown.append(a[2]))
    monkeypatch.setattr(QMessageBox, "warning", lambda *a, **k: shown.append("WARN " + a[2]))
    dlg._desc.setText("Kho B")
    before = dlg._source.currentData()
    dlg._on_share()
    assert shown and "WARN" not in shown[0] and "KHO-B" in shown[0]
    assert dlg._desc.text() == "" and dlg._source.currentData() == before   # source selection is kept
    assert len(registry.shared_map_ids()) == 1


def test_share_failure_is_reported_not_raised(qapp, registry, monkeypatch):
    from PyQt6.QtWidgets import QMessageBox
    dlg, _ = _dialog(qapp, registry)
    msgs = []
    monkeypatch.setattr(QMessageBox, "question", lambda *a, **k: QMessageBox.StandardButton.Yes)
    monkeypatch.setattr(QMessageBox, "warning", lambda *a, **k: msgs.append(a[2]))
    monkeypatch.setattr(registry, "register_shared_map", lambda *a, **k: (_ for _ in ()).throw(OSError("disk full")))
    dlg._desc.setText("X")
    dlg._on_share()
    assert msgs and "disk full" in msgs[0]


def test_received_count_helper():
    from agv_hmi.ui.map_share_dialog import received_count
    robots = [{"shared_maps": ["A"]}, {"shared_maps": None}, {}, "junk"]
    assert received_count("A", robots) == (1, 3)


def test_fleet_page_share_button_and_sync_row(qapp, tmp_path, monkeypatch):
    monkeypatch.setenv("HOME", str(tmp_path))
    from agv_hmi.ui.fleet_page import FleetPage
    page = FleetPage()
    assert not page._share_btn.isEnabled()
    page.control.server_active = lambda: True
    page.control.set_engineer(True)                       # fires engineer_changed
    assert page._share_btn.isEnabled() and page._share_btn.toolTip()
    page.control.set_engineer(False)
    assert not page._share_btn.isEnabled()

    import json
    robots = [{"robot_id": "AGV001", "robot_name": "a", "connection": "online", "fleet_health": "online",
               "map_sync_state": "downloading", "map_sync_percent": 40},
              {"robot_id": "AGV002", "robot_name": "b", "connection": "online", "fleet_health": "online",
               "map_sync_state": "synced"}]
    page.update_snapshot_json(json.dumps({"schema": "agv_fleet_snapshot_v1", "summary": {"total": 2}, "robots": robots}))
    assert "40%" in page._detail_labels["map_sync"].text()
    page._render_detail(robots[1])
    assert "✅" in page._detail_labels["map_sync"].text()
    page._render_detail({"robot_id": "AGV003"})            # old agent without the new fields
    assert page._detail_labels["map_sync"].text().endswith("—")


def test_net_check_dialog_renders_findings(qapp):
    from agv_hmi.ui import fleet_net_dialog as nd
    text = nd.render([("ok", "nd_ping_ok", ("192.168.1.10",)), ("bad", "nd_mc_fail_nopeers", (20,)),
                      ("warn", "nd_firewall", (12400, 12649))])
    assert "✅" in text and "❌" in text and "⚠️" in text and "12400" in text and "192.168.1.10" in text
    assert not text.split("\n")[2].startswith("❌ ✘")      # the leading ✘/✔ of the message is not doubled


def test_control_panel_peers_field_round_trip(qapp, tmp_path, monkeypatch):
    monkeypatch.setenv("HOME", str(tmp_path))
    from agv_hmi.ui.fleet_page import FleetPage
    page = FleetPage()
    ctl = page.control
    ctl._f_peers.setText("192.168.1.10, 192.168.1.11")
    cfg = ctl._cfg_from_form()
    assert cfg.fleet_peers == "192.168.1.10, 192.168.1.11"
    from agv_hmi.core import fleet_config as FC
    assert FC.agent_cmd(cfg)[-1] == "static_peers:=192.168.1.10,192.168.1.11"


def _library_with_original(tmp_path, registry):
    """~/maps/phong_hop.yaml - the file name the operator knows."""
    lib = tmp_path / "lib"
    lib.mkdir(exist_ok=True)
    (lib / "phong_hop.pgm").write_bytes(b"P5\n9 9\n255\n" + random.Random(9).randbytes(30000))
    (lib / "phong_hop.yaml").write_text(
        "image: phong_hop.pgm\nresolution: 0.05\norigin: [0, 0, 0]\nnegate: 0\n"
        "occupied_thresh: 0.65\nfree_thresh: 0.25\n")
    return lib / "phong_hop.yaml"


def test_dialog_lists_library_files_by_name_and_shows_the_mapping(qapp, registry, tmp_path):
    original = _library_with_original(tmp_path, registry)
    dlg, robots = _dialog(qapp, registry)
    labels = [dlg._source.itemText(i) for i in range(dlg._source.count())]
    assert labels[0].startswith("phong_hop.yaml") and "Fleet" not in labels[0]
    dlg._source.setCurrentIndex(0)
    dlg._desc.setText("Phòng họp tầng 1")
    assert not dlg._dup.isVisible()

    record = registry.register_shared_map(str(original), "AGV001", "2026-11-26", "Phòng họp tầng 1")
    assert record["source_name"] == "phong_hop.yaml"
    assert (registry.library_dir / (record["map_id"] + ".yaml")).is_file()           # name == Map ID
    dlg._fill_sources(); dlg._fill_list()
    labels = [dlg._source.itemText(i) for i in range(dlg._source.count())]
    assert any(l.startswith("phong_hop.yaml") and record["map_id"] in l for l in labels)      # original now tagged
    assert any(l.startswith(record["map_id"] + ".yaml") for l in labels)                      # Fleet copy listed
    assert dlg._table.item(0, 1).text() == "phong_hop.yaml" and dlg._table.item(0, 0).text() == record["map_id"]
    dlg._source.setCurrentIndex(dlg._source.findData(str(original)))
    dlg._update_preview()
    assert record["map_id"] in dlg._dup.text()                                       # duplicate warning (isVisible needs show())


def test_receipt_tooltip_names_the_robots(qapp, registry):
    dlg, robots = _dialog(qapp, registry, robots=[{"robot_id": "AGV001"}, {"robot_id": "AGV002"}])
    record = registry.register_shared_map(dlg._source.currentData(), "AGV001", "2026-11-26", "Kho A")
    robots[0]["shared_maps"] = [record["map_id"]]
    dlg._fill_list()
    tip = dlg._table.item(0, 4).toolTip()
    assert "AGV001" in tip.split("\n")[0] and "AGV002" in tip.split("\n")[1]


def test_map_library_page_shows_fleet_names(qapp, registry, tmp_path, monkeypatch):
    from agv_hmi.ui import map_library_page as ml
    original = _library_with_original(tmp_path, registry)
    record = registry.register_shared_map(str(original), "AGV001", "2026-11-26", "Phòng họp tầng 1")
    monkeypatch.setattr(ml, "MAPS_DIR", str(registry.library_dir))
    monkeypatch.setattr(ml, "THUMB_DIR", str(tmp_path / "thumbs"))
    monkeypatch.setattr(ml, "HmiFleetMapRegistry", lambda: registry)
    page = ml.MapLibraryPage()
    cards = {os.path.basename(c._path): c for c in page.findChildren(ml._MapCard)}
    assert set(cards) == {"phong_hop.yaml", record["map_id"] + ".yaml"}
    fleet_card, orig_card = cards[record["map_id"] + ".yaml"], cards["phong_hop.yaml"]
    texts = [t for t, _ in fleet_card._fleet_lines()]
    assert any("Phòng họp tầng 1" in t and "2026-11-26" in t for t in texts)
    assert any("phong_hop.yaml" in t for t in texts)                                 # original name is shown
    assert [t for t, _ in orig_card._fleet_lines()] == [f"→ đã chia sẻ lên Fleet thành {record['map_id']}"]
    assert fleet_card._show_image_preview(__import__("PyQt6.QtWidgets", fromlist=["QLabel"]).QLabel())
