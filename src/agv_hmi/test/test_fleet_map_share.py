"""HMI <-> agv_fleet integration of shared maps (pure Python, no Qt/ROS).

Server computer:  HmiFleetMapRegistry.register_shared_map()  ->  MapShareServer.scan()
Robot computer:   MapSyncClient installs the bundle          ->  HmiFleetMapRegistry sees the same map.
"""
import json
import random
import sys
from pathlib import Path

import pytest

HERE = Path(__file__).resolve()
sys.path.insert(0, str(HERE.parents[1]))                   # agv_hmi
for candidate in (HERE.parents[2] / "agv_fleet", HERE.parents[3] / "agv_fleet"):
    if (candidate / "agv_fleet" / "map_share.py").is_file():
        sys.path.insert(0, str(candidate))                 # agv_fleet (sibling package in the workspace)

pytest.importorskip("yaml")
map_share = pytest.importorskip("agv_fleet.map_share")
protocol = pytest.importorskip("agv_fleet.protocol")

from agv_hmi.fleet import map_registry as reg  # noqa: E402


def _source_map(tmp: Path) -> Path:
    src = tmp / "src"
    src.mkdir()
    (src / "kho.pgm").write_bytes(b"P5\n9 9\n255\n" + random.Random(5).randbytes(120_000))
    (src / "kho.yaml").write_text(
        "image: kho.pgm\nresolution: 0.05\norigin: [-1.0, -2.0, 0.0]\nnegate: 0\n"
        "occupied_thresh: 0.65\nfree_thresh: 0.25\n")
    return src / "kho.yaml"


def test_id_rules_are_identical_in_hmi_and_agv_fleet():
    assert reg.MAP_ID_RE.pattern == protocol.MAP_ID_RE.pattern
    import re
    ros_node_src = (HERE.parents[1] / "agv_hmi" / "ros" / "ros_node.py").read_text(encoding="utf-8")
    assert re.search(r"_MAP_ID_RE = re.compile\(r\"%s\"\)" % re.escape(protocol.MAP_ID_RE.pattern), ros_node_src)


def test_registry_accepts_both_id_formats():
    assert reg._normalize_map_id("m02101") == "M02101"
    assert reg._normalize_map_id("agv001_20261126_kho-a") == "AGV001_20261126_KHO-A"
    for bad in ("", "M123", "AGV001", "../x", "AGV001_2026_X"):
        with pytest.raises(ValueError):
            reg._normalize_map_id(bad)


def test_share_then_robot_receives_and_recognises_the_map(tmp_path):
    server_root, robot_root = tmp_path / "server_maps", tmp_path / "robot_maps"
    server_reg = reg.HmiFleetMapRegistry(root=server_root, library_dir=tmp_path / "server_lib")
    record = server_reg.register_shared_map(str(_source_map(tmp_path)), "agv001", "2026-11-26", "Kho A tầng 1")

    assert record["map_id"] == "AGV001_20261126_KHO-A-TANG-1"
    assert record["shared"] and record["description"] == "Kho A tầng 1" and record["agv_code"] == "AGV001"
    assert server_reg.shared_map_ids() == [record["map_id"]]
    assert server_reg.get(record["map_id"])["bundle_sha256"] == record["bundle_sha256"]

    # same AGV, same day, same description -> a second, distinct id
    again = server_reg.register_shared_map(record["active_yaml"], "AGV001", "2026-11-26", "Kho A tầng 1")
    assert again["map_id"] == record["map_id"] + "-2"

    # --- the Fleet Server publishes it, a robot downloads it
    server = map_share.MapShareServer(server_root)
    server.scan()
    assert {e["map_id"] for e in server.public_entries()} == {record["map_id"], again["map_id"]}

    sent = []
    client = map_share.MapSyncClient(robot_root, send_request=lambda mid, sha: sent.append((mid, sha)))
    client.on_catalog(server.catalog_json())
    while sent:
        mid, sha = sent.pop(0)
        server.handle_request(map_share.make_request("AGV002", mid, sha), 0.0)
        for text in server.pop_chunks(10_000, 0.0):
            client.on_chunk(text)
        server._finished_at.clear()
    assert client.status()["state"] == "synced"

    # --- the robot's HMI registry sees both maps without any extra step
    robot_reg = reg.HmiFleetMapRegistry(root=robot_root, library_dir=tmp_path / "robot_lib")
    got = robot_reg.get(record["map_id"])
    assert got and got["origin"] == "fleet" and got["name"] == "Kho A tầng 1"
    assert set(robot_reg.shared_map_ids()) == {record["map_id"], again["map_id"]}

    # a route created from the received active.yaml resolves to the shared id (same checksum), no new M-id
    ensured = robot_reg.ensure_registered(got["active_yaml"])
    assert ensured["map_id"] in (record["map_id"], again["map_id"])
    assert not [m for m in robot_reg.list_maps() if m["map_id"].startswith("M")]


def test_registry_get_falls_back_to_manifest_when_registry_json_is_missing(tmp_path):
    server_root, robot_root = tmp_path / "s", tmp_path / "r"
    rec = reg.HmiFleetMapRegistry(root=server_root, library_dir=tmp_path / "server_lib").register_shared_map(
        str(_source_map(tmp_path)), "AGV001", "2026-11-26", "X")
    server = map_share.MapShareServer(server_root); server.scan()
    sent = []
    client = map_share.MapSyncClient(robot_root, send_request=lambda m, s: sent.append((m, s)))
    client.on_catalog(server.catalog_json())
    server.handle_request(map_share.make_request("AGV002", *sent[0]), 0.0)
    for text in server.pop_chunks(10_000, 0.0):
        client.on_chunk(text)
    (robot_root / "registry.json").unlink()                      # e.g. the agent and the HMI raced on this file
    assert reg.HmiFleetMapRegistry(root=robot_root, library_dir=tmp_path / "robot_lib").get(rec["map_id"])["map_id"] == rec["map_id"]


def test_failed_share_leaves_nothing_behind(tmp_path):
    registry = reg.HmiFleetMapRegistry(root=tmp_path / "maps", library_dir=tmp_path / "lib")
    with pytest.raises(ValueError):
        registry.register_shared_map(str(_source_map(tmp_path)), "bad code!", "2026-11-26", "X")
    with pytest.raises(ValueError):
        registry.register_shared_map(str(tmp_path / "src" / "kho.yaml"), "AGV001", "2026-11-26", "   ")
    assert [p for p in (tmp_path / "maps").iterdir() if p.is_dir()] == []
    with pytest.raises(FileNotFoundError):
        registry.register_shared_map(str(tmp_path / "nope.yaml"), "AGV001", "2026-11-26", "X")


# ---------------------------------------------------------------- same map, same name on every computer
def _library_map(lib: Path, name="phong_hop", seed=5) -> Path:
    lib.mkdir(parents=True, exist_ok=True)
    (lib / f"{name}.pgm").write_bytes(b"P5\n9 9\n255\n" + random.Random(seed).randbytes(80_000))
    (lib / f"{name}.yaml").write_text(
        f"image: {name}.pgm\nresolution: 0.05\norigin: [-1.0, -2.0, 0.0]\nnegate: 0\n"
        "occupied_thresh: 0.65\nfree_thresh: 0.25\n")
    return lib / f"{name}.yaml"


def _transfer(server_reg, robot_reg):
    server = map_share.MapShareServer(server_reg.root); server.scan()
    sent = []
    client = map_share.MapSyncClient(robot_reg.root, library_dir=robot_reg.library_dir,
                                     send_request=lambda mid, sha: sent.append((mid, sha)))
    client.on_catalog(server.catalog_json())
    while sent:
        mid, sha = sent.pop(0)
        server.handle_request(map_share.make_request("AGV002", mid, sha), 0.0)
        for text in server.pop_chunks(10_000, 0.0):
            client.on_chunk(text)
        server._finished_at.clear()
    return client


def test_map_from_the_library_is_named_the_same_on_server_and_robot(tmp_path):
    server = reg.HmiFleetMapRegistry(root=tmp_path / "s_fleet", library_dir=tmp_path / "s_maps")
    robot = reg.HmiFleetMapRegistry(root=tmp_path / "r_fleet", library_dir=tmp_path / "r_maps")
    original = _library_map(tmp_path / "s_maps")
    rec = server.register_shared_map(str(original), "AGV001", "2026-11-26", "Phòng họp tầng 1")
    mid = rec["map_id"]
    assert mid == "AGV001_20261126_PHONG-HOP-TANG-1" and original.is_file()             # the original is untouched
    assert (tmp_path / "s_maps" / f"{mid}.yaml").is_file()

    assert _transfer(server, robot).status()["state"] == "synced"
    assert (tmp_path / "r_maps" / f"{mid}.yaml").is_file() and (tmp_path / "r_maps" / f"{mid}.pgm").is_file()

    # what the operator sees in each library
    s_links, r_links = server.library_links(), robot.library_links()
    assert s_links[str(original.resolve())]["kind"] == "original" and s_links[str(original.resolve())]["map_id"] == mid
    assert s_links[str((tmp_path / "s_maps" / f"{mid}.yaml").resolve())]["kind"] == "fleet"
    r_info = r_links[str((tmp_path / "r_maps" / f"{mid}.yaml").resolve())]
    assert r_info["kind"] == "fleet" and r_info["description"] == "Phòng họp tầng 1" and r_info["source_name"] == "phong_hop.yaml"

    # "Use in Nav" on the robot -> the HMI registers the library file -> same Fleet map id as on the server
    assert robot.ensure_registered(str(tmp_path / "r_maps" / f"{mid}.yaml"))["map_id"] == mid
    assert server.ensure_registered(str(original))["map_id"] == mid                    # ...and from the original name


def test_a_robots_own_copy_of_the_same_map_resolves_to_the_shared_id(tmp_path):
    """Máy 2 already has its own phong_hop.yaml (registered under a local M-id): once the shared map arrives,
    the same content reports the shared id, not the old M-id."""
    server = reg.HmiFleetMapRegistry(root=tmp_path / "s_fleet", library_dir=tmp_path / "s_maps")
    robot = reg.HmiFleetMapRegistry(root=tmp_path / "r_fleet", library_dir=tmp_path / "r_maps")
    mine = _library_map(tmp_path / "r_maps")                                  # identical bytes: same seed
    local_id = robot.ensure_registered(str(mine))["map_id"]
    assert local_id.startswith("M")
    rec = server.register_shared_map(str(_library_map(tmp_path / "s_maps")), "AGV001", "2026-11-26", "Phòng họp")
    _transfer(server, robot)
    assert robot.ensure_registered(str(mine))["map_id"] == rec["map_id"] != local_id


def test_shared_flag_wins_over_a_newer_local_registration(tmp_path):
    registry = reg.HmiFleetMapRegistry(root=tmp_path / "f", library_dir=tmp_path / "m")
    yaml_path = _library_map(tmp_path / "m")
    shared = registry.register_shared_map(str(yaml_path), "AGV001", "2026-11-26", "A")
    data = registry.load()
    data["maps"]["M99999"] = {**data["maps"][shared["map_id"]], "map_id": "M99999", "shared": False,
                              "updated_at": 9e12}                       # a *newer* purely local record
    registry.save(data)
    assert registry._find_by_checksum(registry.load(), shared["checksum"])["map_id"] == shared["map_id"]


def test_find_shared_by_checksum(tmp_path):
    registry = reg.HmiFleetMapRegistry(root=tmp_path / "f", library_dir=tmp_path / "m")
    yaml_path = _library_map(tmp_path / "m")
    assert registry.find_shared_by_checksum("0" * 64) is None
    rec = registry.register_shared_map(str(yaml_path), "AGV001", "2026-11-26", "A")
    assert registry.find_shared_by_checksum(rec["checksum"])["map_id"] == rec["map_id"]


def test_backfill_exports_maps_shared_by_an_older_hmi_only_once(tmp_path):
    registry = reg.HmiFleetMapRegistry(root=tmp_path / "f", library_dir=tmp_path / "m")
    rec = registry.register_shared_map(str(_library_map(tmp_path / "m")), "AGV001", "2026-11-26", "A")
    lib_file = tmp_path / "m" / f"{rec['map_id']}.yaml"
    # emulate a map shared by 4.12.0: no library copy, no library_yaml in the manifest
    lib_file.unlink(); (tmp_path / "m" / f"{rec['map_id']}.pgm").unlink()
    manifest_path = tmp_path / "f" / rec["map_id"] / "manifest.json"
    manifest = json.loads(manifest_path.read_text()); manifest.pop("library_yaml"); manifest_path.write_text(json.dumps(manifest))
    data = registry.load(); data["maps"][rec["map_id"]].pop("library_yaml"); registry.save(data)

    assert registry.backfill_library_copies() == 1 and lib_file.is_file()
    lib_file.unlink()                                               # the operator deletes it on purpose
    assert registry.backfill_library_copies() == 0 and not lib_file.exists()      # ...and it stays deleted
