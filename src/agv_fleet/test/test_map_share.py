"""Unit tests for agv_fleet.map_share (pure Python, no ROS needed).   Run:  python3 -m pytest agv_fleet/test"""
import hashlib
import io
import json
import random
import sys
import zipfile
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))

import pytest

from agv_fleet import map_share as ms


def _make_map(root: Path, map_id: str, size: int = 200_000) -> Path:
    """A canonical map folder like HmiFleetMapRegistry writes (active.yaml + map.pgm + manifest.json)."""
    folder = root / map_id
    folder.mkdir(parents=True)
    # incompressible (seeded) pixels, so the zip really is several chunks long
    pgm = b"P5\n%d %d\n255\n" % (size, 1) + random.Random(7).randbytes(size)
    (folder / "map.pgm").write_bytes(pgm)
    (folder / "active.yaml").write_text("image: map.pgm\nresolution: 0.05\norigin: [0, 0, 0]\n")
    (folder / "manifest.json").write_text(json.dumps({"map_id": map_id, "checksum": "c" * 64, "name": "x"}))
    return folder


def _share(root: Path, map_id="AGV001_20261126_KHO-A", **kw):
    _make_map(root, map_id, **kw)
    return ms.finalize_share(root / map_id, map_id=map_id, agv_code="agv001", map_date="2026-11-26",
                             description="Kho A", source_name="phong_hop.yaml", now=1000.0)


# ---------------------------------------------------------------- ids
def test_slugify_vietnamese_and_symbols():
    assert ms.slugify("Kho A - tầng 1") == "KHO-A-TANG-1"
    assert ms.slugify("Đường băng tải số 2!!") == "DUONG-BANG-TAI-SO-2"
    assert ms.slugify("한국어") == ""
    assert len(ms.slugify("x" * 100)) == ms.MAX_SLUG_LEN


def test_make_map_id_rule_and_uniqueness():
    mid = ms.make_map_id("agv001", "2026-11-26", "Kho A tầng 1")
    assert mid == "AGV001_20261126_KHO-A-TANG-1"
    assert ms.make_map_id("AGV001", "20261126", "Kho A tầng 1", [mid]) == mid + "-2"
    assert ms.make_map_id("AGV001", "2026-11-26", "한국어") == "AGV001_20261126_MAP"
    long_id = ms.make_map_id("A" * 32, "2026-11-26", "x" * 100, ["A" * 32 + "_20261126_" + "X" * 40])
    assert ms.MAP_ID_RE.fullmatch(long_id) and long_id.endswith("-2")


@pytest.mark.parametrize("code", ["", "1AGV", "AG", "AGV 001!"])
def test_make_map_id_rejects_bad_agv_code(code):
    with pytest.raises(ValueError):
        ms.make_map_id(code, "2026-11-26", "x")


def test_make_map_id_rejects_bad_date():
    with pytest.raises(ValueError):
        ms.make_map_id("AGV001", "26-11-2026 x", "x")


# ---------------------------------------------------------------- bundle / server
def test_bundle_is_deterministic(tmp_path):
    m1 = _share(tmp_path / "a")
    m2 = _share(tmp_path / "b")
    assert m1["bundle_sha256"] == m2["bundle_sha256"]


def test_server_scan_catalog_and_change_detection(tmp_path):
    srv = ms.MapShareServer(tmp_path)
    assert srv.scan() is True and srv.entries == {}          # first scan always reports a (empty) catalog
    assert srv.scan() is False
    _share(tmp_path)
    assert srv.scan() is True
    assert srv.latest == "AGV001_20261126_KHO-A"
    cat = json.loads(srv.catalog_json())
    assert cat["schema"] == ms.CATALOG_SCHEMA and cat["maps"][0]["chunks"] >= 2
    assert srv.scan() is False


def test_server_ignores_tampered_bundle_and_foreign_origin(tmp_path):
    _share(tmp_path)
    (tmp_path / "AGV001_20261126_KHO-A" / ms.BUNDLE_NAME).write_bytes(b"corrupted")
    _share(tmp_path, "AGV002_20261126_X")
    mf = tmp_path / "AGV002_20261126_X" / "manifest.json"
    data = json.loads(mf.read_text()); data["origin"] = "fleet"; mf.write_text(json.dumps(data))
    srv = ms.MapShareServer(tmp_path, log=lambda m: None)
    srv.scan()
    assert srv.entries == {}


def test_request_validation_and_cooldown(tmp_path):
    entry = _share(tmp_path)
    srv = ms.MapShareServer(tmp_path); srv.scan()
    req = lambda mid, sha: json.dumps({"map_id": mid, "sha256": sha})
    assert srv.handle_request("not json", 0) == "invalid"
    assert srv.handle_request(req("AGV009_20260101_NOPE", ""), 0) == "unknown"
    assert srv.handle_request(req(entry["map_id"], "0" * 64), 0) == "unknown"      # wrong sha
    assert srv.handle_request(req(entry["map_id"], entry["bundle_sha256"]), 0) == "queued"
    assert srv.handle_request(req(entry["map_id"], entry["bundle_sha256"]), 0.1) == "busy"
    while srv.sending:
        srv.pop_chunks(10, now=5.0)
    assert srv.handle_request(req(entry["map_id"], ""), 5.5) == "cooldown"
    assert srv.handle_request(req(entry["map_id"], ""), 7.0) == "queued"


# ---------------------------------------------------------------- full transfer (server -> client)
class Link:
    """In-memory stand-in for the bridge: server <-> one client, optional chunk loss."""

    def __init__(self, server, client_root, drop=lambda n, idx: False):
        self.server, self.now, self.drop, self.dropped = server, [0.0], drop, 0
        self.requests, self.events, self.logs = [], [], []
        self.client = ms.MapSyncClient(
            client_root, send_request=self._on_request, log=self.logs.append,
            on_event=lambda t, m, i: self.events.append((t, i)), clock=lambda: self.now[0],
            progress_timeout=5.0, error_backoff=30.0)
        self.sent = 0

    def _on_request(self, map_id, sha):
        self.requests.append(map_id)
        self.server.handle_request(ms.make_request("AGV002", map_id, sha), self.now[0])

    def step(self, dt=0.1, per_tick=4):
        self.now[0] += dt
        for text in self.server.pop_chunks(per_tick, self.now[0]):
            self.sent += 1
            idx = json.loads(text)["index"]
            if self.drop(self.sent, idx):
                self.dropped += 1
                continue
            self.client.on_chunk(text)
        self.client.tick()

    def run(self, seconds):
        for _ in range(int(seconds / 0.1)):
            self.step()


def test_transfer_installs_identical_map_and_registry(tmp_path):
    srv_root, cli_root = tmp_path / "server", tmp_path / "robot"
    entry = _share(srv_root); srv = ms.MapShareServer(srv_root); srv.scan()
    link = Link(srv, cli_root)
    assert link.client.status()["state"] == ""                          # nothing known before the first catalog
    link.client.on_catalog(srv.catalog_json())
    assert link.client.status()["state"] == "downloading"
    link.run(5)
    st = link.client.status()
    assert st["state"] == "synced" and st["installed"] == [entry["map_id"]] and st["latest"] == entry["map_id"]
    folder = cli_root / entry["map_id"]
    assert (folder / "map.pgm").read_bytes() == (srv_root / entry["map_id"] / "map.pgm").read_bytes()
    assert (folder / "active.yaml").read_text() == (srv_root / entry["map_id"] / "active.yaml").read_text()
    manifest = json.loads((folder / "manifest.json").read_text())
    assert manifest["origin"] == "fleet" and manifest["checksum"] == "c" * 64
    registry = json.loads((cli_root / "registry.json").read_text())
    assert registry["schema"] == ms.REGISTRY_SCHEMA and entry["map_id"] in registry["maps"]
    assert ("map_received", entry["map_id"]) in link.events
    assert not [p for p in cli_root.iterdir() if p.name.startswith(".")]  # no leftovers


def test_lost_chunks_are_recovered_by_retry(tmp_path):
    srv_root, cli_root = tmp_path / "server", tmp_path / "robot"
    _share(srv_root); srv = ms.MapShareServer(srv_root, request_cooldown=0.5); srv.scan()
    link = Link(srv, cli_root, drop=lambda n, idx: idx == 1 and link.dropped < 2)   # chunk 1 lost twice
    link.client.on_catalog(srv.catalog_json())
    link.run(40)
    assert link.client.status()["state"] == "synced"
    assert len(link.requests) >= 2 and link.dropped == 2


def test_gives_up_then_retries_after_backoff(tmp_path):
    srv_root, cli_root = tmp_path / "server", tmp_path / "robot"
    entry = _share(srv_root); srv = ms.MapShareServer(srv_root); srv.scan()
    link = Link(srv, cli_root, drop=lambda n, idx: True)                  # nothing ever arrives
    link.client.on_catalog(srv.catalog_json())
    link.run(60)                                                           # 5 retries x 5 s = 25 s -> error
    assert link.client.status()["state"] == "error"
    assert ("map_sync_failed", entry["map_id"]) in link.events
    link.drop = lambda n, idx: False                                       # network is back
    link.run(60)                                                           # backoff (30 s) expires -> retry -> ok
    assert link.client.status()["state"] == "synced"


def test_late_joiner_and_second_map_ordering(tmp_path):
    srv_root, cli_root = tmp_path / "server", tmp_path / "robot"
    _share(srv_root, "AGV001_20261101_OLD")
    ms.finalize_share(_make_map(srv_root, "AGV001_20261126_NEW") .parent / "AGV001_20261126_NEW",
                           map_id="AGV001_20261126_NEW", agv_code="AGV001", map_date="2026-11-26",
                           description="New", now=2000.0)
    # first map shared at now=1000 by _share(); make the folder name match its manifest
    srv = ms.MapShareServer(srv_root); srv.scan()
    assert srv.latest == "AGV001_20261126_NEW"
    link = Link(srv, cli_root)
    link.client.on_catalog(srv.catalog_json())
    assert link.requests == ["AGV001_20261126_NEW"]                        # latest first
    link.run(10)
    assert link.client.status()["installed"][0] == "AGV001_20261126_NEW"
    assert link.client.status()["state"] == "synced" and len(link.client.installed_ids()) == 2


def test_already_installed_map_is_not_downloaded_again(tmp_path):
    root = tmp_path / "same"                                               # server machine that is also a robot
    _share(root); srv = ms.MapShareServer(root); srv.scan()
    link = Link(srv, root)
    link.client.on_catalog(srv.catalog_json())
    assert link.requests == [] and link.client.status()["state"] == "synced"


# ---------------------------------------------------------------- install safety
def _entry_for(data: bytes, map_id="AGV001_20261126_BAD"):
    return {"map_id": map_id, "bundle_sha256": hashlib.sha256(data).hexdigest(), "bundle_size": len(data),
            "chunks": 1, "description": "d", "agv_code": "AGV001", "map_date": "2026-11-26", "shared_at": 1.0}


def _zip(files: dict) -> bytes:
    buf = io.BytesIO()
    with zipfile.ZipFile(buf, "w") as z:
        for name, payload in files.items():
            z.writestr(name, payload)
    return buf.getvalue()


@pytest.mark.parametrize("files", [
    {"../evil.yaml": b"x", "active.yaml": b"x", "map.pgm": b"x"},        # path traversal
    {"active.yaml": b"x", "map.pgm": b"x", "run.sh": b"x"},              # unexpected file
    {"active.yaml": b"x"},                                                # no image
    {"active.yaml": b"x", "map.pgm": b"x", "map.png": b"x"},            # two images
    {"active.yaml": b"x", "sub/map.pgm": b"x"},                          # nested path
])
def test_install_rejects_unsafe_bundles(tmp_path, files):
    data = _zip(files)
    with pytest.raises(ValueError):
        ms.install_bundle(tmp_path, _entry_for(data), data)
    assert not list(tmp_path.iterdir())


def test_install_rejects_wrong_sha_and_garbage(tmp_path):
    data = _zip({"active.yaml": b"x", "map.pgm": b"x"})
    entry = _entry_for(data); entry["bundle_sha256"] = "0" * 64
    with pytest.raises(ValueError):
        ms.install_bundle(tmp_path, entry, data)
    junk = b"not a zip"
    with pytest.raises(ValueError):
        ms.install_bundle(tmp_path, _entry_for(junk), junk)


def test_install_replaces_existing_folder_atomically(tmp_path):
    data = _zip({"active.yaml": b"new", "map.pgm": b"new"})
    entry = _entry_for(data)
    old = tmp_path / entry["map_id"]; old.mkdir(); (old / "stale.txt").write_text("old")
    ms.install_bundle(tmp_path, entry, data)
    assert (old / "active.yaml").read_bytes() == b"new" and not (old / "stale.txt").exists()


def test_client_ignores_garbage_messages(tmp_path):
    link = Link(ms.MapShareServer(tmp_path / "s"), tmp_path / "c")
    for bad in ("", "[]", "{}", '{"schema":"nope"}', '{"schema":"%s","maps":[{"map_id":"x"}]}' % ms.CATALOG_SCHEMA):
        link.client.on_catalog(bad)
    link.client.on_chunk("garbage")
    assert link.client.status()["state"] in ("", "synced")


# ---------------------------------------------------------------- map library (~/maps) export
def _receive(tmp_path, library, **client_kw):
    srv_root, cli_root = tmp_path / "server", tmp_path / "robot"
    entry = _share(srv_root)
    srv = ms.MapShareServer(srv_root); srv.scan()
    link = Link(srv, cli_root)
    link.client.library_dir = Path(library) if library else None
    link.client.on_catalog(srv.catalog_json())
    link.run(8)
    return entry, srv, link, cli_root


def test_received_map_is_exported_to_the_library_under_its_fleet_id(tmp_path):
    lib = tmp_path / "maps"
    entry, srv, link, cli_root = _receive(tmp_path, lib)
    mid = entry["map_id"]
    assert (lib / f"{mid}.yaml").read_text().splitlines()[0] == f"image: {mid}.pgm"
    assert (lib / f"{mid}.pgm").read_bytes() == (cli_root / mid / "map.pgm").read_bytes()
    manifest = json.loads((cli_root / mid / "manifest.json").read_text())
    assert manifest["library_yaml"] == str(lib / f"{mid}.yaml")
    assert json.loads((cli_root / "registry.json").read_text())["maps"][mid]["library_yaml"] == manifest["library_yaml"]


def test_catalog_carries_the_original_file_name(tmp_path):
    entry, srv, link, cli_root = _receive(tmp_path, None)
    assert json.loads(srv.catalog_json())["maps"][0]["source_name"] == "phong_hop.yaml"
    assert json.loads((cli_root / entry["map_id"] / "manifest.json").read_text())["source_name"] == "phong_hop.yaml"


def test_library_copy_is_restored_when_deleted_but_never_overwritten(tmp_path):
    lib = tmp_path / "maps"
    entry, srv, link, cli_root = _receive(tmp_path, lib)
    mid = entry["map_id"]
    (lib / f"{mid}.yaml").unlink(); (lib / f"{mid}.pgm").unlink()
    link.client.on_catalog(srv.catalog_json())                       # e.g. the agent restarted
    assert (lib / f"{mid}.yaml").is_file() and (lib / f"{mid}.pgm").is_file()
    (lib / f"{mid}.yaml").write_text("image: edited.pgm\n")           # operator edited it
    link.client.on_catalog(srv.catalog_json())
    assert (lib / f"{mid}.yaml").read_text() == "image: edited.pgm\n"


def test_export_without_library_dir_touches_nothing(tmp_path):
    entry, srv, link, cli_root = _receive(tmp_path, None)
    assert not (tmp_path / "maps").exists()
    assert "library_yaml" not in json.loads((cli_root / entry["map_id"] / "manifest.json").read_text())


def test_export_handles_png_and_refuses_a_yaml_without_image_line(tmp_path):
    folder = tmp_path / "root" / "AGV001_20261126_P"
    folder.mkdir(parents=True)
    (folder / "map.png").write_bytes(b"\x89PNG fake")
    (folder / "active.yaml").write_text("resolution: 0.05\nimage: map.png\n")
    out = ms.export_to_library(folder, tmp_path / "lib", "AGV001_20261126_P")
    assert out.read_text() == "resolution: 0.05\nimage: AGV001_20261126_P.png\n"
    (folder / "active.yaml").write_text("resolution: 0.05\n")
    with pytest.raises(ValueError):
        ms.export_to_library(folder, tmp_path / "lib2", "AGV001_20261126_P")
    assert not (tmp_path / "lib2" / "AGV001_20261126_P.yaml").exists()
