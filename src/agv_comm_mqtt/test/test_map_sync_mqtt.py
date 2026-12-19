"""4.18 — đồng bộ map robot <-> ACS qua MQTT (thuần Python, không cần ROS hay broker thật).

Chạy:  cd agv_comm_mqtt && python3 -m pytest -q test/test_map_sync_mqtt.py
Cần agv_fleet trong PYTHONPATH (cùng workspace src/ là đủ: test tự thêm ../agv_fleet).
"""
import base64
import hashlib
import json
import sys
import tempfile
import unittest
from pathlib import Path

HERE = Path(__file__).resolve().parent
sys.path.insert(0, str(HERE.parent))
sys.path.insert(0, str(HERE.parent.parent / "agv_fleet"))

from agv_comm_mqtt.map_sync_mqtt import (  # noqa: E402
    FLEET_CATALOG_TOPIC, ROBOT_CATALOG_SCHEMA, UPLOAD_REFUSED_SCHEMA, RobotMapSync,
)
from agv_fleet.map_share import CATALOG_SCHEMA, CHUNK_SCHEMA  # noqa: E402


def make_pgm(w=120, h=80, seed=0) -> bytes:
    body = bytes(((x * 7 + y * 13 + seed) % 3) * 100 + 5 for y in range(h) for x in range(w))
    return f"P5\n{w} {h}\n255\n".encode() + body


def make_local_map(root: Path, map_id: str, seed=0, origin=None) -> Path:
    d = root / map_id
    d.mkdir(parents=True, exist_ok=True)
    (d / "map.pgm").write_bytes(make_pgm(seed=seed))
    (d / "active.yaml").write_text(
        "image: map.pgm\nresolution: 0.05\norigin: [-3.0, -2.0, 0.0]\nnegate: 0\n"
        "occupied_thresh: 0.65\nfree_thresh: 0.196\n", encoding="utf-8")
    man = {"map_id": map_id, "name": f"Kho {map_id}", "created_at": 1000.0 + seed}
    if origin:
        man["origin"] = origin
    (d / "manifest.json").write_text(json.dumps(man), encoding="utf-8")
    return d


class Wire:
    """Ghi lại mọi thứ robot gửi."""

    def __init__(self):
        self.sent = []

    def __call__(self, topic, payload, qos, retain):
        self.sent.append((topic, payload, qos, retain))

    def on(self, topic):
        return [json.loads(p) for t, p, _q, _r in self.sent if t == topic]

    def clear(self):
        self.sent.clear()


class Clock:
    def __init__(self):
        self.t = 0.0

    def __call__(self):
        return self.t


class MapSyncTests(unittest.TestCase):
    def setUp(self):
        self.tmp = tempfile.TemporaryDirectory()
        base = Path(self.tmp.name)
        self.root = base / "fleet_maps"
        self.lib = base / "maps"
        self.root.mkdir()
        self.wire = Wire()
        self.clock = Clock()
        self.sync = RobotMapSync("AGV001", self.wire, root=self.root, library_dir=self.lib,
                                 chunk_bytes=4096, chunks_per_tick=3, clock=self.clock)

    def tearDown(self):
        self.tmp.cleanup()

    def _catalog(self):
        return self.wire.on("acs/v1/AGV001/maps/catalog")[-1]

    # --------------------------------------------------------------- catalog
    def test_catalog_lists_local_maps_retained_with_bundle_sha(self):
        make_local_map(self.root, "M00001")
        make_local_map(self.root, "AGV001_20261219_KHO-A", seed=3)
        (self.root / "not_a_map").mkdir()
        self.sync.on_connect()
        cat = self._catalog()
        self.assertEqual(cat["schema"], ROBOT_CATALOG_SCHEMA)
        self.assertEqual(sorted(m["map_id"] for m in cat["maps"]), ["AGV001_20261219_KHO-A", "M00001"])
        retained = [r for t, _p, _q, r in self.wire.sent if t == "acs/v1/AGV001/maps/catalog"]
        self.assertTrue(all(retained))
        sha = {m["map_id"]: m["bundle_sha256"] for m in cat["maps"]}
        self.assertEqual(len(sha["M00001"]), 64)
        # cùng nội dung => cùng sha (gói xác định)
        self.sync._scanner._cache.clear()
        again = {m["map_id"]: m["bundle_sha256"] for m in self.sync._scanner.scan().values()}
        self.assertEqual(sha, again)

    def test_active_map_republishes_catalog(self):
        make_local_map(self.root, "M00001")
        self.sync.on_connect()
        self.sync.set_active_map("m00001")
        self.assertEqual(self._catalog()["active_map_id"], "M00001")
        n = len(self.wire.on("acs/v1/AGV001/maps/catalog"))
        self.sync.set_active_map("M00001")
        self.assertEqual(len(self.wire.on("acs/v1/AGV001/maps/catalog")), n, "không gửi lại khi không đổi")
        self.sync.set_active_map("bad id!")
        self.assertEqual(self.sync.active_map_id, "M00001")

    def test_nothing_published_while_disconnected(self):
        make_local_map(self.root, "M00001")
        self.sync.tick()
        self.sync.set_active_map("M00001")
        self.assertEqual(self.wire.sent, [])

    # --------------------------------------------------------------- tải lên
    def test_upload_on_request_reassembles_to_same_sha(self):
        make_local_map(self.root, "M00001")
        self.sync.on_connect()
        entry = self._catalog()["maps"][0]
        self.wire.clear()
        self.sync.handle("acs/v1/AGV001/maps/request",
                         json.dumps({"request_id": "UP-1", "map_id": "M00001", "sha256": entry["bundle_sha256"]}))
        for _ in range(50):
            self.sync.tick()
        chunks = self.wire.on("acs/v1/AGV001/maps/up")
        self.assertEqual(len(chunks), entry["chunks"])
        self.assertTrue(all(c["schema"] == CHUNK_SCHEMA and c["request_id"] == "UP-1" for c in chunks))
        self.assertIn("meta", chunks[0])
        data = b"".join(base64.b64decode(c["data"]) for c in sorted(chunks, key=lambda c: c["index"]))
        self.assertEqual(hashlib.sha256(data).hexdigest(), entry["bundle_sha256"])

    def test_upload_rate_limited_per_tick(self):
        make_local_map(self.root, "M00001")
        self.sync.on_connect()
        self.wire.clear()
        self.sync.handle("acs/v1/AGV001/maps/request", json.dumps({"request_id": "UP-1", "map_id": "M00001"}))
        self.sync.tick()
        self.assertLessEqual(len(self.wire.on("acs/v1/AGV001/maps/up")), 3)

    def test_upload_refusals(self):
        make_local_map(self.root, "M00001")
        self.sync.on_connect()
        self.wire.clear()
        self.sync.handle("acs/v1/AGV001/maps/request", json.dumps({"request_id": "A", "map_id": "M00009"}))
        self.sync.handle("acs/v1/AGV001/maps/request",
                         json.dumps({"request_id": "B", "map_id": "M00001", "sha256": "0" * 64}))
        self.sync.handle("acs/v1/AGV001/maps/request", "not json")
        refused = self.wire.on("acs/v1/AGV001/maps/up")
        self.assertEqual([(r["request_id"], r["reason"]) for r in refused],
                         [("A", "unknown_map"), ("B", "sha_mismatch")])
        self.assertTrue(all(r["schema"] == UPLOAD_REFUSED_SCHEMA for r in refused))

    def test_upload_disabled(self):
        sync = RobotMapSync("AGV001", self.wire, root=self.root, library_dir=None, upload_enabled=False,
                            clock=self.clock)
        make_local_map(self.root, "M00001")
        sync.on_connect()
        self.wire.clear()
        sync.handle("acs/v1/AGV001/maps/request", json.dumps({"request_id": "A", "map_id": "M00001"}))
        self.assertEqual(self.wire.on("acs/v1/AGV001/maps/up")[0]["reason"], "upload_disabled")

    def test_disconnect_drops_upload(self):
        make_local_map(self.root, "M00001")
        self.sync.on_connect()
        self.sync.handle("acs/v1/AGV001/maps/request", json.dumps({"request_id": "A", "map_id": "M00001"}))
        self.sync.on_disconnect()
        self.wire.clear()
        self.sync.tick()
        self.assertEqual(self.wire.sent, [])

    # --------------------------------------------------------------- tải xuống
    def _source_bundle(self, map_id, seed):
        """Gói của một map 'robot khác' (dựng bằng robot sync thứ hai)."""
        other = Path(self.tmp.name) / f"other_{seed}"
        make_local_map(other, map_id, seed=seed)
        src = RobotMapSync("AGV002", Wire(), root=other, library_dir=None, chunk_bytes=4096)
        src.on_connect = lambda: None
        e = src._scanner.scan()[map_id]
        return e, src._scanner.bundle(map_id)

    def _catalog_msg(self, entries):
        return json.dumps({"schema": CATALOG_SCHEMA, "latest": entries[0]["map_id"] if entries else "",
                           "maps": entries})

    def _serve_fetches(self, bundles):
        """ACS giả: trả mảnh cho mọi maps/fetch robot gửi."""
        for req in self.wire.on("acs/v1/AGV001/maps/fetch"):
            data = bundles[req["map_id"]]
            total = -(-len(data) // 4096)
            for i in range(total):
                self.sync.handle("acs/v1/AGV001/maps/down", json.dumps({
                    "schema": CHUNK_SCHEMA, "map_id": req["map_id"], "sha256": req["sha256"], "index": i,
                    "total": total, "data": base64.b64encode(data[i * 4096:(i + 1) * 4096]).decode()}))

    def test_download_installs_into_shared_store_and_library_never_activates(self):
        e, data = self._source_bundle("AGV002_20261219_KHO-B", 5)
        self.sync.on_connect()
        cat = dict(e, description="Kho B", targets=["*"], floor={"floor_id": "F2", "level": 2, "name": "Tầng 2"})
        self.sync.handle(FLEET_CATALOG_TOPIC, self._catalog_msg([cat]))
        self._serve_fetches({e["map_id"]: data})
        folder = self.root / e["map_id"]
        self.assertTrue((folder / "active.yaml").is_file())
        man = json.loads((folder / "manifest.json").read_text())
        self.assertEqual(man["origin"], "fleet")
        self.assertEqual(man["bundle_sha256"], e["bundle_sha256"])
        self.assertTrue((self.lib / f"{e['map_id']}.yaml").is_file())
        self.assertEqual(self.sync.active_map_id, "", "không tự kích hoạt map")
        self.assertEqual(self.sync.floor_of(e["map_id"])["floor_id"], "F2")
        # catalog robot báo map mới
        ids = [m["map_id"] for m in self._catalog()["maps"]]
        self.assertIn(e["map_id"], ids)
        st = self.wire.on("acs/v1/AGV001/maps/status")[-1]
        self.sync.tick()
        st = self.wire.on("acs/v1/AGV001/maps/status")[-1]
        self.assertEqual(st["download"]["state"], "synced")

    def test_targets_filter(self):
        e, _data = self._source_bundle("AGV002_20261219_KHO-B", 5)
        self.sync.on_connect()
        self.wire.clear()
        self.sync.handle(FLEET_CATALOG_TOPIC, self._catalog_msg([dict(e, targets=["AGV003"])]))
        self.assertEqual(self.wire.on("acs/v1/AGV001/maps/fetch"), [])
        self.sync.handle(FLEET_CATALOG_TOPIC, self._catalog_msg([dict(e, targets=["AGV001"])]))
        self.assertEqual(len(self.wire.on("acs/v1/AGV001/maps/fetch")), 1)

    def test_local_map_never_overwritten_conflict_reported(self):
        make_local_map(self.root, "M00001", seed=0)
        before = (self.root / "M00001" / "map.pgm").read_bytes()
        e, data = self._source_bundle("M00001", 10)            # cùng mã, map KHÁC (máy khác)
        self.sync.on_connect()
        self.wire.clear()
        self.sync.handle(FLEET_CATALOG_TOPIC, self._catalog_msg([dict(e, targets=["*"])]))
        self.assertEqual(self.wire.on("acs/v1/AGV001/maps/fetch"), [], "không xin map trùng mã map cục bộ")
        self.assertEqual((self.root / "M00001" / "map.pgm").read_bytes(), before)
        st = self.wire.on("acs/v1/AGV001/maps/status")[-1]
        self.assertEqual(st["conflicts"], [{"map_id": "M00001", "reason": "local_map_differs"}])

    def test_same_local_map_from_acs_is_ignored_without_conflict(self):
        make_local_map(self.root, "M00001", seed=0)
        self.sync.on_connect()
        e = self._catalog()["maps"][0]
        self.wire.clear()
        self.sync.handle(FLEET_CATALOG_TOPIC, self._catalog_msg([dict(e, description="x", targets=["*"])]))
        self.assertEqual(self.wire.on("acs/v1/AGV001/maps/fetch"), [])
        self.assertEqual(self.sync.conflicts, {})

    def test_corrupt_download_is_not_installed(self):
        e, data = self._source_bundle("AGV002_20261219_KHO-B", 5)
        self.sync.on_connect()
        self.sync.handle(FLEET_CATALOG_TOPIC, self._catalog_msg([dict(e, targets=["*"])]))
        bad = bytearray(data)
        bad[len(bad) // 2] ^= 0xFF
        self._serve_fetches({e["map_id"]: bytes(bad)})
        self.assertFalse((self.root / e["map_id"]).exists())

    def test_chunks_for_unrequested_map_ignored(self):
        e, data = self._source_bundle("AGV002_20261219_KHO-B", 5)
        self.sync.on_connect()
        self.sync.handle("acs/v1/AGV001/maps/down", json.dumps({
            "schema": CHUNK_SCHEMA, "map_id": e["map_id"], "sha256": e["bundle_sha256"], "index": 0,
            "total": 1, "data": base64.b64encode(data).decode()}))
        self.assertFalse((self.root / e["map_id"]).exists())

    def test_invalid_fleet_catalog_ignored(self):
        self.sync.on_connect()
        self.wire.clear()
        for bad in ("x", json.dumps({"schema": "other"}), json.dumps({"schema": CATALOG_SCHEMA, "maps": "x"})):
            self.sync.handle(FLEET_CATALOG_TOPIC, bad)
        self.assertEqual(self.wire.on("acs/v1/AGV001/maps/fetch"), [])

    def test_unrelated_topic_not_handled(self):
        self.assertFalse(self.sync.handle("acs/v1/AGV001/order", "{}"))
        self.assertTrue(self.sync.handle("acs/v1/AGV001/maps/request", "{}"))


if __name__ == "__main__":
    unittest.main()
