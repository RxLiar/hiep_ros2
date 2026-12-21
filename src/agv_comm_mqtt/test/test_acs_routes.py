"""4.19 — hộp thư đề xuất route + cache đồ thị ACS (thuần Python)."""
import json
import sys
import tempfile
import unittest
from pathlib import Path

HERE = Path(__file__).resolve().parent
sys.path.insert(0, str(HERE.parent))

from agv_comm_mqtt.acs_routes import INDEX_TOPIC, MAP_TOPIC_PREFIX, AcsRouteSync  # noqa: E402

MAP_A = "AGV001_20261219_KHO-A"


class Wire:
    def __init__(self):
        self.sent = []

    def __call__(self, t, p, q, r):
        self.sent.append((t, p, q, r))

    def on(self, t):
        return [json.loads(p) for tt, p, *_ in self.sent if tt == t]


class Clock:
    t = 0.0

    def __call__(self):
        return self.t


def proposal(**kw):
    d = {"map_id": MAP_A, "route": {"id": "r1", "name": "Tuyến 1"},
         "visits": [{"x": 0, "y": 0, "type": "home", "node": "n1"}, {"x": 5, "y": 0, "type": "work", "node": "n2"}]}
    d.update(kw)
    return json.dumps(d)


class AcsRoutesTests(unittest.TestCase):
    def setUp(self):
        self.tmp = tempfile.TemporaryDirectory()
        base = Path(self.tmp.name)
        self.wire, self.clock = Wire(), Clock()
        self.acks, self.graphs = [], []
        self.kw = dict(outbox_path=base / "outbox.json", graph_dir=base / "graph", clock=self.clock,
                       on_ack=self.acks.append, on_graph=self.graphs.append)
        self.s = AcsRouteSync("TBD_AMR_01_RSA", self.wire, **self.kw)

    def tearDown(self):
        self.tmp.cleanup()

    def test_submit_offline_queues_then_sends_on_connect(self):
        r = self.s.submit(proposal())
        self.assertTrue(r["ok"] and r["queued"])
        self.assertEqual(self.wire.sent, [])
        self.s.on_connect()
        sent = self.wire.on("acs/v1/TBD_AMR_01_RSA/routes/proposal")
        self.assertEqual(len(sent), 1)
        p = sent[0]
        self.assertEqual((p["schema"], p["robot_id"], p["map_id"], p["base_graph_version"]),
                         ("acs_route_proposal_v1", "TBD_AMR_01_RSA", MAP_A, 0))

    def test_outbox_survives_restart_and_resends_until_final_ack(self):
        self.s.on_connect()
        pid = self.s.submit(proposal())["proposal_id"]
        s2 = AcsRouteSync("TBD_AMR_01_RSA", self.wire, **self.kw)       # khởi động lại cầu
        self.assertEqual([p["proposal_id"] for p in s2.outbox], [pid])
        s2.on_connect()
        self.clock.t += 31
        s2.tick()
        self.assertEqual(len(self.wire.on("acs/v1/TBD_AMR_01_RSA/routes/proposal")), 3)
        s2.handle("acs/v1/TBD_AMR_01_RSA/routes/ack", json.dumps(
            {"schema": "acs_route_ack_v1", "proposal_id": pid, "status": "needs_review", "conflicts": []}))
        self.assertEqual(s2.outbox, [])
        self.clock.t += 31
        s2.tick()
        self.assertEqual(len(self.wire.on("acs/v1/TBD_AMR_01_RSA/routes/proposal")), 3, "không gửi lại sau ack")
        self.assertEqual(self.acks[-1]["status"], "needs_review")
        self.assertEqual(AcsRouteSync("TBD_AMR_01_RSA", self.wire, **self.kw).outbox, [])

    def test_invalid_proposals_rejected_locally(self):
        for bad in ("x", json.dumps([1]), proposal(map_id="../x"), proposal(visits="abc"), "{" + " " * 300000 + "}"):
            self.assertFalse(self.s.submit(bad)["ok"])
        self.assertEqual(self.s.outbox, [])

    def test_graph_cache_index_and_maps(self):
        self.s.on_connect()
        mp = {"schema": "acs_graph_map_v1", "version": 3, "map_id": MAP_A, "sha256": "s1",
              "nodes": [{"id": "N00001", "x": 0, "y": 0, "type": "HOME"}], "edges": []}
        self.s.handle(MAP_TOPIC_PREFIX + MAP_A, json.dumps(mp))
        self.s.handle(INDEX_TOPIC, json.dumps({"schema": "acs_graph_index_v1", "version": 3, "sha256": "x",
                                               "maps": {MAP_A: {"sha256": "s1", "nodes": 1, "edges": 0}}}))
        self.assertEqual(self.s.graph_version, 3)
        summ = self.graphs[-1]
        self.assertEqual(summ["maps"][MAP_A], {"nodes": 1, "edges": 0, "sha256": "s1", "cached": True})
        cached = json.loads((Path(self.kw["graph_dir"]) / "maps" / f"{MAP_A}.json").read_text())
        self.assertEqual(cached["nodes"][0]["id"], "N00001")
        # khởi động lại: vẫn còn phiên bản (dùng được khi mất ACS)
        self.assertEqual(AcsRouteSync("TBD_AMR_01_RSA", self.wire, **self.kw).graph_version, 3)
        self.s.handle(MAP_TOPIC_PREFIX + MAP_A, "")
        self.assertFalse((Path(self.kw["graph_dir"]) / "maps" / f"{MAP_A}.json").exists())

    def test_bad_graph_messages_ignored(self):
        self.s.handle(INDEX_TOPIC, "nope")
        self.s.handle(INDEX_TOPIC, json.dumps({"schema": "other"}))
        self.s.handle(MAP_TOPIC_PREFIX + "..%2Fevil", json.dumps({"schema": "acs_graph_map_v1"}))
        self.s.handle(MAP_TOPIC_PREFIX + MAP_A, json.dumps({"schema": "acs_graph_map_v1", "map_id": "M00009",
                                                           "nodes": [], "edges": []}))
        self.assertEqual(self.s.graph_version, 0)
        self.assertFalse((Path(self.kw["graph_dir"]) / "maps").exists())
        self.assertFalse(self.s.handle("acs/v1/TBD_AMR_01_RSA/order", "{}"))


if __name__ == "__main__":
    unittest.main()
