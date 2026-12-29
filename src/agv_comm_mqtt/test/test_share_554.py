"""5.5.4: bấm Gửi lên ACS trên HMI -> maps/share, nhớ khi mất mạng; ACS trả maps/known, routes/status (retained)."""
import json
import os
import sys

sys.path.insert(0, os.path.dirname(__file__))

from agv_comm_mqtt.acs_routes import AcsRouteSync  # noqa: E402
from agv_comm_mqtt.map_sync_mqtt import RobotMapSync  # noqa: E402


def make_map(root, mid="AGV001_20261229_KHO-A"):
    d = root / mid; d.mkdir(parents=True)
    (d / "active.yaml").write_text("image: map.pgm\nresolution: 0.05\norigin: [0, 0, 0]\n")
    (d / "map.pgm").write_bytes(b"P5\n4 4\n255\n" + bytes(16))
    return mid


def sync(tmp_path, out, t):
    return RobotMapSync("AGV001", lambda *a: out.append(a), root=tmp_path / "m", library_dir=None, share_path=tmp_path / "s.json", clock=lambda: t[0])


def test_share_survives_no_network_and_restart(tmp_path):
    mid, out, t = make_map(tmp_path / "m"), [], [0.0]
    s = sync(tmp_path, out, t)
    assert s.share("AGV001_20261229_KHONG-CO") == "unknown_map" and s.share("../x") == "map_id"
    assert s.share(mid, "Kho A", "1") == "" and not out and s.share_view()["pending"] == [mid]
    s = sync(tmp_path, out, t)                       # HMI/xe khởi động lại
    s.on_connect()
    sent = [json.loads(p) for tp, p, _q, _r in out if tp.endswith("/maps/share")]
    assert sent[0]["map_id"] == mid and sent[0]["name"] == "Kho A"
    assert any(tp.endswith("maps/catalog") and mid in p for tp, p, _q, _r in out)
    out.clear(); t[0] = 25.0; s.tick()
    assert any(tp.endswith("/maps/share") for tp, *_ in out)          # chưa thấy trả lời: gửi lại
    known = {"schema": "acs_maps_known_v1", "maps": {mid: {"have": True, "shared": True, "floor": "Tầng 1"}}}
    assert s.handle("acs/v1/AGV001/maps/known", json.dumps(known))
    assert s.share_view()["pending"] == [] and s.share_view()["known"][mid]["floor"] == "Tầng 1"
    out.clear(); t[0] = 60.0; s.tick()
    assert not any(tp.endswith("/maps/share") for tp, *_ in out)
    s.handle("acs/v1/AGV001/maps/known", "rác"); s.handle("acs/v1/AGV001/maps/known", "")
    assert s.share_view()["known"][mid]["have"]
    s.share(mid, "", "2"); assert s.share_view()["pending"] == [mid]      # gửi lần nữa: chờ trả lời mới


def test_route_status_topic(tmp_path):
    r = AcsRouteSync("AGV001", lambda *a: None, outbox_path=tmp_path / "o.json", graph_dir=tmp_path / "g")
    assert ("acs/v1/AGV001/routes/status", 1) in r.subscriptions() and r.share_view() == {"routes": None, "outbox": []}
    r.submit(json.dumps({"map_id": "M12345", "visits": [], "route": {"id": "r", "name": "A"}}))
    assert r.share_view()["outbox"][0]["route_id"] == "r"
    r.handle("acs/v1/AGV001/routes/status", json.dumps({"schema": "acs_route_status_v1", "routes": [{"route_id": "r", "status": "published"}]}))
    assert r.share_view()["routes"][0]["status"] == "published"
    assert r.handle("acs/v1/AGV001/routes/status", "") and r.share_view()["routes"]
