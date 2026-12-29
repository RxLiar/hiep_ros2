"""5.5.4 — nút Gửi lên ACS: đăng ký bản đồ, gửi lộ trình, giữ lại khi cầu MQTT chưa mở, hiện tình trạng duyệt; báo bản đồ Nav2 đang chạy."""
import json, os, sys, time
os.environ.setdefault("QT_QPA_PLATFORM", "offscreen")
HERE = os.path.dirname(os.path.abspath(__file__)); sys.path[:0] = [os.path.join(HERE, ".."), HERE]
import pytest
from agv_hmi.core import acs_share as SH
from agv_hmi.ui import acs_share as UI, route_manager as RM
from test_battery_430 import qapp  # noqa: F401


@pytest.fixture
def win(qapp, tmp_path, monkeypatch):  # noqa: F811
    from agv_hmi.fleet.map_registry import HmiFleetMapRegistry
    from agv_hmi.ui.main_window import MainWindow
    monkeypatch.setattr(SH, "SENT_FILE", str(tmp_path / "sent.json")); monkeypatch.setattr(UI, "WAIT_FILE", str(tmp_path / "wait.json")); monkeypatch.setattr(RM, "ROUTES_FILE", str(tmp_path / "routes.json"), raising=False)
    monkeypatch.setattr(SH.ST, "load", lambda: [])
    store = []; monkeypatch.setattr(RM, "load_all", lambda: json.loads(json.dumps(store))); monkeypatch.setattr(RM, "save_all", lambda r: store.__setitem__(slice(None), r))
    (tmp_path / "kho.pgm").write_bytes(b"P5\n4 4\n255\n" + bytes(16)); (tmp_path / "kho.yaml").write_text("image: kho.pgm\nresolution: 0.05\norigin: [0, 0, 0]\nnegate: 0\noccupied_thresh: 0.65\nfree_thresh: 0.25\n")
    w = MainWindow(role="engineer"); w._fleet_map_registry = HmiFleetMapRegistry(tmp_path / "maps", library_dir=tmp_path / "lib")
    w.maps, w.props, w.path = [], [], str(tmp_path / "kho.yaml")
    w.acs_share.map_out.connect(lambda t: w.maps.append(json.loads(t))); w.acs_share.route_out.connect(lambda t: w.props.append(json.loads(t)))
    yield w
    if w.acs_share.dialog is not None: w.acs_share.dialog.close()
    w.close()


WPS = [{"label": "0", "x": 1.0, "y": 1.0, "type": "home", "name": "Home", "node": "n1", "tasks": []}, {"label": "1", "x": 5.0, "y": 1.0, "type": "work", "name": "Trạm A", "node": "n2", "tasks": []}]


def status(mid, routes=(), floor=None, **k):
    return json.dumps({"connected": True, "error": "", "outbox": [], "routes": list(routes), "maps": {"active": mid, "local": [mid], "pending": [], "upload": None, "conflicts": {}, "known": {mid: {"have": True, "shared": True, "floor": floor}}}, **k})


def test_save_and_share_waits_for_bridge_then_sends_once(win):
    w, sh = win, win.acs_share
    w._nav.share_saved.emit("Chuyển hàng", w.path, [dict(p) for p in WPS], "")
    r = RM.load_all()[0]; assert r["name"] == "Chuyển hàng" and sh.dialog is not None and not w.maps and not w.props
    assert len(sh.held) == 2 and sh.route_tag(r) == ("Chờ gửi", "info") and sh.dialog.route.tag.text() == "Chờ gửi"
    assert json.load(open(UI.WAIT_FILE))[0][0] == "map"                        # tắt HMI giữa chừng vẫn còn
    sh.on_status(status(r["map_id"])); w._acs_seen = time.monotonic(); sh._tick(); sh._tick(); sh._tick()
    assert [m["map_id"] for m in w.maps] == [r["map_id"]] and w.maps[0]["name"] == "kho" and len(w.props) == 1 and not sh.held
    p = w.props[0]; assert p["route"] == {"id": r["id"], "name": "Chuyển hàng"} and [v["name"] for v in p["visits"]] == ["Home", "Trạm A"]
    row = {"route_id": r["id"], "route_name": r["name"], "map_id": r["map_id"], "issues": []}
    sh.on_status(status(r["map_id"], [{**row, "status": "merged"}])); assert sh.route_tag(r)[0] == "Chờ ACS duyệt" and sh.dialog.route.tag.text() == "Chờ ACS duyệt"
    sh.on_status(status(r["map_id"], [{**row, "status": "published"}], "Tầng 1")); assert sh.route_tag(r) == ("ACS đang dùng", "ok") and "Tầng 1" in sh.dialog.map.d_lbl.text()
    r["waypoints"][1]["x"] = 6.0; assert sh.route_tag(r)[0] == "Đã sửa, chưa gửi lại"
    sh.on_status(status(r["map_id"], [{**row, "status": "rejected", "issues": ["trùng mã"]}])); r["waypoints"][1]["x"] = 5.0
    assert SH.route_state(sh.view(), r) == ("ACS không nhận", "stop", "trùng mã")
    w._acs_seen = 0.001; assert SH.link(sh.view(), True)[1] == "warn"          # cầu đã tắt: không còn báo Đã kết nối
    w._routes.refresh(); assert w._routes._cards()[0].share is not None and w._routes._cards()[0].acs_tag.text()
    w._retranslate_all()


def test_old_acs_and_operator(win):
    assert SH.map_state({"connected": True, "maps": {"known": None}}, "M12345")[1] == "warn"
    assert SH.map_state({"connected": True, "maps": {"known": {}}}, "")[1] == "off"
    assert SH.map_state({"connected": True, "maps": None}, "M12345")[1] == "stop"
    assert SH.map_state({"maps": {"known": {}, "upload": {"map_id": "M12345", "percent": 40}}}, "M12345")[0] == "Đang gửi 40%"
    from agv_hmi.ui.routes_page import _RouteCard
    assert _RouteCard({"id": "1", "name": "a", "waypoints": []}, show_edit=False).share is None


def test_map_library_button_and_running_map(win):
    w, sh, got = win, win.acs_share, []
    w._fleet_map_context_cb = lambda d: got.append(d) or True
    w._maplib.share_clicked.emit(w.path); mid = json.loads(sh.held[0][2])["map_id"]; assert sh.dialog.route is None and sh.map_tag(w.path)[0] == "Chờ gửi"
    sh.on_nav_map(w.path); sh.on_nav_map(w.path); assert [g["map_id"] for g in got] == [mid] and got[0]["route_path"] == []
    sh.on_nav_map(""); sh.on_nav_map(w.path); assert len(got) == 2                                # Nav2 mở lại: báo lại
    w._fleet_ctx_payload = {"map_id": mid, "route_id": "x"}; sh.on_nav_map(""); sh.on_nav_map(w.path); assert len(got) == 2, "đang chạy lộ trình: không xoá tên lộ trình"
    sh.on_nav_map("/khong/co.yaml"); assert len(got) == 2
