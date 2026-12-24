"""5.0.0 — tài khoản, câu trạng thái, tham số node, cổng MES, mô hình băng tải, vỏ giao diện, đổi ngôn ngữ tại chỗ, co giãn cửa sổ."""
import json, os, stat, sys, time, urllib.error, urllib.request
from datetime import datetime
os.environ.setdefault("QT_QPA_PLATFORM", "offscreen")
HERE = os.path.dirname(os.path.abspath(__file__)); sys.path.insert(0, os.path.join(HERE, ".."))
import pytest
from agv_hmi.core import accounts as ACC, mes_feed as MF, node_params as NP, robot_model as RM, robot_profile as RP, status_line as SL
from agv_hmi.ui import i18n


@pytest.fixture(scope="module")
def qapp():
    from PyQt6.QtWidgets import QApplication
    return QApplication.instance() or QApplication([])


@pytest.fixture
def acc(tmp_path, monkeypatch):
    monkeypatch.setattr(ACC, "FILE", str(tmp_path / "accounts.json")); ACC._fail.clear(); return ACC


# ---------------------------------------------------------------- tài khoản
def test_accounts(acc):
    assert {k: v["level"] for k, v in acc.load().items()} == {"admin": "engineer", "amr": "expert"}
    assert acc.is_default("admin") and acc.login("admin", "sai") is None and acc.ui_role("expert") == "engineer"
    acc.set_password("admin", "moi12345")
    assert acc.login(" Admin ", "moi12345") == "engineer" and not acc.is_default("admin")
    txt = open(acc.FILE).read(); assert "moi12345" not in txt and stat.S_IMODE(os.stat(acc.FILE).st_mode) == 0o600
    acc.set_password("ky_su2", "abcd1", "engineer"); acc.remove("ky_su2"); assert "ky_su2" not in acc.load()
    for bad in (("a b", "12345", "engineer"), ("moi", "12", "engineer"), ("moi", "12345", None), ("moi", "12345", "operator")):
        with pytest.raises(ValueError):
            acc.set_password(*bad)
    with pytest.raises(ValueError):
        acc.remove("amr")                                    # còn một tài khoản nâng cao: không xoá được


def test_lockout(acc):
    acc.set_password("admin", "dung123")
    for _ in range(5):
        assert acc.login("admin", "sai") is None
    assert acc.wait_s("admin") > 25 and acc.login("admin", "dung123") is None, "đang khoá thì mật khẩu đúng cũng chờ"
    n, t = acc._fail["admin"]; acc._fail["admin"] = (n, t - 31)
    assert acc.login("admin", "dung123") == "engineer" and acc.wait_s("admin") == 0


# ---------------------------------------------------------------- câu trạng thái
def test_status_priority():
    k = lambda **s: SL.view(dict({"ros": True, "motor": True}, **s))["key"]
    assert k() == "ready" and k(motor=False) == "motor" and k(ros=False) == "off" and k(mission=True, target="B") == "run"
    assert k(estop=True, bumper="left", mission=True, safety="stop") == "estop"
    assert k(bumper="left", safety="stop") == "bumper" and k(safety="stop", paused=True) == "block"
    assert k(mission=True, stuck=True, safety="stop") == "stuck" and k(loc="lost", confirm=True) == "loc"
    assert k(speed=0.4) == "manual" and k(speed=0.4, coast=True) == "ready", "xe trôi khi vừa xong chuyến không phải lái tay"
    assert k(driver_lost=True, mission=True) == "driver" and k(driver_lost=True, estop=True) == "estop"
    v = SL.view({"ros": True, "estop": True}); assert v["tone"] == "halt" and v["todo"] and v["hint"]


# ---------------------------------------------------------------- tham số node
def test_node_params(tmp_path, monkeypatch):
    import yaml
    monkeypatch.setattr(NP, "FILE", str(tmp_path / "p.yaml"))
    assert NP.get(NP.EXEC, "nav_retry_max") == 3
    ok = NP.save(NP.EXEC, {"nav_retry_max": 99.0, "acs_lost_after_s": 15})
    assert ok == {"nav_retry_max": 20, "acs_lost_after_s": 15.0} and isinstance(ok["nav_retry_max"], int) and isinstance(ok["acs_lost_after_s"], float)
    NP.save(NP.CTRL, {"FollowPath.lookahead_time": 1.5}); d = yaml.safe_load(open(NP.FILE))
    assert d["agv_executive"]["ros__parameters"]["nav_retry_max"] == 20 and d["controller_server"]["ros__parameters"]["FollowPath.lookahead_time"] == 1.5
    assert stat.S_IMODE(os.stat(NP.FILE).st_mode) == 0o600
    with pytest.raises(ValueError):
        NP.save(NP.MQTT, {"broker_host": "acs may 1"})
    NP.reset(NP.EXEC); assert NP.overrides(NP.EXEC) == {} and NP.overrides(NP.CTRL)


def test_node_params_match_the_nodes():
    """Tên tham số phải có thật trong mã node / yaml Nav2 đi kèm."""
    root = os.path.join(HERE, "..", "..")
    for node, path in ((NP.EXEC, "agv_executive/agv_executive/executive_node.py"), (NP.MQTT, "agv_comm_mqtt/agv_comm_mqtt/mqtt_bridge_node.py")):
        p = os.path.join(root, path)
        if os.path.exists(p):
            src = open(p, encoding="utf-8").read()
            assert [n for n in NP.SPEC[node] if f'"{n}"' not in src and f"'{n}'" not in src] == []


# ---------------------------------------------------------------- MES
def _get(url, key=None, method="GET"):
    r = urllib.request.Request(url, method=method, headers={"X-Api-Key": key} if key else {})
    try:
        with urllib.request.build_opener(urllib.request.ProxyHandler({})).open(r, timeout=3) as f:
            return f.status, json.loads(f.read())
    except urllib.error.HTTPError as e:
        return e.code, json.loads(e.read())


def test_mes_feed_read_only():
    import socket
    s = socket.socket(); s.bind(("127.0.0.1", 0)); port = s.getsockname()[1]; s.close()
    f = MF.MesFeed(); assert not f.running() and f.configure({}) and not f.running(), "mặc định tắt"
    try:
        assert f.configure({"enabled": True, "port": port, "api_key": "k1", "plant": "P1"})
        f.update({"robot_id": "TBD_AMR_01", "battery_pct": 80}); u = f"http://127.0.0.1:{port}/api/v1"
        assert _get(u + "/status")[0] == 401
        code, d = _get(u + "/status", "k1"); assert code == 200 and d["battery_pct"] == 80 and d["plant"] == "P1" and f.reads == 1
        assert _get(u + "/status", "k1", "POST")[0] == 405 and _get(u + "/x", "k1")[0] == 404
        assert f.configure({"enabled": True, "port": port, "allow_ip": "10.9.0.0/16"}); assert _get(u + "/status")[0] == 403
    finally:
        f.stop()
    assert MF.ip_allowed("10.9.3.4", "10.9.0.0/16, 192.168.1.5") and not MF.ip_allowed("10.8.3.4", "10.9.0.0/16")


# ---------------------------------------------------------------- băng tải
def test_belts():
    t = RM.normalize_transfer(None); d = t["devices"]
    assert [x["sensors"] for x in d] == [3, 3] and d[0]["pins"] == ["X0", "X4", "X1"] and d[1]["pins"] == ["X2", "X5", "X3"]
    assert RM.sensors_from_mask(d[0], 1 << 4 | 1) == [True, True, False]
    t4 = RM.set_belt_count(t, 4); assert [x["pins"] for x in t4["devices"]][3] == ["X6", "", "X7"], "4 băng: cảm biến giữa chưa đấu"
    assert RM.sensors_from_mask(t4["devices"][3], 0xFF) == [True, None, True] and len(RM.set_belt_count(t4, 1)["devices"]) == 1
    x = RM.set_belt_flow(dict(d[0], name="Trước", speed_pct=40), "x"); assert x["sides"] == ["front", "rear"] and x["name"] == "Trước" and x["speed_pct"] == 40
    p = RP.normalize(dict(RP.normalize({}), transfer={"devices": [dict(x)], "layout": "side"}))
    assert RM.belt_speed(p, 1) == 40 and RM.devices(p)[0]["flow"] == "x" and p["transfer"]["layout"] == "side"
    assert RM.belt_speed(p, 9) == RM.DEF_SPEED


def test_plc_pin_names_follow_model():
    from agv_hmi.core import plc_view as PV
    try:
        PV.set_belts(RM.devices(RP.normalize({}))); assert PV.pin_name("X4") == "Băng tải 1 cảm biến 2" and PV.pin_name("X7") == "Dự phòng"
    finally:
        PV.set_belts([])
    assert PV.pin_name("X4") == "Băng tải 3 cảm biến A"


def test_prune_trip_log(tmp_path, monkeypatch):
    from agv_hmi.ui import mission_logger as ML
    monkeypatch.setattr(ML, "LOG_DIR", str(tmp_path)); monkeypatch.setattr(ML, "LOG_FILE", str(tmp_path / "h.json"))
    ML.save_all([{"id": "1", "started_at": "2026-12-20T08:00:00"}, {"id": "2", "started_at": "2026-10-01T08:00:00"}, {"id": "3", "started_at": ""}])
    now = datetime(2026, 12, 23, 9); assert ML.prune(0, now) == 0 and ML.prune(30, now) == 1 and [r["id"] for r in ML.load_all()] == ["1", "3"]


# ---------------------------------------------------------------- bản dịch
def test_five_languages_complete():
    from agv_hmi.ui.i18n_500 import KEYS, ROWS
    from agv_hmi.ui.i18n_src import SRC
    import ast, re
    from pathlib import Path
    ph = lambda s: re.findall(r"\{[^{}]*\}", s); used = set()
    for f in (Path(HERE).parent / "agv_hmi").rglob("*.py"):
        for n in ast.walk(ast.parse(f.read_text(encoding="utf-8"))):
            if isinstance(n, ast.Call) and getattr(n.func, "id", "") == "T" and n.args and isinstance(n.args[0], ast.Constant):
                used.add(n.args[0].value)
    miss = [(v[:40], l) for v in used for l in ("en", "ko", "ja", "zh") if not SRC.get(v, {}).get(l)]
    assert not miss, miss[:10]
    assert not [v[:40] for v in used for l in ("ja", "zh") if ph(SRC[v][l]) != ph(v)]
    vi = re.compile(r"[ăđơưạảấầẩẫậắằẳẵặẹẻẽếềểễệỉịọỏốồổỗộớờởỡợụủứừửữựỳỵỷỹ]")
    assert not [r for r in ROWS.values() for x in r if vi.search(x)] and len(KEYS) > 400


def test_mark_and_retranslate():
    old = i18n.get_lang()
    try:
        i18n.set_lang("vi", persist=False); s = i18n.T("Hồ sơ: {}", "A") if False else i18n.T("Đang tới {}", i18n.T("Bản đồ"))
        assert s == "Đang tới Bản đồ"; i18n.set_lang("en", persist=False); assert i18n.again(s.src) == "Heading to Map"
    finally:
        i18n.set_lang(old, persist=False)


def test_preflight_pose_when_standing_still():
    """AMCL im khi xe đứng yên: còn localization_monitor chấm điểm tốt thì không báo thiếu vị trí."""
    from agv_hmi.core.health_model import HealthModel
    h = HealthModel(); h.set_amcl_cov(0.1); h.pose_seen_t -= 60
    loc = lambda: next(c for c in h.checks() if c.key == "loc")
    assert not loc().ok
    h.set_loc_quality('{"state": "ok", "match": 0.95, "cov_m": 0.1}'); assert loc().ok
    h.set_loc_quality('{"state": "lost", "match": 0.05, "cov_m": 0.1}'); assert not loc().ok


def test_nav2_server_timeout_not_20ms():
    p = os.path.join(HERE, "..", "..", "mec_mobile_navigation", "config", "navigation_diff.yaml")
    if os.path.exists(p):
        import yaml
        assert yaml.safe_load(open(p, encoding="utf-8"))["bt_navigator"]["ros__parameters"]["default_server_timeout"] >= 100
