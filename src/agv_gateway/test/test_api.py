"""Tests of the HTTP/WebSocket interface with a fake robot (FastAPI TestClient).   python3 test/test_api.py"""
import json
import os
import sys
import tempfile
import time

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, os.path.dirname(HERE))
from fastapi.testclient import TestClient                                           # noqa: E402
from starlette.websockets import WebSocketDisconnect                                # noqa: E402
from agv_gateway import pngmap                                                      # noqa: E402
from agv_gateway.api import GatewayConfig, create_app                               # noqa: E402
from agv_gateway.audit import AuditLog                                              # noqa: E402
from agv_gateway.auth import TokenService, UserStore                                # noqa: E402
from agv_gateway.bridge import FakeBridge                                           # noqa: E402


class Clock:
    def __init__(self, t=100.0): self.t = t
    def __call__(self): return self.t


class Env:
    pass


def make(**cfg):
    e = Env()
    d = tempfile.mkdtemp()
    e.users = UserStore(os.path.join(d, "users.json"), 1000)
    for name, pw, role in (("vera", "viewer-pass", "viewer"), ("oscar", "operator-pass", "operator"),
                           ("olga", "operator-pass2", "operator"), ("hiep", "engineer-pass", "engineer")):
        e.users.add(name, pw, role)
    e.wall = Clock(5000.0)
    e.tokens = TokenService(b"k" * 32, 3600, clock=e.wall)
    e.audit = AuditLog(os.path.join(d, "audit.jsonl"))
    e.bridge, e.clock = FakeBridge(), Clock()
    e.app = create_app(GatewayConfig(robot_name="BUSAN_AMR_FAKE", **cfg), e.bridge, e.users, e.tokens, e.audit,
                       clock=e.clock, start_watchdog=False)
    e.client = TestClient(e.app)
    return e


PASSWORDS = {"vera": "viewer-pass", "oscar": "operator-pass", "olga": "operator-pass2", "hiep": "engineer-pass"}


def token(e, user):
    r = e.client.post("/api/v1/auth/login", json={"username": user, "password": PASSWORDS[user]})
    assert r.status_code == 200, r.text
    return r.json()["access_token"]


def H(tok):
    return {"Authorization": f"Bearer {tok}"}


def wait(cond, timeout=3.0):
    t = time.time()
    while time.time() - t < timeout:
        if cond():
            return True
        time.sleep(0.02)
    return False


def recv_type(ws, kind, limit=30):
    for _ in range(limit):
        m = ws.receive_json()
        if m.get("type") == kind:
            return m
    raise AssertionError(f"no '{kind}' frame")


def closed_with(ws):
    try:
        ws.receive_json(); ws.receive_json()
    except WebSocketDisconnect as exc:
        return exc.code
    raise AssertionError("the socket stayed open")


# ------------------------------------------------------------------ authentication
def test_health_needs_no_login_everything_else_does():
    e = make()
    assert e.client.get("/api/v1/health").json()["status"] == "ok"
    for method, url in (("get", "/api/v1/robot/state"), ("get", "/api/v1/errors"), ("post", "/api/v1/mode"),
                        ("post", "/api/v1/estop/soft"), ("get", "/api/v1/map/image"), ("get", "/api/v1/audit")):
        r = getattr(e.client, method)(url)
        assert r.status_code == 401 and r.headers["content-type"].startswith("application/problem+json"), url
        assert r.json()["code"] == "unauthorized"
    assert e.client.get("/api/v1/robot/state", headers=H("garbage")).status_code == 401


def test_login():
    e = make()
    r = e.client.post("/api/v1/auth/login", json={"username": "oscar", "password": "operator-pass"})
    b = r.json()
    assert r.status_code == 200 and b["role"] == "operator" and b["token_type"] == "bearer" and b["expires_in"] == 3600 and b["robot"] == "BUSAN_AMR_FAKE"
    assert e.client.get("/api/v1/auth/me", headers=H(b["access_token"])).json() == {"user": "oscar", "role": "operator"}
    for bad in ({"username": "oscar", "password": "nope"}, {"username": "ghost", "password": "whatever1"}):
        r = e.client.post("/api/v1/auth/login", json=bad)
        assert r.status_code == 401 and r.json()["code"] == "invalid_credentials"
    assert e.client.post("/api/v1/auth/login", json={"username": 1}).status_code == 400
    assert e.client.post("/api/v1/auth/login", content=b"not json").status_code == 400
    assert e.client.post("/api/v1/auth/login", content=b"x" * 9000).status_code == 413


def test_five_wrong_passwords_lock_the_account_for_a_minute():
    e = make()
    for _ in range(5):
        assert e.client.post("/api/v1/auth/login", json={"username": "oscar", "password": "bad"}).status_code == 401
    r = e.client.post("/api/v1/auth/login", json={"username": "oscar", "password": "operator-pass"})
    assert r.status_code == 429 and int(r.headers["retry-after"]) >= 1, "even the right password is refused while locked"
    assert e.client.post("/api/v1/auth/login", json={"username": "hiep", "password": "engineer-pass"}).status_code == 200
    e.clock.t += 61
    assert e.client.post("/api/v1/auth/login", json={"username": "oscar", "password": "operator-pass"}).status_code == 200


def test_expired_token_and_disabled_account():
    e = make()
    tok = token(e, "oscar")
    assert e.client.get("/api/v1/robot/state", headers=H(tok)).status_code == 200
    e.users.set_disabled("oscar", True)
    r = e.client.get("/api/v1/robot/state", headers=H(tok))
    assert r.status_code == 401 and r.json()["code"] == "revoked", "a disabled account stops at once"
    tok2 = token(e, "hiep")
    e.wall.t += 3601
    assert e.client.get("/api/v1/robot/state", headers=H(tok2)).json()["code"] == "expired"


# ------------------------------------------------------------------ read
def test_state_errors_config_comm_and_catalog():
    e = make()
    tok = token(e, "vera")
    s = e.client.get("/api/v1/robot/state", headers=H(tok)).json()
    assert s["robot"] == "BUSAN_AMR_FAKE" and s["mode"]["name"] == "MANUAL" and s["control"] == {"holder": None} and s["pose"] is None
    e.bridge.state["errors"] = {"count": 1, "active": [{"code": "E001", "class": 1, "state": 0, "source": "watchdog", "detail": "x", "blocks": 3}]}
    e.bridge.recent = [{"code": "E004", "ts_iso": "2026-11-26T10:00:00"}]
    r = e.client.get("/api/v1/errors?lang=en&limit=5", headers=H(tok)).json()
    assert r["active"][0]["info"]["name"] == "Front LiDAR communication lost" and r["recent"][0]["code"] == "E004"
    assert e.client.get("/api/v1/errors/catalog/e001", headers=H(tok)).json()["fix"] == ["check the cable"]
    assert e.client.get("/api/v1/errors/catalog/E999", headers=H(tok)).status_code == 404
    assert e.client.get("/api/v1/errors?limit=abc", headers=H(tok)).status_code == 400
    assert "config_hash" in e.client.get("/api/v1/config/info", headers=H(tok)).json()
    assert e.client.get("/api/v1/comm/health", headers=H(tok)).json() == {"links": []}


def test_map_image_meta_and_etag():
    e = make()
    tok = token(e, "vera")
    assert e.client.get("/api/v1/map/image", headers=H(tok)).status_code == 404
    png = pngmap.occupancy_png(2, 2, [0, 100, -1, 0])
    e.bridge.map = (png, {"resolution": 0.05, "origin_x": -1.0, "origin_y": -2.0, "width": 2, "height": 2, "version": "7"})
    r = e.client.get("/api/v1/map/image", headers=H(tok))
    assert r.status_code == 200 and r.headers["content-type"] == "image/png" and r.content == png and r.headers["etag"] == '"7"'
    assert e.client.get("/api/v1/map/image", headers={**H(tok), "If-None-Match": '"7"'}).status_code == 304
    assert e.client.get("/api/v1/map/meta", headers=H(tok)).json()["resolution"] == 0.05


def test_missions_are_not_implemented_yet_and_say_so():
    e = make()
    tok = token(e, "oscar")
    for method in ("get", "post", "delete"):
        r = getattr(e.client, method)("/api/v1/missions", headers=H(tok))
        assert r.status_code == 501 and r.json()["code"] == "not_implemented"


# ------------------------------------------------------------------ commands and roles
def test_mode_changes_follow_the_roles_and_are_audited():
    e = make()
    viewer, operator, engineer = token(e, "vera"), token(e, "oscar"), token(e, "hiep")
    assert e.client.post("/api/v1/mode", json={"mode": "AUTO"}, headers=H(viewer)).status_code == 403
    assert e.client.post("/api/v1/mode", json={"mode": "AUTO"}, headers=H(operator)).json() == {"accepted": True, "mode": "AUTO"}
    assert e.bridge.calls[-1] == ("set_mode", 0, "operator:oscar"), "the ROS side sees the role in the requester name"
    r = e.client.post("/api/v1/mode", json={"mode": "MAINTENANCE"}, headers=H(operator))
    assert r.status_code == 403 and e.bridge.calls[-1] == ("set_mode", 0, "operator:oscar"), "refused before the robot is asked"
    assert e.client.post("/api/v1/mode", json={"mode": "MAINTENANCE"}, headers=H(engineer)).status_code == 200
    assert e.bridge.calls[-1] == ("set_mode", 2, "engineer:hiep")
    for bad in ({"mode": "FAULT"}, {"mode": "auto"}, {"mode": 1}, {}, {"modes": "AUTO"}):
        assert e.client.post("/api/v1/mode", json=bad, headers=H(operator)).status_code == 400, bad
    e.bridge.refuse_reason = "robot đang chuyển động"
    r = e.client.post("/api/v1/mode", json={"mode": "AUTO"}, headers=H(operator))
    assert r.status_code == 409 and r.json()["code"] == "refused" and "chuyển động" in r.json()["detail"]
    rows = e.client.get("/api/v1/audit?limit=20", headers=H(engineer)).json()["entries"]
    results = [(x["user"], x["action"], x["result"]) for x in rows if x["action"] in ("mode", "POST /api/v1/mode")]
    assert ("oscar", "mode", "ok") in results and ("oscar", "mode", "forbidden") in results and ("vera", "POST /api/v1/mode", "forbidden") in results
    assert any(r[2].startswith("refused") for r in results)
    assert e.client.get("/api/v1/audit", headers=H(operator)).status_code == 403


def test_anybody_can_stop_the_robot_but_only_an_operator_releases_it():
    e = make()
    viewer, operator = token(e, "vera"), token(e, "oscar")
    r = e.client.post("/api/v1/estop/soft", json={"engage": True}, headers=H(viewer))
    assert r.status_code == 200 and r.json()["engaged"] is True and e.bridge.state["mode"]["name"] == "ESTOP"
    assert e.bridge.teleop[-1] == (0.0, 0.0), "an explicit zero is published at once"
    r = e.client.post("/api/v1/estop/soft", json={"engage": False}, headers=H(viewer))
    assert r.status_code == 403
    assert e.client.post("/api/v1/estop/soft", json={"engage": False}, headers=H(operator)).status_code == 200
    assert e.client.post("/api/v1/estop/soft", json={"engage": "yes"}, headers=H(operator)).status_code == 400


def test_acknowledge_needs_an_operator():
    e = make()
    assert e.client.post("/api/v1/errors/E009/ack", headers=H(token(e, "vera"))).status_code == 403
    e.bridge.state["errors"] = {"count": 1, "active": [{"code": "E009"}]}
    r = e.client.post("/api/v1/errors/e009/ack", headers=H(token(e, "oscar")))
    assert r.status_code == 200 and e.bridge.calls[-1] == ("ack_error", "E009", "operator:oscar")
    assert e.bridge.state["errors"]["count"] == 0
    e.bridge.refuse_reason = "E005 cần xác nhận bởi nút reset tại xe (local:)"
    assert e.client.post("/api/v1/errors/E005/ack", headers=H(token(e, "hiep"))).status_code == 409


# ------------------------------------------------------------------ WebSocket: stream
def test_stream_needs_the_token_in_the_first_frame():
    e = make(ws_auth_timeout_s=0.5)
    with e.client.websocket_connect("/api/v1/stream") as ws:
        ws.send_json({"type": "auth", "token": "garbage"})
        assert ws.receive_json()["code"] == "unauthorized"
        assert closed_with(ws) == 4401
    with e.client.websocket_connect("/api/v1/stream") as ws:
        ws.send_json({"type": "ping"})                                       # not an auth frame
        assert ws.receive_json()["code"] == "unauthorized"
    with e.client.websocket_connect("/api/v1/stream") as ws:                  # says nothing: timeout
        assert ws.receive_json()["code"] == "unauthorized"


def test_stream_sends_state_events_and_answers_ping():
    e = make(stream_hz=20.0)
    tok = token(e, "vera")
    with e.client.websocket_connect("/api/v1/stream") as ws:
        ws.send_json({"type": "auth", "token": tok})
        hello = ws.receive_json()
        assert hello == {"type": "hello", "user": "vera", "role": "viewer", "robot": "BUSAN_AMR_FAKE"}
        st = recv_type(ws, "state")["data"]
        assert st["mode"]["name"] == "MANUAL" and st["control"] == {"holder": None}
        e.bridge.push_event({"code": "E001", "state": 0})
        ev = recv_type(ws, "event")["data"]
        assert ev["code"] == "E001" and ev["id"] == 1
        ws.send_json({"type": "ping", "t": 42})
        assert recv_type(ws, "pong")["t"] == 42


# ------------------------------------------------------------------ WebSocket: teleop
def open_teleop(e, user, force=False):
    ws = e.client.websocket_connect("/api/v1/teleop")
    sock = ws.__enter__()
    sock.send_json({"type": "auth", "token": token(e, user), "force": force})
    return ws, sock


def test_teleop_is_for_operators_and_one_driver_at_a_time():
    e = make()
    with e.client.websocket_connect("/api/v1/teleop") as ws:
        ws.send_json({"type": "auth", "token": token(e, "vera")})
        assert ws.receive_json()["code"] == "forbidden" and closed_with(ws) == 4403
    a_ctx, a = open_teleop(e, "oscar")
    try:
        assert a.receive_json()["type"] == "granted" and e.app.state.lease.holder(e.clock()).user == "oscar"
        st = e.client.get("/api/v1/robot/state", headers=H(token(e, "vera"))).json()
        assert st["control"]["holder"]["user"] == "oscar"
        b_ctx, b = open_teleop(e, "olga")
        try:
            denied = b.receive_json()
            assert denied["type"] == "denied" and "oscar" in denied["reason"] and closed_with(b) == 4409
        finally:
            b_ctx.__exit__(None, None, None)
        c_ctx, c = open_teleop(e, "oscar" if False else "hiep", force=True)                 # an engineer takes over
        try:
            assert c.receive_json()["type"] == "granted"
            assert recv_type(a, "revoked")["reason"] == "taken_over"
        finally:
            c_ctx.__exit__(None, None, None)
    finally:
        a_ctx.__exit__(None, None, None)
    assert wait(lambda: e.app.state.lease.holder(e.clock()) is None), "the lease is free after everybody left"


def test_teleop_frames_are_checked_clamped_and_forwarded():
    e = make()
    ctx, ws = open_teleop(e, "oscar")
    try:
        assert ws.receive_json()["type"] == "granted"
        ws.send_json({"seq": 0, "vx": 3.0, "wz": -5.0})
        assert wait(lambda: e.bridge.teleop and e.bridge.teleop[-1] == (1.0, -0.8)), e.bridge.teleop      # clamped to the limits
        ws.send_json({"seq": 1, "vx": -2.0, "wz": 0.1})
        assert wait(lambda: e.bridge.teleop[-1:] == [(-0.5, 0.1)])
        n = len(e.bridge.teleop)
        ws.send_json({"seq": 1, "vx": 1.0, "wz": 0.0})                          # same seq again: dropped silently
        ws.send_json({"seq": 2, "vx": "fast", "wz": 0.0})
        assert recv_type(ws, "error")["code"] == "bad_value"
        ws.send_json({"seq": 3, "vx": 0.2, "wz": 0.0})
        assert wait(lambda: len(e.bridge.teleop) == n + 1 and e.bridge.teleop[-1] == (0.2, 0.0))
        hb = recv_type(ws, "hb")
        assert hb["mode"] == "MANUAL" and hb["drivable"] is True
    finally:
        ctx.__exit__(None, None, None)
    assert wait(lambda: e.bridge.teleop[-1:] == [(0.0, 0.0)]), "leaving publishes an explicit zero"
    assert [x["action"] for x in e.audit.tail(20) if x["action"].startswith("teleop")][-2:] == ["teleop_start", "teleop_end"]


def test_teleop_is_refused_outside_manual_and_maintenance():
    e = make()
    e.bridge.set_mode_value(0)                                                   # AUTO
    ctx, ws = open_teleop(e, "oscar")
    try:
        ws.receive_json()
        n = len(e.bridge.teleop)
        ws.send_json({"seq": 0, "vx": 0.5, "wz": 0.0})
        err = recv_type(ws, "error")
        assert err["code"] == "mode" and "AUTO" in err["message"]
        assert recv_type(ws, "hb")["drivable"] is False
        assert len(e.bridge.teleop) == n, "nothing reached the robot"
    finally:
        ctx.__exit__(None, None, None)


def test_silence_becomes_an_explicit_zero_within_the_timeout():
    e = make()
    ctx, ws = open_teleop(e, "oscar")
    try:
        ws.receive_json()
        e.clock.t = 100.0
        ws.send_json({"seq": 0, "vx": 0.5, "wz": 0.0})
        assert wait(lambda: e.bridge.teleop and e.bridge.teleop[-1] == (0.5, 0.0))
        e.clock.t = 100.2; e.app.state.teleop_tick()
        assert e.bridge.teleop[-1] == (0.5, 0.0), "0.2 s of silence is still inside the 0.3 s timeout"
        e.clock.t = 100.35; e.app.state.teleop_tick()
        assert e.bridge.teleop[-1] == (0.0, 0.0), "after 0.3 s the gateway itself says zero"
        count = len(e.bridge.teleop); e.clock.t = 100.5; e.app.state.teleop_tick()
        assert len(e.bridge.teleop) == count, "reported once, not repeated"
        assert recv_type(ws, "stale")["message"]
        ws.send_json({"seq": 1, "vx": 0.3, "wz": 0.0})                         # the client is back: it may drive again
        assert wait(lambda: e.bridge.teleop[-1:] == [(0.3, 0.0)])
    finally:
        ctx.__exit__(None, None, None)


def test_only_an_engineer_can_switch_the_safety_zones_off():
    e = make()
    e.bridge.set_mode_value(1)
    ctx, ws = open_teleop(e, "oscar")
    try:
        ws.receive_json()
        ws.send_json({"seq": 0, "vx": 0.1, "wz": 0.0, "override": True})
        assert recv_type(ws, "error")["code"] == "forbidden" and e.bridge.overrides == []
    finally:
        ctx.__exit__(None, None, None)
    ctx, ws = open_teleop(e, "hiep")
    try:
        ws.receive_json()
        ws.send_json({"seq": 0, "vx": 0.1, "wz": 0.0, "override": True})
        assert wait(lambda: e.bridge.overrides == [True])
    finally:
        ctx.__exit__(None, None, None)


def test_soft_estop_stops_a_driving_client_at_once():
    e = make()
    ctx, ws = open_teleop(e, "oscar")
    try:
        ws.receive_json()
        ws.send_json({"seq": 0, "vx": 0.8, "wz": 0.0})
        assert wait(lambda: e.bridge.teleop[-1:] == [(0.8, 0.0)])
        e.client.post("/api/v1/estop/soft", json={"engage": True}, headers=H(token(e, "vera")))
        assert e.bridge.teleop[-1] == (0.0, 0.0) and not e.app.state.teleop.command(e.clock()).alive
        n = len(e.bridge.teleop)
        ws.send_json({"seq": 1, "vx": 0.8, "wz": 0.0})                          # ESTOP: the mode refuses driving
        assert recv_type(ws, "error")["code"] == "mode" and len(e.bridge.teleop) == n
    finally:
        ctx.__exit__(None, None, None)


if __name__ == "__main__":
    failed = 0
    for name, fn in list(globals().items()):
        if name.startswith("test_") and callable(fn):
            try:
                fn(); print("ok  ", name)
            except Exception as exc:                                  # noqa: BLE001
                import traceback; failed += 1; print("FAIL", name, "->", repr(exc)[:400]); traceback.print_exc(limit=4)
    sys.exit(1 if failed else 0)
