"""Tests of the pure parts of agv_gateway (no ROS, no web server):  python3 test/test_core.py"""
import json
import os
import stat
import sys
import tempfile

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, os.path.dirname(HERE))
from agv_gateway import auth, pngmap                                           # noqa: E402
from agv_gateway.audit import AuditLog                                         # noqa: E402
from agv_gateway.sessions import ControlLease                                  # noqa: E402
from agv_gateway.teleop import TeleopFilter, TeleopLimits                      # noqa: E402

FAST = 1000          # PBKDF2 iterations: fast for tests, 200000 in production


class Clock:
    def __init__(self, t=1000.0): self.t = t
    def __call__(self): return self.t


# ------------------------------------------------------------------ auth
def test_password_hashing():
    h = auth.hash_password("correct horse", FAST)
    assert h.startswith("pbkdf2_sha256$1000$") and "correct horse" not in h
    assert auth.verify_password("correct horse", h) and not auth.verify_password("wrong", h)
    assert auth.hash_password("x" * 8, FAST) != auth.hash_password("x" * 8, FAST), "random salt"
    for broken in ("", "plain", "md5$1$a$b", "pbkdf2_sha256$x$y$z"):
        assert auth.verify_password("pw", broken) is False


def test_user_store():
    d = tempfile.mkdtemp(); p = os.path.join(d, "gw", "users.json")
    s = auth.UserStore(p, FAST)
    assert s.is_empty()
    s.add("hiep", "engineer-pass", "engineer"); s.add("an", "operator-pass", "operator")
    assert stat.S_IMODE(os.stat(p).st_mode) == 0o600, "the user file is private"
    assert s.verify("hiep", "engineer-pass") == "engineer" and s.verify("hiep", "nope") is None and s.verify("ghost", "x" * 8) is None
    assert [u["name"] for u in s.list()] == ["an", "hiep"] and "password" not in json.dumps(s.list())
    s.set_disabled("an", True)
    assert s.verify("an", "operator-pass") is None and s.role_of("an") is None and not s.exists("an")
    s.set_password("hiep", "new-password"); assert s.verify("hiep", "new-password") == "engineer"
    assert auth.UserStore(p, FAST).verify("hiep", "new-password") == "engineer", "it survives a restart"
    for bad in (("A", "longenough", "viewer"), ("ok_name", "short", "viewer"), ("ok_name", "longenough", "root")):
        try:
            s.add(*bad); raise AssertionError(bad)
        except auth.AuthError as exc:
            assert exc.code == "invalid"
    try:
        s.add("hiep", "another-pass", "viewer"); raise AssertionError
    except auth.AuthError as exc:
        assert exc.code == "exists"


def test_tokens():
    clock = Clock(1000.0)
    t = auth.TokenService(b"s" * 32, ttl_s=60, clock=clock)
    token, exp = t.issue("hiep", "engineer")
    c = t.verify(token)
    assert c["sub"] == "hiep" and c["role"] == "engineer" and exp == 1060.0
    head, payload, sig = token.split(".")
    forged = json.dumps({**json.loads(auth._unb64(payload)), "role": "engineer", "sub": "evil"}, separators=(",", ":"))
    for bad in (f"{head}.{auth._b64(forged.encode())}.{sig}", token[:-2] + "AA", "garbage", "a.b.c", ""):
        try:
            t.verify(bad); raise AssertionError(bad)
        except auth.AuthError as exc:
            assert exc.code == "invalid_token"
    none_head = auth._b64(json.dumps({"alg": "none", "typ": "JWT"}).encode())
    try:
        t.verify(f"{none_head}.{payload}."); raise AssertionError("alg none must be refused")
    except auth.AuthError as exc:
        assert exc.code == "invalid_token"
    other = auth.TokenService(b"t" * 32, 60, clock)
    try:
        other.verify(token); raise AssertionError("signed with another secret")
    except auth.AuthError:
        pass
    clock.t = 1061.0
    try:
        t.verify(token); raise AssertionError
    except auth.AuthError as exc:
        assert exc.code == "expired"
    clock.t = 1100.0
    fresh, _ = t.issue("an", "operator"); t.revoke_user("an"); clock.t = 1101.0
    try:
        t.verify(fresh); raise AssertionError
    except auth.AuthError as exc:
        assert exc.code == "revoked"
    try:
        auth.TokenService(b"short", 1)
        raise AssertionError
    except ValueError:
        pass


def test_roles_and_secret_file():
    assert auth.role_at_least("engineer", "operator") and auth.role_at_least("operator", "operator")
    assert not auth.role_at_least("viewer", "operator") and not auth.role_at_least("nonsense", "viewer")
    p = os.path.join(tempfile.mkdtemp(), "x", "secret.key")
    a = auth.load_or_create_secret(p); b = auth.load_or_create_secret(p)
    assert a == b and len(a) >= 32 and stat.S_IMODE(os.stat(p).st_mode) == 0o600


def test_login_limiter():
    clock = Clock(0.0)
    lim = auth.LoginLimiter(max_failures=3, window_s=100, lock_s=30, clock=clock)
    for _ in range(3):
        lim.check("k"); lim.fail("k")
    try:
        lim.check("k"); raise AssertionError
    except auth.AuthError as exc:
        assert exc.code == "locked" and 0 < exc.retry_after <= 30
    lim.check("other")
    clock.t = 31.0; lim.check("k")
    lim.fail("k"); lim.success("k"); lim.fail("k"); lim.fail("k"); lim.check("k")         # success forgets the failures


# ------------------------------------------------------------------ control lease
def test_control_lease():
    L = ControlLease(lease_timeout_s=1.5)
    assert L.acquire("s1", "an", "operator", 0.0) == (True, "")
    ok, why = L.acquire("s2", "binh", "operator", 0.5)
    assert not ok and "an" in why
    assert L.acquire("s1", "an", "operator", 0.6)[0], "the holder may ask again"
    assert not L.acquire("s2", "binh", "operator", 0.7, force=True)[0], "only an engineer may force"
    assert L.beat("s1", 1.0) and not L.beat("s2", 1.0)
    assert L.holder(2.4) is not None and L.holder(2.6) is None, "no heartbeat for 1.5 s frees the lease"
    assert L.acquire("s2", "binh", "operator", 2.7)[0]
    ok, _ = L.acquire("s3", "hiep", "engineer", 2.8, force=True)
    assert ok and L.taken_over_from == "s2" and L.is_holder("s3", 2.9) and not L.is_holder("s2", 2.9)
    assert L.info(3.0)["user"] == "hiep" and L.release("s3") and L.info(3.0) is None


# ------------------------------------------------------------------ teleop filter
def test_teleop_validation_and_clamp():
    f = TeleopFilter(TeleopLimits(1.0, 0.5, 0.8, 0.3))
    assert f.feed("s", {"seq": 1, "vx": 5.0, "wz": -9.0}, 0.0) == (True, "")
    c = f.command(0.1)
    assert (c.vx, c.wz, c.alive) == (1.0, -0.8, True)
    f.feed("s", {"seq": 2, "vx": -3.0, "wz": 0.0}, 0.1)
    assert f.command(0.1).vx == -0.5, "reverse limit"
    for bad, code in (({"seq": 3, "vx": float("nan"), "wz": 0}, "bad_value"), ({"seq": 3, "vx": "1", "wz": 0}, "bad_value"),
                      ({"seq": True, "vx": 0, "wz": 0}, "bad_seq"), ({"seq": -1, "vx": 0, "wz": 0}, "bad_seq"),
                      ({"vx": 0, "wz": 0}, "bad_seq"), ("text", "bad_frame"), ({"seq": 3, "vx": float("inf"), "wz": 0}, "bad_value")):
        assert f.feed("s", bad, 0.2) == (False, code), bad
    assert f.command(0.2).vx == -0.5, "a refused frame changes nothing"
    assert f.feed("s", {"seq": 2, "vx": 1, "wz": 0}, 0.2) == (False, "stale_seq") and f.feed("s", {"seq": 1, "vx": 1, "wz": 0}, 0.2)[1] == "stale_seq"
    assert f.feed("other", {"seq": 0, "vx": 0.2, "wz": 0}, 0.3)[0], "a new connection starts a new sequence"


def test_teleop_silence_means_zero_and_the_loss_is_reported_once():
    f = TeleopFilter(TeleopLimits(timeout_s=0.3))
    assert not f.command(0.0).alive and not f.take_lost(0.0)
    f.feed("s", {"seq": 0, "vx": 0.5, "wz": 0.0, "override": True}, 1.0)
    assert f.command(1.2).alive and f.command(1.2).override and not f.take_lost(1.2)
    c = f.command(1.31)
    assert (c.vx, c.wz, c.alive, c.override) == (0.0, 0.0, False, False)
    assert f.take_lost(1.31) is True and f.take_lost(1.4) is False
    f.feed("s", {"seq": 1, "vx": 0.1, "wz": 0.0}, 2.0)
    assert f.command(2.1).alive and f.take_lost(2.5) is True, "and it can be lost again"
    f.feed("s", {"seq": 2, "vx": 0.1, "wz": 0.0}, 3.0); f.clear()
    assert not f.command(3.0).alive


# ------------------------------------------------------------------ audit
def test_audit_log_and_rotation():
    d = tempfile.mkdtemp(); p = os.path.join(d, "audit.jsonl")
    log = AuditLog(p, max_bytes=600, backups=2)
    for i in range(30):
        log.record("hiep", "engineer", "mode", f"MANUAL {i}", "ok", "10.0.0.5")
    assert os.path.exists(p + ".1") and not os.path.exists(p + ".3"), "rotated, at most 2 backups"
    last = log.tail(1)[0]
    assert last["user"] == "hiep" and last["detail"] == "MANUAL 29" and last["ip"] == "10.0.0.5" and last["ts"].startswith("20")


# ------------------------------------------------------------------ map PNG
def test_occupancy_png_is_a_valid_png_with_north_up():
    w, h = 4, 3
    data = [0, 100, -1, 50,      # row 0 = bottom of the map
            100, 100, 100, 100,
            0, 0, 0, 0]          # row 2 = top
    png = pngmap.occupancy_png(w, h, data)
    assert png[:8] == b"\x89PNG\r\n\x1a\n"
    width, height, rows = pngmap.decode_png_gray(png)
    assert (width, height) == (4, 3)
    assert list(rows[0]) == [254] * 4, "the top row of the image is the top of the map"
    assert list(rows[1]) == [0] * 4
    assert list(rows[2]) == [254, 0, 205, 127], "free = light, occupied = dark, unknown = grey, 50 % = mid"
    for bad in ((0, 3, []), (2, 2, [0, 0, 0]), (4, 3, data[:-1])):
        try:
            pngmap.occupancy_png(*bad); raise AssertionError(bad)
        except ValueError:
            pass


def test_a_large_map_is_fast_enough():
    import time
    w = h = 2000
    t = time.time(); png = pngmap.occupancy_png(w, h, [0] * (w * h)); dt = time.time() - t
    assert dt < 3.0 and len(png) < 100_000, (dt, len(png))


if __name__ == "__main__":
    failed = 0
    for name, fn in list(globals().items()):
        if name.startswith("test_") and callable(fn):
            try:
                fn(); print("ok  ", name)
            except Exception as exc:                                  # noqa: BLE001
                import traceback; failed += 1; print("FAIL", name, "->", repr(exc)[:300]); traceback.print_exc(limit=3)
    sys.exit(1 if failed else 0)
