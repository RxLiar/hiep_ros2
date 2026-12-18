"""Acceptance of phase 3 with a REAL server (uvicorn) and a real WebSocket client, real clock, no mocks of time.

  * "mất Wi-Fi khi teleop thì dừng trong 0,5 s": a client that goes silent (socket still open) gets an explicit zero
    within the 0.3 s timeout (+ 50 ms watchdog); a client whose socket dies gets zero at once.
  * the phone can read the state over the stream while somebody else drives.
    python3 test/test_acceptance.py
"""
import json
import os
import socket
import sys
import tempfile
import threading
import time
import urllib.request

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, os.path.dirname(HERE))
import uvicorn                                                                  # noqa: E402
from websockets.sync.client import connect                                      # noqa: E402
from agv_gateway.api import GatewayConfig, create_app                           # noqa: E402
from agv_gateway.audit import AuditLog                                          # noqa: E402
from agv_gateway.auth import TokenService, UserStore                            # noqa: E402
from agv_gateway.bridge import FakeBridge                                       # noqa: E402


def free_port():
    s = socket.socket(); s.bind(("127.0.0.1", 0)); port = s.getsockname()[1]; s.close(); return port


class Server:
    def __init__(self):
        d = tempfile.mkdtemp()
        self.users = UserStore(os.path.join(d, "u.json"), 1000)
        self.users.add("oscar", "operator-pass", "operator"); self.users.add("vera", "viewer-pass", "viewer")
        self.bridge = FakeBridge()
        self.bridge.state["pose"] = {"x": 1.0, "y": 2.0, "yaw": 0.0, "frame": "map"}
        app = create_app(GatewayConfig(stream_hz=20.0), self.bridge, self.users, TokenService(b"k" * 32, 3600),
                         AuditLog(os.path.join(d, "a.jsonl")))
        self.port = free_port()
        self.server = uvicorn.Server(uvicorn.Config(app, host="127.0.0.1", port=self.port, log_level="warning"))
        self.thread = threading.Thread(target=self.server.run, daemon=True)
        self.thread.start()
        for _ in range(100):
            if self.server.started:
                break
            time.sleep(0.05)
        assert self.server.started, "uvicorn did not start"

    def token(self, user, password):
        req = urllib.request.Request(f"http://127.0.0.1:{self.port}/api/v1/auth/login", method="POST",
                                     data=json.dumps({"username": user, "password": password}).encode(),
                                     headers={"Content-Type": "application/json"})
        return json.loads(urllib.request.urlopen(req, timeout=3).read())["access_token"]

    def ws(self, path):
        return connect(f"ws://127.0.0.1:{self.port}{path}", open_timeout=3)

    def stop(self):
        self.server.should_exit = True
        self.thread.join(5)


def wait(cond, timeout=3.0):
    t = time.time()
    while time.time() - t < timeout:
        if cond():
            return time.time()
        time.sleep(0.002)
    return None


def drive(ws, seconds, vx=0.5):
    """Send frames at 20 Hz like the web client does; return the time of the last frame."""
    seq, end, last = 0, time.time() + seconds, time.time()
    while time.time() < end:
        ws.send(json.dumps({"seq": seq, "vx": vx, "wz": 0.0})); seq += 1; last = time.time()
        time.sleep(0.05)
    return last


def test_a_client_that_goes_silent_is_stopped_within_the_timeout():
    s = Server()
    try:
        ws = s.ws("/api/v1/teleop")
        ws.send(json.dumps({"type": "auth", "token": s.token("oscar", "operator-pass")}))
        assert json.loads(ws.recv(2))["type"] == "granted"
        last = drive(ws, 1.0)
        assert s.bridge.teleop[-1] == (0.5, 0.0) and (0.5, 0.0) in s.bridge.teleop, "it was driving"
        stopped_at = wait(lambda: s.bridge.teleop[-1] == (0.0, 0.0), 2.0)               # the socket stays open: no frames, no close
        assert stopped_at, "no zero was published"
        latency = stopped_at - last
        print(f"silence -> explicit zero after {latency * 1000:.0f} ms (timeout 300 ms)")
        assert latency < 0.5, latency
        stale = None
        for _ in range(30):                                                             # the client is told, too
            m = json.loads(ws.recv(2))
            if m["type"] == "stale":
                stale = m; break
        assert stale, "the client was not told that the robot stopped"
        ws.close()
    finally:
        s.stop()


def test_a_dead_connection_is_stopped_at_once():
    s = Server()
    try:
        ws = s.ws("/api/v1/teleop")
        ws.send(json.dumps({"type": "auth", "token": s.token("oscar", "operator-pass")}))
        json.loads(ws.recv(2))
        drive(ws, 0.5)
        n = len(s.bridge.teleop)
        t0 = time.time()
        ws.socket.close()                                                               # Wi-Fi gone: the TCP connection just dies
        stopped = wait(lambda: len(s.bridge.teleop) > n and s.bridge.teleop[-1] == (0.0, 0.0), 3.0)
        assert stopped, "no zero after the connection died"
        print(f"connection lost -> explicit zero after {(stopped - t0) * 1000:.0f} ms")
        assert stopped - t0 < 0.6
        assert wait(lambda: True) and s.server.config.app.state.lease.holder(time.monotonic()) is None, "the lease is free for the next driver"
    finally:
        s.stop()


def test_a_viewer_reads_the_state_while_an_operator_drives():
    s = Server()
    try:
        driver = s.ws("/api/v1/teleop")
        driver.send(json.dumps({"type": "auth", "token": s.token("oscar", "operator-pass")}))
        assert json.loads(driver.recv(2))["type"] == "granted"
        phone = s.ws("/api/v1/stream")
        phone.send(json.dumps({"type": "auth", "token": s.token("vera", "viewer-pass")}))
        assert json.loads(phone.recv(2))["type"] == "hello"
        holder = None
        for _ in range(40):
            m = json.loads(phone.recv(2))
            if m["type"] == "state" and m["data"]["control"]["holder"]:
                holder = m["data"]["control"]["holder"]; pose = m["data"]["pose"]; break
        assert holder and holder["user"] == "oscar" and pose["x"] == 1.0, "the phone sees who is driving and where the robot is"
        driver.close(); phone.close()
    finally:
        s.stop()


if __name__ == "__main__":
    failed = 0
    for name, fn in list(globals().items()):
        if name.startswith("test_") and callable(fn):
            try:
                fn(); print("ok  ", name)
            except Exception as exc:                                  # noqa: BLE001
                import traceback; failed += 1; print("FAIL", name, "->", repr(exc)[:400]); traceback.print_exc(limit=4)
    sys.exit(1 if failed else 0)
