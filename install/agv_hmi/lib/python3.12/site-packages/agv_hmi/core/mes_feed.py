"""Cổng cho MES đọc trạng thái xe (5.0), CHỈ ĐỌC. MES gửi lệnh vẫn đi qua ACS.

GET http://<ip xe>:<cổng>/api/v1/status  -> JSON trạng thái mới nhất
GET http://<ip xe>:<cổng>/api/v1/health  -> {"ok": true}
Mọi phương thức khác trả 405. Mặc định TẮT. Có thể giới hạn IP của MES và khoá truy cập (header X-Api-Key).
Chạy trong HMI: HMI tắt thì cổng này cũng tắt.
"""
from __future__ import annotations

import hmac
import ipaddress
import json
import threading
import time
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer

DEFAULTS = {"enabled": False, "port": 8088, "allow_ip": "", "api_key": "", "plant": "", "line": ""}


def normalize(d: dict | None) -> dict:
    o = {**DEFAULTS, **{k: v for k, v in (d or {}).items() if k in DEFAULTS}}
    o["enabled"] = bool(o["enabled"])
    try:
        o["port"] = max(1024, min(65535, int(o["port"])))
    except (TypeError, ValueError):
        o["port"] = DEFAULTS["port"]
    for k in ("allow_ip", "api_key", "plant", "line"):
        o[k] = str(o[k] or "").strip()[:80]
    return o


def ip_allowed(ip: str, rule: str) -> bool:
    """Rỗng = cho mọi máy trong mạng. Nhận một IP, một dải 10.0.1.0/24, hoặc nhiều mục cách nhau dấu phẩy."""
    if not rule:
        return True
    try:
        a = ipaddress.ip_address(ip.split("%")[0])
        a = getattr(a, "ipv4_mapped", None) or a
    except ValueError:
        return False
    for part in rule.split(","):
        try:
            if a in ipaddress.ip_network(part.strip(), strict=False):
                return True
        except ValueError:
            continue
    return False


class MesFeed:
    def __init__(self):
        self.cfg = normalize(None)
        self._data: dict = {}
        self._srv: ThreadingHTTPServer | None = None
        self.reads, self.last_read, self.last_ip, self.error = 0, 0.0, "", ""

    def update(self, data: dict):
        self._data = dict(data, plant=self.cfg["plant"], line=self.cfg["line"], updated_at=time.strftime("%Y-%m-%dT%H:%M:%S%z"))

    def running(self) -> bool:
        return self._srv is not None

    def configure(self, cfg: dict) -> bool:
        cfg = normalize(cfg)
        if cfg == self.cfg and self.running() == cfg["enabled"]:
            return True
        self.stop(); self.cfg, self.error = cfg, ""
        if not cfg["enabled"]:
            return True
        feed = self

        class H(BaseHTTPRequestHandler):
            server_version = "AMR"
            sys_version = ""

            def _send(self, code: int, obj: dict):
                b = json.dumps(obj, ensure_ascii=False).encode("utf-8")
                self.send_response(code); self.send_header("Content-Type", "application/json; charset=utf-8")
                self.send_header("Content-Length", str(len(b))); self.end_headers(); self.wfile.write(b)

            def do_GET(self):
                if not ip_allowed(self.client_address[0], feed.cfg["allow_ip"]):
                    return self._send(403, {"error": "ip"})
                if feed.cfg["api_key"] and not hmac.compare_digest(self.headers.get("X-Api-Key", "").encode(), feed.cfg["api_key"].encode()):
                    return self._send(401, {"error": "key"})
                p = self.path.split("?")[0].rstrip("/")
                if p == "/api/v1/health":
                    return self._send(200, {"ok": True})
                if p != "/api/v1/status":
                    return self._send(404, {"error": "path"})
                feed.reads += 1; feed.last_read, feed.last_ip = time.time(), self.client_address[0]
                self._send(200, feed._data)

            def _ro(self): self._send(405, {"error": "read only"})
            do_POST = do_PUT = do_DELETE = do_PATCH = _ro

            def log_message(self, *_a): pass

        try:
            self._srv = ThreadingHTTPServer(("0.0.0.0", cfg["port"]), H)
        except OSError as exc:
            self.error = str(exc); return False
        self._srv.daemon_threads = True
        threading.Thread(target=self._srv.serve_forever, kwargs={"poll_interval": 0.3}, daemon=True, name="mes_feed").start()
        return True

    def stop(self):
        s, self._srv = self._srv, None
        if s is not None:
            s.shutdown(); s.server_close()
