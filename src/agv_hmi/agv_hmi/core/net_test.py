"""Thử kết nối tới ACS: TCP, bắt tay TLS với chứng chỉ CA nếu bật, rồi chào bằng MQTT (5.5.3).

Trước 5.5.3 chỉ thử tới TLS, nên điền nhầm cổng màn hình ACS (8443) vẫn báo kết nối được."""
from __future__ import annotations

import os
import socket
import ssl
import time

from agv_hmi.ui.i18n import T


def _mqtt_hello(s, user: str, pwd: str) -> str:
    """Gửi CONNECT MQTT 3.1.1, chờ CONNACK. "" = được; "auth" = sai tài khoản; "busy" = từ chối vì lý do khác; "not_mqtt" = cổng không nói MQTT."""
    st = lambda t: len(t.encode()).to_bytes(2, "big") + t.encode()  # noqa: E731
    flags = 0x02 | (0x80 if user else 0) | (0x40 if user and pwd else 0)
    body = st("MQTT") + bytes([4, flags, 0, 10]) + st(f"hmi_test_{os.getpid()}") + (st(user) if user else b"") + (st(pwd) if user and pwd else b"")
    n, size = len(body), b""
    while True:
        n, d = divmod(n, 128); size += bytes([d | (0x80 if n else 0)])
        if not n:
            break
    try:
        s.sendall(b"\x10" + size + body)
        r = b""
        while len(r) < 4:
            part = s.recv(4 - len(r))
            if not part:
                break
            r += part
        if len(r) < 4 or r[0] != 0x20 or r[1] != 2:
            return "not_mqtt"
        if r[3] == 0:
            s.sendall(b"\xe0\x00")
            return ""
        return "auth" if r[3] in (4, 5) else "busy"
    except OSError:
        return "not_mqtt"


def try_link(host: str, port: int, tls: bool, ca: str = "", timeout: float = 4.0, user: str = "", pwd: str = "") -> tuple[bool, str]:
    def hello(sock) -> str:
        why = _mqtt_hello(sock, user, pwd)
        return {"": "", "auth": T("ACS từ chối: sai tài khoản hoặc mật khẩu MQTT"), "busy": T("ACS từ chối kết nối")}.get(
            why, T("Cổng {} không phải cổng nối xe. Dùng 8883 (có mã hoá) hoặc 1883; 8443 là cổng màn hình ACS.", port))
    t0 = time.monotonic()
    try:
        s = socket.create_connection((host, int(port)), timeout=timeout)
    except socket.gaierror:
        return False, T("Không tìm thấy máy tên {}", host)
    except (TimeoutError, socket.timeout):
        return False, T("{} không trả lời", f"{host}:{port}")
    except ConnectionRefusedError:
        return False, T("Tới được {} nhưng cổng {} đang đóng", host, port)
    except OSError as exc:
        return False, T("Không có đường mạng tới {} ({})", host, exc.strerror or exc)
    ms = (time.monotonic() - t0) * 1000
    with s:
        if not tls:
            bad = hello(s)
            if bad:
                return False, bad
            return True, T("Kết nối được, {:.0f} ms", ms)
        ca = os.path.expanduser(ca or "")
        if not os.path.isfile(ca):
            return False, T("Tới được máy ACS nhưng thiếu file chứng chỉ {}", ca)
        try:
            ctx = ssl.create_default_context(cafile=ca)
            with ctx.wrap_socket(s, server_hostname=host) as w:
                cert = w.getpeercert(); bad = hello(w)
        except ssl.SSLCertVerificationError as exc:
            if exc.verify_code in (62, 64):                      # 5.5.3: sai tên hoặc sai IP
                return False, T("Tới được máy ACS nhưng chứng chỉ không ghi {}. Trên app ACS: Máy chủ → Mạng và chứng chỉ, bấm Cấp lại.", host)
            return False, T("Chứng chỉ của ACS không khớp: {}", exc.verify_message)
        except (ssl.SSLError, OSError) as exc:
            return False, T("Cổng này không dùng mã hoá TLS ({})", exc.__class__.__name__)
        if bad:
            return False, bad
        days = int((ssl.cert_time_to_seconds(cert["notAfter"]) - time.time()) / 86400)
        return True, T("Kết nối được, {:.0f} ms. Chứng chỉ còn {} ngày", ms, days)
