"""Thử kết nối tới ACS (TCP, và bắt tay TLS với chứng chỉ CA nếu bật)."""
from __future__ import annotations

import os
import socket
import ssl
import time

from agv_hmi.ui.i18n import T


def try_link(host: str, port: int, tls: bool, ca: str = "", timeout: float = 4.0) -> tuple[bool, str]:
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
            return True, T("Kết nối được, {:.0f} ms", ms)
        ca = os.path.expanduser(ca or "")
        if not os.path.isfile(ca):
            return False, T("Tới được máy ACS nhưng thiếu file chứng chỉ {}", ca)
        try:
            ctx = ssl.create_default_context(cafile=ca)
            with ctx.wrap_socket(s, server_hostname=host) as w:
                cert = w.getpeercert()
        except ssl.SSLCertVerificationError as exc:
            return False, T("Chứng chỉ của ACS không khớp: {}", exc.verify_message)
        except (ssl.SSLError, OSError) as exc:
            return False, T("Cổng này không dùng mã hoá TLS ({})", exc.__class__.__name__)
        days = int((ssl.cert_time_to_seconds(cert["notAfter"]) - time.time()) / 86400)
        return True, T("Kết nối được, {:.0f} ms. Chứng chỉ còn {} ngày", ms, days)
