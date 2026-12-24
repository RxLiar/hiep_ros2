"""Tài khoản HMI 5.0: vận hành (không mật khẩu), kỹ sư, nâng cao. Mật khẩu lưu dạng băm có muối (PBKDF2) trong ~/.agv_hmi/accounts.json.

Mức quyền: operator < engineer < expert. Mã cũ chỉ biết "operator" / "engineer", nên ``ui_role()`` trả "engineer" cho cả kỹ sư và nâng cao.
"""
from __future__ import annotations

import hashlib
import hmac
import json
import os
import re
import time

FILE = os.path.expanduser("~/.agv_hmi/accounts.json")
LEVELS = ("operator", "engineer", "expert")
ITER = 120_000
MIN_LEN = 4
# tài khoản có sẵn khi chưa có file; bắt buộc đổi mật khẩu trước khi giao xe (HMI nhắc trong Cài đặt -> Tài khoản)
_DEFAULTS = {
    "admin": {"level": "engineer", "salt": "7462642d6876352d61646d696e", "hash": "dedfec26d6e94794c4f89673764a1ed0a43d7e8f316186d50f62e6a6233d376a"},
    "amr": {"level": "expert", "salt": "7462642d6876352d616d72", "hash": "6cb7d2e25bb1a7c27ad134c4882fc5ebf892c205d157324f4eb699186405f4cc"},
}
_fail: dict[str, tuple[int, float]] = {}


def _digest(pw: str, salt: str) -> str:
    return hashlib.pbkdf2_hmac("sha256", pw.encode("utf-8"), bytes.fromhex(salt), ITER).hex()


def load() -> dict:
    try:
        with open(FILE, encoding="utf-8") as f:
            d = json.load(f)
        if isinstance(d, dict) and d:
            return {str(k): v for k, v in d.items() if isinstance(v, dict) and v.get("level") in LEVELS and v.get("hash")}
    except (OSError, ValueError):
        pass
    return {k: dict(v) for k, v in _DEFAULTS.items()}


def save(d: dict) -> None:
    os.makedirs(os.path.dirname(FILE), exist_ok=True)
    tmp = FILE + ".tmp"
    fd = os.open(tmp, os.O_WRONLY | os.O_CREAT | os.O_TRUNC, 0o600)
    with os.fdopen(fd, "w", encoding="utf-8") as f:
        json.dump(d, f, indent=1)
    os.replace(tmp, FILE)


def check(user: str, pw: str) -> str | None:
    """Đúng -> mức quyền; sai -> None."""
    a = load().get(user.strip().lower())
    ok = hmac.compare_digest(_digest(pw, (a or {}).get("salt") or "00"), (a or {}).get("hash") or "")
    return a["level"] if a and ok else None


def wait_s(user: str, now: float | None = None) -> float:
    """Sai 5 lần liền thì chờ 30 giây."""
    n, t = _fail.get(user.strip().lower(), (0, 0.0))
    return max(0.0, t + 30.0 - (time.monotonic() if now is None else now)) if n >= 5 else 0.0


def login(user: str, pw: str) -> str | None:
    key = user.strip().lower()
    if wait_s(key) > 0:
        return None
    lv = check(key, pw)
    if lv:
        _fail.pop(key, None)
    else:
        n, t = _fail.get(key, (0, 0.0))
        _fail[key] = ((n % 5) + 1, time.monotonic())
    return lv


def set_password(user: str, pw: str, level: str | None = None) -> None:
    user = user.strip().lower()
    if not re.fullmatch(r"[a-z0-9_.-]{2,24}", user):
        raise ValueError("user")
    if len(pw) < MIN_LEN:
        raise ValueError("short")
    d = load()
    lv = level or (d.get(user) or {}).get("level")
    if lv not in LEVELS[1:]:
        raise ValueError("level")
    salt = os.urandom(16).hex()
    d[user] = {"level": lv, "salt": salt, "hash": _digest(pw, salt)}
    save(d)


def remove(user: str) -> None:
    """Luôn giữ ít nhất một tài khoản nâng cao để không tự khoá mình."""
    d = load(); a = d.get(user)
    if not a:
        return
    if a["level"] == "expert" and sum(x["level"] == "expert" for x in d.values()) <= 1:
        raise ValueError("last")
    d.pop(user); save(d)


def is_default(user: str) -> bool:
    a = load().get(user)
    return bool(a) and a.get("hash") == _DEFAULTS.get(user, {}).get("hash")


def ui_role(level: str) -> str:
    return "operator" if level == "operator" else "engineer"
