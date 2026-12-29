"""Mã kiểm tra dữ liệu của bản tin ACS <-> robot (5.5.4). Bản này và acs_core/msg_check.py phải GIỐNG HỆT nhau (có test so).

checksum = SHA-256 của nội dung JSON chuẩn hoá (khoá xếp thứ tự, không khoảng trắng) không tính chính trường checksum.
TLS đã bảo vệ trên đường truyền; mã này bắt thêm lỗi ở broker, cầu nối, phần mềm hai đầu.
"""
from __future__ import annotations

import hashlib
import json
from typing import Any, Optional

KEY = "checksum"


def digest(msg: dict[str, Any]) -> str:
    body = json.dumps({k: v for k, v in msg.items() if k != KEY}, ensure_ascii=False, sort_keys=True, separators=(",", ":"))
    return hashlib.sha256(body.encode("utf-8")).hexdigest()


def seal(msg: dict[str, Any]) -> dict[str, Any]:
    """Thêm checksum (trả về object mới, đã qua một vòng JSON để hai đầu cùng một dạng số)."""
    m = json.loads(json.dumps(msg, ensure_ascii=False))
    m[KEY] = digest(m)
    return m


def verify(msg: dict[str, Any]) -> Optional[bool]:
    """True = khớp, False = hỏng, None = bên gửi là bản cũ, không kèm checksum."""
    if KEY not in msg:
        return None
    return msg[KEY] == digest(msg)


def seal_text(text: str) -> str:
    """Đóng checksum cho một bản tin JSON dạng chữ. Không phải object JSON (hoặc rỗng = xoá retained) thì giữ nguyên."""
    try:
        d = json.loads(text) if text else None
    except ValueError:
        return text
    return json.dumps(seal(d), ensure_ascii=False, separators=(",", ":")) if isinstance(d, dict) else text


def broken(text: str) -> bool:
    """True khi bản tin có checksum mà không khớp."""
    try:
        d = json.loads(text) if text else None
    except ValueError:
        return False
    return isinstance(d, dict) and verify(d) is False
