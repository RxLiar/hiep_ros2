"""map_match.py (5.5.5) — hai tệp bản đồ có cùng nội dung không, và /map đang phát là tệp nào. Không phụ thuộc Qt / ROS.

map_server của Nav2 KHÔNG cập nhật tham số yaml_filename khi bản đồ được đổi bằng service load_map (đi thang máy), nên hỏi tham số
thì vẫn ra bản đồ tầng cũ. Chỉ nội dung /map mới cho biết xe đang ở bản đồ nào.
"""
from __future__ import annotations

import os
from typing import Iterable, Optional

import numpy as np
import yaml

_sig: dict[str, tuple] = {}


def _pgm(path: str):
    """Ảnh P5 -> mảng (cao, rộng), hàng 0 ở trên cùng."""
    with open(path, "rb") as f:
        raw = f.read()
    tok, i = [], 0
    while len(tok) < 4:
        while raw[i:i + 1].isspace():
            i += 1
        if raw[i:i + 1] == b"#":
            i = raw.index(b"\n", i); continue
        j = i
        while not raw[j:j + 1].isspace():
            j += 1
        tok.append(raw[i:j]); i = j
    if tok[0] != b"P5" or int(tok[3]) > 255:
        raise ValueError("PGM: P5 8 bit")
    w, h = int(tok[1]), int(tok[2])
    return np.frombuffer(raw, np.uint8, w * h, i + 1).reshape(h, w)


def signature(yaml_path: str) -> Optional[tuple]:
    """(rộng, cao, độ phân giải, gốc x, gốc y, lưới vật cản) theo cách map_server đọc. None nếu tệp hỏng."""
    p = os.path.realpath(os.path.expanduser(str(yaml_path or "")))
    try:
        key = f"{p}|{os.path.getmtime(p)}"
        if key in _sig:
            return _sig[key]
        with open(p, encoding="utf-8") as f:
            m = yaml.safe_load(f) or {}
        img = str(m["image"]); img = img if os.path.isabs(img) else os.path.join(os.path.dirname(p), img)
        a = _pgm(img); neg = int(m.get("negate", 0) or 0)
        occ = (a if neg else 255 - a.astype(np.int16)) / 255.0 > float(m.get("occupied_thresh", 0.65))
        o = m.get("origin") or [0, 0, 0]
        s = (a.shape[1], a.shape[0], float(m.get("resolution", 0.05)), float(o[0]), float(o[1]), np.packbits(occ[::-1]))
    except (OSError, ValueError, KeyError, IndexError, TypeError, yaml.YAMLError):
        return None
    if len(_sig) > 60:
        _sig.clear()
    _sig[key] = s
    return s


def of_grid(w: int, h: int, res: float, ox: float, oy: float, data) -> tuple:
    return (int(w), int(h), float(res), float(ox), float(oy), np.packbits(np.asarray(data, dtype=np.int16).reshape(int(h), int(w)) >= 100))


def equal(a: Optional[tuple], b: Optional[tuple]) -> bool:
    return a is not None and b is not None and a[:2] == b[:2] and all(abs(x - y) < 1e-3 for x, y in zip(a[2:5], b[2:5])) and np.array_equal(a[5], b[5])


def same_file(a: str, b: str) -> bool:
    """Hai đường dẫn, một bản đồ: cùng tệp, hoặc bản gốc và bản trong kho Fleet."""
    if not a or not b:
        return False
    a, b = (os.path.realpath(os.path.expanduser(str(x))) for x in (a, b))
    return a == b or equal(signature(a), signature(b))


def find(grid: tuple, paths: Iterable[str]) -> str:
    """Tệp đầu tiên trong paths khớp với /map đang phát; "" nếu không có (đang quét bản đồ, tệp đã xoá)."""
    return next((p for p in paths if p and equal(grid, signature(p))), "")
