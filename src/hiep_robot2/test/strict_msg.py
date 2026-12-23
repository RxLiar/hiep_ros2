"""Bản tin giả sinh từ file .msg thật, kiểm kiểu như lớp do rosidl sinh ra (rclpy ném AssertionError khi sai kiểu)."""
import os, re, types

MSG_DIR = os.path.join(os.path.dirname(os.path.abspath(__file__)), "..", "..", "agv_interfaces", "msg")
_INT = {"uint8": (0, 2**8 - 1), "int8": (-2**7, 2**7 - 1), "uint16": (0, 2**16 - 1), "int16": (-2**15, 2**15 - 1),
        "uint32": (0, 2**32 - 1), "int32": (-2**31, 2**31 - 1), "uint64": (0, 2**64 - 1), "int64": (-2**63, 2**63 - 1)}


def _check(t, v):
    m = re.fullmatch(r"(\w+)\[(\d*)\]", t)
    if m:
        return isinstance(v, (list, tuple, bytes, bytearray)) and (not m[2] or len(v) == int(m[2])) and all(_check(m[1], x) for x in v)
    if t == "bool": return isinstance(v, bool)
    if t == "string": return isinstance(v, str)
    if t in ("float32", "float64"): return isinstance(v, float)
    if t in _INT: return isinstance(v, int) and _INT[t][0] <= v <= _INT[t][1]
    return True


def _default(t):
    m = re.fullmatch(r"(\w+)\[(\d*)\]", t)
    if m: return [_default(m[1])] * int(m[2] or 0)
    return {"bool": False, "string": "", "float32": 0.0, "float64": 0.0}.get(t, 0 if t in _INT else types.SimpleNamespace(stamp=None))


def load(name):
    """Lớp bản tin, hoặc None nếu không có file .msg bên cạnh."""
    path = os.path.join(MSG_DIR, name + ".msg")
    if not os.path.exists(path):
        return None
    fields, consts = {}, {}
    for line in open(path, encoding="utf-8"):
        p = line.split("#")[0].strip()
        if not p: continue
        c = re.fullmatch(r"(\w+)\s+(\w+)\s*=\s*(.+)", p)
        if c: consts[c[2]] = c[3].strip('"\' ') if c[1] == "string" else int(c[3])
        else:
            w = p.split(); fields[w[1]] = w[0]

    def init(self):
        for f, t in fields.items(): object.__setattr__(self, f, _default(t))

    def setattr_(self, k, v):
        assert k in fields, f"{name} không có trường {k}"
        assert _check(fields[k], v), f"{name}.{k} ({fields[k]}) nhận {type(v).__name__} {v!r}"
        object.__setattr__(self, k, v)
    return type(name, (), {"__init__": init, "__setattr__": setattr_, **consts})
