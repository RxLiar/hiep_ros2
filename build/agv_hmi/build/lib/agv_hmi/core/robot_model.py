"""robot_model.py (4.24.1) — cấu hình MODEL XE: thiết bị chuyển hàng + hướng chuyển hàng thực tế + docking mặc định.
Không phụ thuộc Qt (test được).

Lưu chung trong hồ sơ robot (``~/.agv_hmi/robot_profile.json``, mỗi profile = một model) dưới khoá ``"transfer"``:

  "transfer": {
    "devices": [                                  thiết bị chuyển hàng trên xe (tối đa 4 — khớp PLC mega2560)
      {"id": 1, "name": "BT1", "kind": "conveyor",
       "sides": ["left", "right"],                hướng chuyển hàng THỰC TẾ thiết bị làm được (hông trái/phải, đầu, đuôi)
       "plc": {"left":  {"receive": "receive", "send": "send"},     chế độ gửi PLC cho (phía, thao tác).
               "right": {"receive": "receive", "send": "send"}}}    Mặc định giữ nguyên như HMI cũ; nếu PLC chỉ hiểu
    ],                                                                CHIỀU LĂN thì đổi bên phải thành receive->send ...
    "dock": {"left":  {"approach": "reverse", "approach_dist_m": 1.0},   docking mặc định theo phía
             "right": {"approach": "reverse", "approach_dist_m": 1.0},
             "front": {"approach": "forward", "approach_dist_m": 0.8},
             "rear":  {"approach": "reverse", "approach_dist_m": 0.8}}
  }

Model mới (đổi kích thước, đổi hướng chuyển hàng) = profile mới; xuất/nhập file ``*.agvmodel.json`` để cài cho xe khác.
"""
from __future__ import annotations

import copy
import json
import re
import time
from agv_hmi.ui.i18n import T  # 4.26: chuỗi tiếng Việt -> bản dịch theo câu gốc

SIDES = ("left", "right", "front", "rear")


class _Sides(dict):
    """Tên phía theo ngôn ngữ đang chọn (5.0: trước đây dịch một lần lúc mở app nên đổi ngôn ngữ không theo)."""

    def __getitem__(self, k): return dict.__getitem__(self, k)()
    def get(self, k, d=None): return self[k] if k in self else d


SIDE_VI = _Sides(left=lambda: T("Hông trái"), right=lambda: T("Hông phải"), front=lambda: T("Đầu xe"), rear=lambda: T("Đuôi xe"))
OPS = ("receive", "send")
PLC_MODES = ("receive", "send")
FORMAT = "agv_model_v1"

DEFAULT_TRANSFER = {
    "devices": [
        {"id": 1, "name": "BT1", "kind": "conveyor", "sides": ["left", "right"],
         "plc": {"left": {"receive": "receive", "send": "send"}, "right": {"receive": "receive", "send": "send"}}},
        {"id": 2, "name": "BT2", "kind": "conveyor", "sides": ["left", "right"],
         "plc": {"left": {"receive": "receive", "send": "send"}, "right": {"receive": "receive", "send": "send"}}},
    ],
    "dock": {"left": {"approach": "reverse", "approach_dist_m": 1.0},
             "right": {"approach": "reverse", "approach_dist_m": 1.0},
             "front": {"approach": "forward", "approach_dist_m": 0.8},
             "rear": {"approach": "reverse", "approach_dist_m": 0.8}},
}
# mẫu để tạo model nhanh
PRESETS = {
    "side_2bt": (T("2 băng tải, chuyển hàng hai bên hông (xe hiện tại)"), DEFAULT_TRANSFER),
    "front_1bt": (T("1 băng tải, chuyển hàng phía đầu xe"), {
        "devices": [{"id": 1, "name": T("BT đầu"), "kind": "conveyor", "sides": ["front"],
                     "plc": {"front": {"receive": "receive", "send": "send"}}}],
        "dock": DEFAULT_TRANSFER["dock"]}),
    "rear_1bt": (T("1 băng tải, chuyển hàng phía đuôi xe"), {
        "devices": [{"id": 1, "name": T("BT đuôi"), "kind": "conveyor", "sides": ["rear"],
                     "plc": {"rear": {"receive": "receive", "send": "send"}}}],
        "dock": DEFAULT_TRANSFER["dock"]}),
    "front_rear_1bt": (T("1 băng tải dọc xe, nhận đầu / giao đuôi"), {
        "devices": [{"id": 1, "name": T("BT dọc"), "kind": "conveyor", "sides": ["front", "rear"],
                     "plc": {"front": {"receive": "receive", "send": "send"}, "rear": {"receive": "send", "send": "receive"}}}],
        "dock": DEFAULT_TRANSFER["dock"]}),
}


def _num(v, lo, hi, d):
    try:
        x = float(v)
        return d if x != x else max(lo, min(hi, x))
    except (TypeError, ValueError):
        return d


MAX_BELTS, MAX_SENSORS, MAX_PLC_SENSORS = 4, 6, 2          # firmware 0.7.0 đọc 2 cảm biến (A, B) mỗi băng tải
LAYOUTS = ("line", "side")                                 # các băng nối tiếp dọc thân xe | xếp cạnh nhau
DEF_SPEED = 75


def _flow(d: dict, sides: list) -> str:
    """5.0 hướng lăn: "y" = lăn sang hông xe, "x" = lăn dọc thân xe. Không ghi thì suy ra từ phía chuyển hàng."""
    if d.get("flow") in ("x", "y"):
        return d["flow"]
    return "x" if sides and all(s in ("front", "rear") for s in sides) else "y"


def _int(v, lo, hi, d):
    try:
        return max(lo, min(hi, int(v)))
    except (TypeError, ValueError):
        return d


def default_pins(did: int, n: int, total: int) -> list[str]:
    """Đầu vào X của từng cảm biến, từ đầu băng tới cuối băng. A = X(2k-2), B = X(2k-1) như firmware; cảm biến giữa dùng X4, X5
    (còn trống khi xe chỉ có 1-2 băng tải). "" = chưa đấu."""
    a, b = f"X{2 * did - 2}", f"X{2 * did - 1}"
    if n == 1:
        return [a]
    mid = [""] * (n - 2)
    if mid and total <= 2 and did <= 2:
        mid[0] = f"X{3 + did}"
    return [a, *mid, b]


def _pins(src, did: int, n: int, total: int) -> list[str]:
    if isinstance(src, list) and len(src) == n and all(isinstance(p, str) and (p == "" or re.fullmatch(r"X([0-9]|1[0-9]|2[0-3])", p)) for p in src):
        return list(src)
    return default_pins(did, n, total)


def sensors_from_mask(dev: dict, x_mask: int) -> list[bool | None]:
    """Trạng thái từng cảm biến của một băng theo mặt nạ đầu vào X của PLC; None = chưa đấu."""
    return [bool(x_mask >> int(p[1:]) & 1) if p else None for p in dev.get("pins", [])]


def belt_template(did: int, flow: str = "y") -> dict:
    sides = ["left", "right"] if flow == "y" else ["front", "rear"]
    plc = {s: {"receive": "receive", "send": "send"} for s in sides}
    if flow == "x":                                        # băng dọc: nhận ở đuôi là chạy ngược chiều với nhận ở đầu
        plc["rear"] = {"receive": "send", "send": "receive"}
    return {"id": did, "name": f"BT{did}", "kind": "conveyor", "sides": sides, "plc": plc, "flow": flow, "sensors": 3, "speed_pct": DEF_SPEED}


def set_belt_count(t: dict, n: int) -> dict:
    """Đổi số băng tải, giữ nguyên cấu hình các băng đang có."""
    t = normalize_transfer(t); n = max(1, min(MAX_BELTS, int(n)))
    by = {d["id"]: d for d in t["devices"]}
    flow = t["devices"][0]["flow"] if t["devices"] else "y"
    t["devices"] = [{k: v for k, v in (by.get(i) or belt_template(i, flow)).items() if k != "pins"} for i in range(1, n + 1)]
    return normalize_transfer(t)


def set_belt_flow(dev: dict, flow: str) -> dict:
    """Đổi hướng lăn dọc / ngang: phía chuyển hàng và chiều lệnh PLC đổi theo, tên / cảm biến / tốc độ giữ nguyên."""
    if dev.get("flow") == flow:
        return dev
    return dict(belt_template(dev["id"], flow), name=dev["name"], sensors=dev["sensors"], speed_pct=dev["speed_pct"])


def belt_speed(profile: dict | None, did: int) -> int:
    d = device(profile, did)
    return int((d or {}).get("speed_pct", DEF_SPEED))


def normalize_transfer(t) -> dict:
    base = copy.deepcopy(DEFAULT_TRANSFER)
    if not isinstance(t, dict):
        t = base
    devs, seen = [], set()
    for d in t.get("devices", base["devices"]) if isinstance(t.get("devices"), list) else base["devices"]:
        if not isinstance(d, dict):
            continue
        try:
            did = int(d.get("id"))
        except (TypeError, ValueError):
            continue
        if not 1 <= did <= 4 or did in seen:
            continue
        seen.add(did)
        sides = [s for s in d.get("sides", []) if s in SIDES] or ["left"]
        plc = {}
        for s in sides:
            src = (d.get("plc") or {}).get(s) or {}
            plc[s] = {op: (src.get(op) if src.get(op) in PLC_MODES else op) for op in OPS}
        devs.append({"id": did, "name": str(d.get("name") or f"BT{did}")[:24], "kind": "conveyor",
                     "sides": sides, "plc": plc, "flow": _flow(d, sides), "sensors": _int(d.get("sensors"), 1, MAX_SENSORS, 3),
                     "speed_pct": _int(d.get("speed_pct"), 10, 100, DEF_SPEED)})
    devs.sort(key=lambda d: d["id"])
    src_pins = {d.get("id"): d.get("pins") for d in t.get("devices") or [] if isinstance(d, dict)}
    for d in devs:
        d["pins"] = _pins(src_pins.get(d["id"]), d["id"], d["sensors"], max(x["id"] for x in devs))
    dock = {}
    src_dock = t.get("dock") if isinstance(t.get("dock"), dict) else {}
    for s in SIDES:
        ds = src_dock.get(s) if isinstance(src_dock.get(s), dict) else {}
        must = {"front": "forward", "rear": "reverse"}.get(s)
        appr = must or (ds.get("approach") if ds.get("approach") in ("reverse", "forward") else base["dock"][s]["approach"])
        dock[s] = {"approach": appr,
                   "approach_dist_m": round(_num(ds.get("approach_dist_m"), 0.2, 5.0, base["dock"][s]["approach_dist_m"]), 3)}
    return {"devices": devs, "dock": dock, "layout": t.get("layout") if t.get("layout") in LAYOUTS else "line"}


def transfer_of(profile: dict | None) -> dict:
    return normalize_transfer((profile or {}).get("transfer"))


def devices(profile: dict | None) -> list[dict]:
    return transfer_of(profile)["devices"]


def device(profile: dict | None, did: int) -> dict | None:
    return next((d for d in devices(profile) if d["id"] == int(did)), None)


def allowed_sides(profile: dict | None, ids) -> list[str]:
    """Các phía mà TẤT CẢ thiết bị được chọn đều làm được (theo thứ tự SIDES)."""
    devs = [device(profile, i) for i in ids]
    devs = [d for d in devs if d]
    if not devs:
        return []
    return [s for s in SIDES if all(s in d["sides"] for d in devs)]


def plc_mode(profile: dict | None, did: int, side: str, op: str) -> str:
    d = device(profile, did)
    if d is None or side not in d["plc"]:
        return op
    return d["plc"][side].get(op, op)


def dock_defaults(profile: dict | None, side: str) -> dict:
    t = transfer_of(profile)
    ds = t["dock"].get(side) or {"approach": "reverse", "approach_dist_m": 1.0}
    return {"side": side, **ds}


def resolve_conveyor_task(profile: dict | None, task: dict) -> dict:
    """Task băng tải (HMI) -> thêm chế độ PLC theo model: conveyor_mode (thiết bị đầu tiên) và conveyor_mode_by_id
    (khi các thiết bị lăn khác chiều). Giữ nguyên task cũ không có 'side' (tương thích)."""
    side, op = task.get("side"), task.get("operation") or task.get("conveyor_mode", "receive")
    if side not in SIDES:
        return task
    ids = [int(i) for i in task.get("conveyor_ids", [1])]
    by_id = {str(i): plc_mode(profile, i, side, op) for i in ids}
    out = dict(task, operation=op)
    out["conveyor_mode"] = by_id[str(ids[0])] if ids else op
    if len(set(by_id.values())) > 1:
        out["conveyor_mode_by_id"] = by_id
    else:
        out.pop("conveyor_mode_by_id", None)
    return out


# ------------------------------------------------------------------------------------------------ xuất / nhập
def export_model(profile: dict, hmi_version: str = "") -> str:
    data = {"format": FORMAT, "exported_at": time.strftime("%Y-%m-%dT%H:%M:%S"), "hmi_version": hmi_version,
            "model": profile.get("name", ""), "profile": dict(profile, transfer=transfer_of(profile))}
    return json.dumps(data, ensure_ascii=False, indent=1)


def import_model(text: str, normalize_profile=None) -> dict:
    try:
        data = json.loads(text)
    except ValueError as exc:
        raise ValueError(T("không đọc được file model: {}", exc)) from exc
    if not isinstance(data, dict) or data.get("format") != FORMAT or not isinstance(data.get("profile"), dict):
        raise ValueError(T("không phải file model AGV (agv_model_v1)"))
    prof = data["profile"]
    if normalize_profile is not None:
        prof = normalize_profile(prof)
    prof["transfer"] = transfer_of(data["profile"])
    return prof
