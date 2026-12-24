"""motion_profiles.py (4.27.0) — hồ sơ tăng / giảm tốc theo loại hàng. Không phụ thuộc Qt/ROS (test được).

File ``~/.agv_hmi/motion_profile.json`` (HMI ghi; safety_monitor trên robot đọc khi khởi động, sau đó nhận qua
topic latched ``/motion_profile``):

  {"version": 1, "active": "empty",
   "profiles": [{"id": "empty", "name": "Không tải", "accel_mps2": 0.3, "decel_mps2": 0.3,
                 "angular_accel_rps2": 1.0, "accel_coef": 0.0, "accel_ramp_s": 1.0,
                 "decel_coef": 0.0, "decel_ramp_s": 1.0}, ...]}

Một hồ sơ được dùng ở hai nơi:
  - Nav2 velocity_smoother: max_accel / max_decel = gia tốc MAX của hồ sơ (qua SpeedController, như 4.26.1);
  - safety_monitor (motion_shaper): đường cong tăng dần theo hệ số (accel_coef / decel_coef) cho MỌI lệnh
    /cmd_vel (Nav2, joystick, executive). Giảm tốc giữ max tới khi dừng.
Trần gia tốc = agv_config (motion.*) như 4.26.1. Hệ số 0..1, thời gian tăng dần 0.1..5 s.
"""
from __future__ import annotations

import json
import os
import re
import time

from agv_hmi.ui.i18n import T

PROFILE_FILE = os.path.expanduser("~/.agv_hmi/motion_profile.json")
NUM_FIELDS = ("accel_mps2", "decel_mps2", "angular_accel_rps2", "accel_coef", "accel_ramp_s",
              "decel_coef", "decel_ramp_s")
COEF_RANGE = (0.0, 1.0)
RAMP_RANGE = (0.1, 5.0)
LOWER = {"accel_mps2": 0.05, "decel_mps2": 0.05, "angular_accel_rps2": 0.1}
MAX_PROFILES = 12


def _f(v, d):
    try:
        x = float(v)
        return d if x != x else x
    except (TypeError, ValueError):
        return d


def _clamp(v, lo, hi):
    return max(lo, min(hi, v))


def default_store(limits: dict) -> dict:
    """3 hồ sơ khởi đầu, nằm trong giới hạn agv_config. Giá trị THẬN TRỌNG — phải thử trên xe với hàng thật."""
    a, d, al = limits.get("accel_mps2", 0.3), limits.get("decel_mps2", 0.3), limits.get("angular_accel_rps2", 1.0)
    prof = [
        {"id": "empty", "name": T("Không tải"), "accel_mps2": a, "decel_mps2": d, "angular_accel_rps2": al,
         "accel_coef": 0.0, "accel_ramp_s": 1.0, "decel_coef": 0.0, "decel_ramp_s": 1.0},
        {"id": "light", "name": T("Hàng nhẹ"), "accel_mps2": a, "decel_mps2": d, "angular_accel_rps2": al,
         "accel_coef": 0.3, "accel_ramp_s": 1.0, "decel_coef": 0.3, "decel_ramp_s": 1.0},
        {"id": "tall", "name": T("Hàng cao / dễ đổ"), "accel_mps2": round(a * 0.7, 2), "decel_mps2": d,
         "angular_accel_rps2": round(al * 0.6, 2),
         "accel_coef": 0.7, "accel_ramp_s": 1.5, "decel_coef": 0.6, "decel_ramp_s": 1.2},
    ]
    return {"version": 1, "active": "empty", "profiles": [normalize(p, limits)[0] for p in prof]}


def normalize(p, limits: dict) -> tuple[dict, list[str]]:
    """Kẹp một hồ sơ vào giới hạn. Trả (hồ sơ, ghi chú đã kẹp)."""
    src = p if isinstance(p, dict) else {}
    notes = []
    out = {"id": str(src.get("id") or "") or "p", "name": str(src.get("name") or "").strip()[:40] or "—"}
    for k in NUM_FIELDS:
        if k in LOWER:
            lo, hi, d = LOWER[k], max(LOWER[k], float(limits.get(k, 0.3 if k != "angular_accel_rps2" else 1.0))), None
            d = hi
        elif k.endswith("_coef"):
            (lo, hi), d = COEF_RANGE, 0.0
        else:
            (lo, hi), d = RAMP_RANGE, 1.0
        v = _f(src.get(k), d)
        c = round(_clamp(v, lo, hi), 3)
        if abs(c - v) > 1e-9 and k in src:
            notes.append(T("{} {:.2f} -> {:.2f} (giới hạn {:.2f}..{:.2f})", k, v, c, lo, hi))
        out[k] = c
    return out, notes


def load(limits: dict, path: str | None = None) -> dict:
    """Luôn trả một kho hợp lệ (chưa có file -> 3 hồ sơ mặc định)."""
    path = path or PROFILE_FILE
    try:
        with open(path, encoding="utf-8") as fh:
            d = json.load(fh)
    except (OSError, ValueError):
        d = None
    if not isinstance(d, dict) or not isinstance(d.get("profiles"), list) or not d["profiles"]:
        return default_store(limits)
    profs, seen = [], set()
    for p in d["profiles"][:MAX_PROFILES]:
        q, _ = normalize(p, limits)
        if q["id"] in seen:
            continue
        seen.add(q["id"])
        profs.append(q)
    active = d.get("active") if d.get("active") in seen else profs[0]["id"]
    return {"version": 1, "active": active, "profiles": profs}


def save(store: dict, path: str | None = None) -> None:
    path = path or PROFILE_FILE
    os.makedirs(os.path.dirname(path), exist_ok=True)
    data = dict(store, saved_at=time.strftime("%Y-%m-%dT%H:%M:%S"))
    tmp = path + ".tmp"
    with open(tmp, "w", encoding="utf-8") as fh:
        json.dump(data, fh, ensure_ascii=False, indent=1)
    os.replace(tmp, path)


def get(store: dict, pid: str) -> dict | None:
    return next((p for p in store["profiles"] if p["id"] == pid), None)


def active(store: dict) -> dict:
    return get(store, store["active"]) or store["profiles"][0]


def new_id(store: dict, name: str) -> str:
    base = re.sub(r"[^a-z0-9]+", "_", name.lower()).strip("_")[:16] or "p"
    ids, i, pid = {p["id"] for p in store["profiles"]}, 2, base
    while pid in ids:
        pid, i = f"{base}_{i}", i + 1
    return pid


def upsert(store: dict, prof: dict, limits: dict) -> tuple[dict, list[str]]:
    q, notes = normalize(prof, limits)
    for i, p in enumerate(store["profiles"]):
        if p["id"] == q["id"]:
            store["profiles"][i] = q
            return q, notes
    if len(store["profiles"]) >= MAX_PROFILES:
        raise ValueError(T("Tối đa {} hồ sơ.", MAX_PROFILES))
    store["profiles"].append(q)
    return q, notes


def remove(store: dict, pid: str) -> None:
    if len(store["profiles"]) <= 1:
        raise ValueError(T("Phải còn ít nhất 1 hồ sơ."))
    store["profiles"] = [p for p in store["profiles"] if p["id"] != pid]
    if store["active"] == pid:
        store["active"] = store["profiles"][0]["id"]


def robot_payload(prof: dict) -> str:
    """JSON cho topic /motion_profile (safety_monitor -> motion_shaper)."""
    return json.dumps({k: prof[k] for k in ("id", "name", *NUM_FIELDS)}, ensure_ascii=False)


def speed_fields(prof: dict) -> dict:
    """Phần đẩy vào Nav2 velocity_smoother (qua SpeedController / speed_config)."""
    return {"accel_mps2": prof["accel_mps2"], "decel_mps2": prof["decel_mps2"],
            "angular_accel_rps2": prof["angular_accel_rps2"]}


# --------------------------------------------------------------------------- xem trước (cùng công thức motion_shaper)
def accel_at(a_max: float, coef: float, ramp_s: float, t: float) -> float:
    return 0.0 if a_max <= 0 else a_max * min(1.0, (1.0 - coef) + (t / ramp_s if ramp_s > 0 else 1.0))


def curve(v0: float, v1: float, a_max: float, coef: float, ramp_s: float, dt: float = 0.01) -> list[tuple[float, float]]:
    """Điểm (t, v) từ v0 tới v1 (tăng hoặc giảm), để vẽ và tính thời gian / quãng."""
    pts, v, t = [(0.0, v0)], v0, 0.0
    sgn = 1.0 if v1 > v0 else -1.0
    if a_max <= 0:
        return [(0.0, v0), (0.0, v1)]
    while (v1 - v) * sgn > 1e-9 and t < 60.0:
        a = accel_at(a_max, coef, ramp_s, t)
        v = v + sgn * min(a * dt, abs(v1 - v))
        t += dt
        pts.append((t, v))
    return pts


def time_dist(pts: list[tuple[float, float]]) -> tuple[float, float]:
    s = sum((pts[i][1] + pts[i + 1][1]) / 2 * (pts[i + 1][0] - pts[i][0]) for i in range(len(pts) - 1))
    return pts[-1][0], abs(s)


def preview(prof: dict, vmax: float) -> dict:
    up = curve(0.0, vmax, prof["accel_mps2"], prof["accel_coef"], prof["accel_ramp_s"])
    dn = curve(vmax, 0.0, prof["decel_mps2"], prof["decel_coef"], prof["decel_ramp_s"])
    dn0 = curve(vmax, 0.0, prof["decel_mps2"], 0.0, 1.0)
    (tu, su), (td, sd), (_, sd0) = time_dist(up), time_dist(dn), time_dist(dn0)
    return {"vmax": vmax, "up": up, "down": dn, "down_hard": dn0, "t_up": tu, "s_up": su,
            "t_down": td, "s_down": sd, "s_extra": max(0.0, sd - sd0)}


_DEFAULT_NAMES = {"empty": lambda: T("Không tải"), "light": lambda: T("Hàng nhẹ"), "tall": lambda: T("Hàng cao / dễ đổ")}


def label(p: dict) -> str:
    """Tên để hiện: ba hồ sơ có sẵn theo ngôn ngữ đang chọn, tên do người dùng đặt giữ nguyên."""
    from agv_hmi.ui.i18n_src import SRC
    f = _DEFAULT_NAMES.get(p.get("id", ""))
    if f is None:
        return p["name"]
    now = f(); vi = now.src[1]
    return now if p["name"] in {vi, *SRC.get(vi, {}).values()} else p["name"]
