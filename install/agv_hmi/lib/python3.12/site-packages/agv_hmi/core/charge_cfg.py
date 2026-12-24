"""charge_cfg.py - cấu hình "tự về sạc" phía HMI (thuần Python, không Qt/ROS) — 4.17.0.

Giá trị mặc định và quy tắc kiểm tra GIỐNG HỆT agv_executive/charge_core.py (executive là nơi quyết định thật;
HMI chỉ soạn cấu hình, kiểm tra sớm cho người dùng và gửi xuống qua /agv/charge/config).
"""
from __future__ import annotations

import math
import os
from typing import Any, Optional

MISSION_POLICIES = ("finish_waypoint", "finish_route")
RESUME_POLICIES = ("resume", "idle")
CONTACT_SOURCES = ("none", "sensor_mask", "pio_in")
E302_CRITICAL_PCT = 10.0

DEFAULTS: dict = {
    "enabled": True,
    "low_pct": 25.0,
    "emergency_pct": 12.0,
    "full_pct": 90.0,
    "mission_policy": "finish_waypoint",
    "resume_policy": "resume",
    "contact_source": "none",
    "contact_bit": 8,
    "contact_active_high": True,
    "charge_current_a": 0.5,
    "verify_timeout_s": 30.0,
    "lost_timeout_s": 10.0,
    "max_attempts": 3,
    "retry_s": 10.0,
    "hysteresis_pct": 3.0,
    "emergency_speed_pct": 50.0,
}


def _num(v: Any, default: float, lo: float, hi: float) -> float:
    try:
        f = float(v)
    except (TypeError, ValueError):
        return default
    if math.isnan(f):
        return default
    return max(lo, min(hi, f))


def _bool(v: Any, default: bool) -> bool:
    if isinstance(v, bool):
        return v
    if isinstance(v, (int, float)):
        return bool(v)
    if isinstance(v, str):
        s = v.strip().lower()
        if s in ("1", "true", "yes", "on"):
            return True
        if s in ("0", "false", "no", "off"):
            return False
    return default


def sanitize(d: Any, base: Optional[dict] = None) -> tuple[dict, list[str]]:
    """-> (cấu hình hợp lệ, danh sách cảnh báo 'mã: giải thích'). Không ném lỗi."""
    c = dict(DEFAULTS)
    if isinstance(base, dict):
        c.update({k: base[k] for k in DEFAULTS if k in base})
    warns: list[str] = []
    if not isinstance(d, dict):
        return c, ["config_not_dict"]
    c["enabled"] = _bool(d.get("enabled", c["enabled"]), c["enabled"])
    c["low_pct"] = _num(d.get("low_pct"), c["low_pct"], 5.0, 95.0)
    c["emergency_pct"] = _num(d.get("emergency_pct"), c["emergency_pct"], 3.0, 90.0)
    c["full_pct"] = _num(d.get("full_pct"), c["full_pct"], 20.0, 100.0)
    mp = str(d.get("mission_policy", c["mission_policy"]))
    c["mission_policy"] = mp if mp in MISSION_POLICIES else c["mission_policy"]
    rp = str(d.get("resume_policy", c["resume_policy"]))
    c["resume_policy"] = rp if rp in RESUME_POLICIES else c["resume_policy"]
    cs = str(d.get("contact_source", c["contact_source"]))
    c["contact_source"] = cs if cs in CONTACT_SOURCES else c["contact_source"]
    maxbit = 7 if c["contact_source"] == "pio_in" else 15
    try:
        c["contact_bit"] = max(0, min(maxbit, int(d.get("contact_bit", c["contact_bit"]))))
    except (TypeError, ValueError):
        pass
    c["contact_active_high"] = _bool(d.get("contact_active_high", c["contact_active_high"]), c["contact_active_high"])
    c["charge_current_a"] = _num(d.get("charge_current_a"), c["charge_current_a"], 0.05, 50.0)
    c["verify_timeout_s"] = _num(d.get("verify_timeout_s"), c["verify_timeout_s"], 3.0, 300.0)
    c["lost_timeout_s"] = _num(d.get("lost_timeout_s"), c["lost_timeout_s"], 1.0, 300.0)
    c["retry_s"] = _num(d.get("retry_s"), c["retry_s"], 1.0, 300.0)
    c["hysteresis_pct"] = _num(d.get("hysteresis_pct"), c["hysteresis_pct"], 0.0, 20.0)
    c["emergency_speed_pct"] = _num(d.get("emergency_speed_pct"), c["emergency_speed_pct"], 10.0, 100.0)
    try:
        c["max_attempts"] = max(1, min(10, int(d.get("max_attempts", c["max_attempts"]))))
    except (TypeError, ValueError):
        pass
    if c["emergency_pct"] >= c["low_pct"]:
        c["emergency_pct"] = max(3.0, c["low_pct"] - 5.0)
        warns.append("emergency_adjusted")
    if c["full_pct"] <= c["low_pct"] + 5.0:
        c["full_pct"] = min(100.0, c["low_pct"] + 15.0)
        warns.append("full_adjusted")
    if c["emergency_pct"] < E302_CRITICAL_PCT:
        warns.append("emergency_below_e302")
    return c, warns


def warning_code(w: str) -> str:
    """'emergency_below_e302: ...' (từ executive) hoặc mã trần -> mã."""
    return str(w).split(":", 1)[0].strip()


# ── trạm sạc gửi xuống robot ─────────────────────────────────────────────────
def charge_stations_payload(stations: list[dict], map_path: str = "") -> list[dict]:
    """Các trạm loại 'charge' của bản đồ đang dùng (trạm không gắn map thì dùng cho mọi map)."""
    from agv_hmi.core.stations import on_map
    out = []
    for s in stations or []:
        if not isinstance(s, dict) or s.get("kind") != "charge":
            continue
        try:
            item = {"id": str(s.get("id", "")), "name": str(s.get("name", "")),
                    "x": float(s["x"]), "y": float(s["y"]), "yaw": float(s.get("yaw", 0.0) or 0.0)}
        except (KeyError, TypeError, ValueError):
            continue
        if not on_map(s, map_path):
            continue
        out.append(item)
    return out


# ── mô tả trạng thái cho banner / ô trạng thái ───────────────────────────────
def describe(st: Optional[dict]) -> dict:
    """st: JSON /agv/charge/status. -> {visible, kind, key, args, buttons}. kind: ok|info|warn|error."""
    hide = {"visible": False, "kind": "none", "key": "", "args": (), "buttons": ()}
    if not isinstance(st, dict) or not st.get("enabled", True):
        return hide
    state, level = str(st.get("state", "NORMAL")), str(st.get("level", "ok"))
    pct = st.get("pct")
    p = "?" if pct is None else f"{pct:.0f}"
    cfg = st.get("cfg") if isinstance(st.get("cfg"), dict) else {}
    full = f"{float(cfg.get('full_pct', DEFAULTS['full_pct'])):g}"
    tgt = str(st.get("target") or "")

    def m(kind, key, *args, buttons=()):
        return {"visible": True, "kind": kind, "key": key, "args": tuple(args), "buttons": tuple(buttons)}

    if state == "PENDING":
        key = "bc_pending_wp" if cfg.get("mission_policy", "finish_waypoint") == "finish_waypoint" else "bc_pending_route"
        return m("warn", key, p, buttons=("cancel",))
    if state == "GOING":
        if st.get("emergency"):
            return m("error", "bc_going_emg", p, tgt or "?", buttons=("cancel",))
        if pct is not None and pct > float(cfg.get("low_pct", DEFAULTS["low_pct"])):      # 5.1: đi sạc theo lệnh tay, pin chưa yếu
            return m("info", "bc_going_manual", p, tgt or "?", buttons=("cancel",))
        return m("warn", "bc_going", p, tgt or "?", buttons=("cancel",))
    if state == "CHARGING":
        if st.get("contact_source", "none") != "none" and st.get("contact") is False and not st.get("charging"):
            return m("warn", "bc_charging_nocontact", p, full, buttons=("cancel",))
        return m("ok", "bc_charging", p, full, buttons=("cancel",))
    if state == "FAULT":
        return m("error", "bc_fault", p, buttons=("reset",))
    if state == "SUPPRESSED":
        if level == "ok":
            return hide
        return m("warn", "bc_suppressed", p, buttons=("reset",))
    blocked = str(st.get("blocked") or "")
    if blocked == "not_auto":
        return m("warn", "bc_blocked_not_auto", p)
    if blocked == "acs":                                          # 5.1: ACS đang điều phối
        return m("warn", "bc_blocked_acs", p)
    if blocked == "no_station":
        return m("error", "bc_blocked_no_station", p)
    if st.get("standalone_hold"):
        return m("info", "bc_hold", p)
    return hide


# ── hiển thị bit PLC khi đấu dây/cấu hình ────────────────────────────────────
def bits(mask: Optional[int], width: int) -> list[bool]:
    if mask is None:
        return [False] * width
    return [bool((int(mask) >> i) & 1) for i in range(width)]


def readiness(cfg: dict, st: Optional[dict], stations: list[dict], mode: str, authority: str = "") -> list[tuple[str, bool]]:
    """Xe có thật sự tự về sạc được không: [(mục, đạt)]. mục: enabled, station, executive, auto. st None = executive không chạy."""
    return [("enabled", bool(cfg.get("enabled"))), ("station", bool(stations)), ("executive", st is not None), ("auto", mode == "AUTO")]
