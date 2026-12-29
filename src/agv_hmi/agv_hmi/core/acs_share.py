"""acs_share.py (5.5.4) — bản đồ và lộ trình của xe đã lên ACS tới đâu. Thuần Python.

Nguồn: bản tin /agv/acs/share_status của cầu MQTT (agv_comm_mqtt). ACS trước 5.5.4 không báo lại (known / routes = None).
"""
from __future__ import annotations

import hashlib
import json
import os
from pathlib import Path

from agv_hmi.core import acs_graph as AG
from agv_hmi.core import stations as ST
from agv_hmi.ui.i18n import T

SENT_FILE = "~/.agv_hmi/acs_sent.json"          # {route_id: mã nội dung lúc gửi} để biết đã sửa sau khi gửi


def _file() -> Path:
    return Path(os.path.expanduser(SENT_FILE))


def proposal(route: dict, base_version: int = 0) -> dict:
    """Đề xuất gửi ACS cho một lộ trình đã lưu (kèm trạm sạc, điểm chờ của cùng bản đồ). ValueError nếu chưa đủ."""
    mp = str(route.get("map_path") or "")
    return AG.build_proposal(str(route.get("map_id") or ""), route.get("waypoints") or [], route_name=str(route.get("name") or ""), route_id=str(route.get("id") or ""),
                             stations=[s for s in ST.load() if ST.on_map(s, mp)], base_version=base_version, map_checksum=str(route.get("map_checksum") or ""))


def digest(prop: dict) -> str:
    v = [{k: x for k, x in w.items() if k not in ("acs_node",)} for w in prop["visits"]]
    return hashlib.sha256(json.dumps([prop["map_id"], prop["route"]["name"], v, prop["stations"]], sort_keys=True).encode()).hexdigest()[:20]


def sent() -> dict:
    d = AG._read(_file(), {})
    return d if isinstance(d, dict) else {}


def remember(route_id: str, code: str) -> None:
    d = sent(); d[route_id] = code
    try:
        _file().parent.mkdir(parents=True, exist_ok=True)
        tmp = _file().with_suffix(".tmp"); tmp.write_text(json.dumps(d), encoding="utf-8"); os.replace(tmp, _file())
    except OSError as exc:
        print(f"[ACS] không ghi được {SENT_FILE}: {exc}")


def link(st: dict | None, on: bool) -> tuple[str, str, str]:
    """(nhãn, màu, câu giải thích)"""
    if st and st.get("connected"):
        return T("Đã kết nối"), "ok", ""
    if not on:
        return T("Chưa bật"), "off", T("Bật ở Cài đặt, mục Mạng & kết nối. Xe vẫn nhớ những gì vừa gửi, có kết nối là tự gửi.")
    return T("Chưa nối được"), "warn", T("Xe vẫn nhớ những gì vừa gửi, có kết nối là tự gửi.")


def map_state(st: dict | None, map_id: str) -> tuple[str, str, str]:
    m = (st or {}).get("maps") or {}
    if not map_id:
        return T("Chưa gửi"), "off", ""
    known = m.get("known")
    k = (known or {}).get(map_id) or {}
    up = m.get("upload") or {}
    if up.get("map_id") == map_id:
        return T("Đang gửi {}%", up.get("percent", 0)), "info", ""
    if (st or {}).get("connected") and "maps" in st and st["maps"] is None:
        return T("Không gửi được"), "stop", T("Xe chưa có gói agv_fleet nên không gửi được bản đồ. Build lại toàn bộ workspace.")
    if (st or {}).get("connected") and known is None:
        return T("Không rõ"), "warn", T("Máy chủ ACS là bản cũ hơn 5.5.4 nên không báo lại. Cập nhật ACS.")
    if map_id in (m.get("pending") or []) or (k.get("shared") and not k.get("have")):
        return T("Đang gửi") if (st or {}).get("connected") else T("Chờ gửi"), "info", ""
    if k.get("have"):
        if k.get("floor"):
            return T("ACS đã lưu"), "ok", T("Đang ở {} trên ACS.", k["floor"])
        return T("ACS đã lưu"), "ok", T("Trên ACS, gắn bản đồ vào tầng ở màn Giám sát.")
    return T("Chưa gửi"), "off", ""


def route_state(st: dict | None, route: dict) -> tuple[str, str, str]:
    rid, name, mid = str(route.get("id") or ""), str(route.get("name") or ""), str(route.get("map_id") or "")
    same = lambda r: r.get("map_id") == mid and (r.get("route_id") == rid if r.get("route_id") else r.get("route_name") == name)     # noqa: E731
    if any(same(r) for r in (st or {}).get("outbox") or []):
        return T("Chờ gửi") if not (st or {}).get("connected") else T("Đang gửi"), "info", ""
    r = next((r for r in (st or {}).get("routes") or [] if same(r)), None)
    if r is None:
        return T("Chưa gửi"), "off", ""
    code = sent().get(rid)
    if code:
        try:
            if digest(proposal(route)) != code:
                return T("Đã sửa, chưa gửi lại"), "warn", T("ACS vẫn giữ bản gửi lần trước.")
        except ValueError:
            pass
    why = ". ".join(r.get("issues") or [])
    return {"published": (T("ACS đang dùng"), "ok", ""),
            "merged": (T("Chờ ACS duyệt"), "warn", T("Trên ACS: Cài đặt, Làn đường, xem rồi bấm Phát hành.")),
            "needs_review": (T("Chờ ACS duyệt"), "warn", why or T("Trên ACS: Cài đặt, Làn đường, xem rồi bấm Phát hành.")),
            "rejected": (T("ACS không nhận"), "stop", why)}.get(r.get("status"), (T("ACS không nhận"), "stop", T("Người ở ACS đã bỏ lộ trình này. Sửa rồi gửi lại.")))
