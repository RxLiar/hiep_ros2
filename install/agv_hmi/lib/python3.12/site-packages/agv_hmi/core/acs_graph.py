"""Đồ thị làn chung của ACS phía HMI (4.19) — thuần Python (không Qt, không ROS), test được.

* Đọc cache mà cầu MQTT ghi: ``~/.agv_hmi/acs_graph/index.json`` + ``maps/<map_id>.json`` (dùng được cả khi mất ACS).
* Tìm map_id (mã Fleet/ACS) của một tệp map .yaml đang mở trong HMI.
* Bắt điểm vào nút ACS gần nhất; dựng đề xuất route gửi ACS (schema acs_route_proposal_v1).
"""
from __future__ import annotations

import json
import math
import os
import re
from pathlib import Path
from typing import Any, Optional

from agv_hmi.core import waypoint_model as WM
from agv_hmi.ui.i18n import T  # 4.26: chuỗi tiếng Việt -> bản dịch theo câu gốc

GRAPH_DIR = Path.home() / ".agv_hmi" / "acs_graph"
MAP_ID_RE = re.compile(r"^(?:M\d{5}|[A-Z][A-Z0-9_-]{2,31}_\d{8}_[A-Z0-9][A-Z0-9-]{0,39})$")
SNAP_M = 0.40

# loại nút ACS -> loại điểm HMI (khi bắt điểm vào nút có sẵn)
ACS_TO_HMI = {"WAYPOINT": WM.JUNCTION, "INTERSECTION": WM.JUNCTION, "STATION": WM.WORK, "CONVEYOR": WM.WORK,
              "CHARGER": WM.CHARGE, "HOME": WM.HOME, "ELEVATOR_DOOR": WM.ELEVATOR}


def _read(path: Path, default):
    try:
        return json.loads(path.read_text(encoding="utf-8"))
    except (OSError, ValueError):
        return default


def load_index(graph_dir: Path = GRAPH_DIR) -> dict[str, Any]:
    d = _read(Path(graph_dir) / "index.json", {})
    return d if isinstance(d, dict) else {}


def load_map(map_id: str, graph_dir: Path = GRAPH_DIR) -> dict[str, Any]:
    """{'version', 'nodes': [...], 'edges': [...]} của một map; rỗng nếu chưa có."""
    if not MAP_ID_RE.fullmatch(str(map_id or "")):
        return {"version": 0, "nodes": [], "edges": []}
    d = _read(Path(graph_dir) / "maps" / f"{map_id}.json", {})
    if not isinstance(d, dict) or d.get("map_id") != map_id:
        return {"version": 0, "nodes": [], "edges": []}
    return {"version": int(d.get("version", 0) or 0), "nodes": list(d.get("nodes") or []),
            "edges": list(d.get("edges") or [])}


def map_id_for_yaml(yaml_path: str, registry=None) -> str:
    """Mã map của tệp .yaml: tên tệp là mã (thư viện ~/maps/<MAP_ID>.yaml), hoặc tra kho Fleet của HMI."""
    if not yaml_path:
        return ""
    p = Path(os.path.expanduser(yaml_path))
    stem = p.stem.upper()
    if MAP_ID_RE.fullmatch(stem):
        return stem
    if p.name == "active.yaml" and MAP_ID_RE.fullmatch(p.parent.name):
        return p.parent.name
    try:
        if registry is None:
            from agv_hmi.fleet.map_registry import HmiFleetMapRegistry
            registry = HmiFleetMapRegistry()
        target = os.path.realpath(str(p))
        for rec in registry.list_maps():
            for key in ("active_yaml", "source_yaml", "library_yaml"):
                v = rec.get(key)
                if v and os.path.realpath(os.path.expanduser(str(v))) == target:
                    return str(rec.get("map_id", ""))
    except Exception:
        pass
    return ""


def nearest_node(nodes: list[dict], x: float, y: float, radius: float = SNAP_M) -> Optional[dict]:
    best, best_d = None, radius
    for n in nodes:
        try:
            d = math.hypot(float(n["x"]) - x, float(n["y"]) - y)
        except (KeyError, TypeError, ValueError):
            continue
        if d <= best_d:
            best, best_d = n, d
    return best


def snap_point(nodes: list[dict], x: float, y: float, radius: float = SNAP_M) -> tuple[float, float, Optional[dict]]:
    """(x, y, nút) — toạ độ nút ACS nếu có nút trong bán kính, ngược lại giữ nguyên."""
    n = nearest_node(nodes, x, y, radius)
    if n is None:
        return x, y, None
    return float(n["x"]), float(n["y"]), n


def build_proposal(map_id: str, waypoints: list[dict], *, route_name: str = "", route_id: str = "",
                   stations: Optional[list[dict]] = None, base_version: int = 0,
                   map_checksum: str = "") -> dict[str, Any]:
    """Đề xuất gửi ACS. Bỏ điểm E; giữ thứ tự lượt ghé (A→B→A là hai cạnh dùng chung)."""
    if not MAP_ID_RE.fullmatch(str(map_id or "")):
        raise ValueError(T("map chưa có mã Fleet/ACS (M….. hoặc AGV…_YYYYMMDD_…): đăng ký/chia sẻ map trước"))
    visits = []
    for w in waypoints or []:
        if WM.is_end(w):
            continue
        try:
            v = {"x": round(float(w["x"]), 3), "y": round(float(w["y"]), 3), "type": WM.type_of(w),
                 "name": str(w.get("name", "") or "")[:40], "node": str(w.get("node", "") or "")[:12]}
        except (KeyError, TypeError, ValueError):
            continue
        if w.get("yaw") is not None:
            v["yaw"] = float(w["yaw"])
        if w.get("acs_node"):
            v["acs_node"] = str(w["acs_node"])[:16]
        visits.append(v)
    sts = []
    for s in stations or []:
        if s.get("kind") in ("charge", "home"):
            try:
                sts.append({"id": str(s.get("id", ""))[:16], "name": str(s.get("name", ""))[:40],
                            "kind": s["kind"], "x": float(s["x"]), "y": float(s["y"]),
                            "yaw": float(s.get("yaw", 0.0) or 0.0)})
            except (KeyError, TypeError, ValueError):
                continue
    if not visits and not sts:
        raise ValueError(T("lộ trình chưa có điểm nào"))
    return {"schema": "acs_route_proposal_v1", "map_id": map_id, "map_checksum": map_checksum,
            "route": {"id": str(route_id or "")[:64], "name": str(route_name or "")[:80]},
            "base_graph_version": int(base_version or 0), "visits": visits, "stations": sts}


def apply_ack_mapping(waypoints: list[dict], ack: dict) -> int:
    """Gắn ``acs_node`` cho các lượt ghé theo bảng đối chiếu ACS trả về; trả số điểm được gắn."""
    mapping = ack.get("mapping") if isinstance(ack.get("mapping"), dict) else {}
    n = 0
    for w in waypoints:
        nid = mapping.get(str(w.get("node", "") or ""))
        if nid and w.get("acs_node") != nid:
            w["acs_node"] = str(nid)
            n += 1
    return n


def describe_ack(ack: dict) -> str:
    """Một dòng tiếng Việt cho kết quả ACS."""
    st = ack.get("status", "")
    text = {
        "queued": T("Đã xếp hàng — sẽ gửi khi có ACS"),
        "merged": T("ACS đã gộp vào bản nháp (chờ engineer phát hành)"),
        "needs_review": T("ACS cần duyệt tay"),
        "published": T("ACS đã phát hành vào đồ thị chung"),
        "rejected": T("ACS từ chối"),
        "discarded": T("ACS đã bỏ bản nháp chứa đề xuất này"),
        "invalid": T("Đề xuất không hợp lệ"),
    }.get(st, st or "?")
    extra = []
    if ack.get("added_nodes"):
        extra.append(T("+{} nút", ack['added_nodes']))
    if ack.get("added_edges"):
        extra.append(T("+{} cạnh", ack['added_edges']))
    issues = list(ack.get("conflicts") or []) + list(ack.get("review") or [])
    if issues:
        extra.append("; ".join(str(i.get("detail", i.get("code", ""))) for i in issues[:3]))
    if ack.get("detail"):
        extra.append(str(ack["detail"]))
    return text + (f" — {', '.join(extra)}" if extra else "")
