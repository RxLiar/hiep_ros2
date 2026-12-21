"""Shared JSON protocol helpers for the AGV fleet system."""
from __future__ import annotations

import json
import math
import re
import time
from dataclasses import asdict, dataclass, field
from typing import Any

# Two accepted map-id formats:
#   legacy : M + 5 digits                      e.g. M02101
#   shared : <AGV CODE>_<YYYYMMDD>_<DESCRIPTION> e.g. AGV001_20261126_KHO-A-TANG-1
MAP_ID_RE = re.compile(
    r"^(?:M\d{5}|[A-Z][A-Z0-9_-]{2,31}_\d{8}_[A-Z0-9][A-Z0-9-]{0,39})$"
)
ROBOT_ID_RE = re.compile(r"^[A-Z][A-Z0-9_-]{2,31}$")

# Map-sharing topics (std_msgs/String carrying JSON, like every other fleet topic).
TOPIC_MAP_CATALOG = "/fleet/map_catalog"   # server -> robots   (transient_local: late joiners get the latest)
TOPIC_MAP_REQUEST = "/fleet/map_request"   # robot  -> server
TOPIC_MAP_CHUNK = "/fleet/map_chunk"       # server -> robots
MAP_SYNC_STATES = {"", "synced", "downloading", "error"}
MAX_REPORTED_SHARED_MAPS = 12


def validate_map_id(value: str, *, allow_empty: bool = False) -> str:
    map_id = str(value or "").strip().upper()
    if allow_empty and not map_id:
        return ""
    if not MAP_ID_RE.fullmatch(map_id):
        raise ValueError(
            "map_id must be M + 5 digits (M02101) or AGV_CODE_YYYYMMDD_DESCRIPTION "
            "(AGV001_20261126_KHO-A)"
        )
    return map_id


def validate_robot_id(value: str) -> str:
    robot_id = str(value or "").strip().upper()
    if not ROBOT_ID_RE.fullmatch(robot_id):
        raise ValueError("robot_id must be 3-32 uppercase letters, digits, '_' or '-'")
    return robot_id


MAX_ROUTE_PATH_POINTS = 64
ROUTE_POINT_TYPES = {"work", "home", "junction", "charge", "end", "elevator", ""}


def sanitize_route_path(raw: Any) -> list:
    """Làm sạch route_path nhận từ HMI: chỉ giữ điểm hợp lệ, cắt độ dài chuỗi, tối đa 64 điểm. Không bao giờ ném lỗi."""
    out: list = []
    if not isinstance(raw, (list, tuple)):
        return out
    for item in raw:
        if len(out) >= MAX_ROUTE_PATH_POINTS:
            break
        try:
            if not isinstance(item, (list, tuple)) or len(item) < 3:
                continue
            x, y = float(item[0]), float(item[1])
            if not (math.isfinite(x) and math.isfinite(y)) or abs(x) > 1e5 or abs(y) > 1e5:
                continue
            label = str(item[2])[:6]
            name = str(item[3])[:24] if len(item) > 3 and item[3] else ""
            typ = str(item[4]) if len(item) > 4 and item[4] else ""
            typ = typ if typ in ROUTE_POINT_TYPES else ""
            node = str(item[5])[:12] if len(item) > 5 and item[5] else ""
            out.append([round(x, 3), round(y, 3), label, name, typ, node])
        except (TypeError, ValueError):
            continue
    return out


@dataclass(slots=True)
class RobotState:
    robot_id: str
    robot_name: str
    map_id: str = ""
    map_version: int = 0
    map_checksum: str = ""
    map_path: str = ""
    x: float = 0.0
    y: float = 0.0
    yaw: float = 0.0
    linear_velocity: float = 0.0
    angular_velocity: float = 0.0
    battery_percent: int = -1
    connection: str = "online"
    moving: bool = False
    nav_state: str = "idle"
    mission_id: str = ""
    route_id: str = ""
    route_name: str = ""
    waypoint_current: int = 0
    waypoint_total: int = 0
    error_level: str = "ok"
    error_message: str = ""
    emergency_stop: bool = False
    cargo_count: int = 0
    # 4.16: đường đi của route đang chạy để Fleet vẽ lên bản đồ chung.
    # [[x, y, label, name, type, node], ...] tối đa MAX_ROUTE_PATH_POINTS điểm (xem sanitize_route_path).
    route_path: list = field(default_factory=list)
    # Shared-map synchronisation status (filled by the Fleet Agent, see map_share.MapSyncClient).
    map_sync_state: str = ""            # "" (no catalog yet) | synced | downloading | error
    map_sync_percent: int = 0
    shared_latest: str = ""             # newest map in the server catalog
    shared_maps: list = field(default_factory=list)   # shared map ids installed on this robot (newest first)
    sequence: int = 0
    stamp: float = field(default_factory=time.time)

    def normalize(self) -> "RobotState":
        self.robot_id = validate_robot_id(self.robot_id)
        self.map_id = validate_map_id(self.map_id, allow_empty=True)
        self.robot_name = str(self.robot_name or self.robot_id).strip()
        self.map_version = (
            max(1, int(self.map_version)) if self.map_id else max(0, int(self.map_version))
        )
        self.map_checksum = str(self.map_checksum or "").strip().lower()
        self.map_path = str(self.map_path or "").strip()
        self.battery_percent = max(-1, min(100, int(self.battery_percent)))
        self.connection = str(self.connection or "online").strip().lower()
        self.nav_state = str(self.nav_state or "idle").strip().lower()
        self.error_level = str(self.error_level or "ok").strip().lower()
        if self.error_level not in {"ok", "warn", "error"}:
            self.error_level = "error"
        self.route_path = sanitize_route_path(self.route_path)
        self.waypoint_current = max(0, int(self.waypoint_current or 0))
        self.waypoint_total = max(0, int(self.waypoint_total or 0))
        self.stamp = float(self.stamp or time.time())
        state = str(self.map_sync_state or "").strip().lower()
        self.map_sync_state = state if state in MAP_SYNC_STATES else ""
        self.map_sync_percent = max(0, min(100, int(self.map_sync_percent or 0)))
        try:
            self.shared_latest = validate_map_id(self.shared_latest, allow_empty=True)
        except ValueError:
            self.shared_latest = ""
        clean: list[str] = []
        for item in list(self.shared_maps or [])[:MAX_REPORTED_SHARED_MAPS]:
            try:
                clean.append(validate_map_id(item))
            except ValueError:
                continue
        self.shared_maps = clean
        return self

    def to_dict(self) -> dict[str, Any]:
        self.normalize()
        return asdict(self)

    def to_json(self) -> str:
        return json.dumps(self.to_dict(), ensure_ascii=False, separators=(",", ":"))

    @classmethod
    def from_dict(cls, data: dict[str, Any]) -> "RobotState":
        allowed = cls.__dataclass_fields__.keys()
        values = {key: data[key] for key in allowed if key in data}
        state = cls(**values)
        return state.normalize()

    @classmethod
    def from_json(cls, payload: str) -> "RobotState":
        data = json.loads(payload)
        if not isinstance(data, dict):
            raise ValueError("robot state payload must be a JSON object")
        return cls.from_dict(data)


def make_event(event_type: str, robot_id: str, message: str, **extra: Any) -> str:
    payload = {
        "event_type": str(event_type),
        "robot_id": validate_robot_id(robot_id),
        "message": str(message),
        "stamp": time.time(),
        **extra,
    }
    return json.dumps(payload, ensure_ascii=False, separators=(",", ":"))
