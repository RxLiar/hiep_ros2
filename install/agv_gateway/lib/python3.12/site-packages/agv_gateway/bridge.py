"""bridge.py - what the gateway needs from the robot, as one small interface.

RosBridge (ros_bridge.py) implements it with ROS 2 topics/services/actions. FakeBridge below implements it in memory:
the tests use it, and so can anybody developing the web client without a robot  (`gateway_node --fake`).
Every method may be called from any thread, so implementations must be thread-safe.
"""
from __future__ import annotations

import threading
import time
from collections import deque

MODE_NAME = {0: "AUTO", 1: "MANUAL", 2: "MAINTENANCE", 3: "FAULT", 4: "ESTOP"}
MODE_VALUE = {v: k for k, v in MODE_NAME.items()}
DRIVABLE_MODES = (1, 2)                      # teleop is accepted in MANUAL and MAINTENANCE only


class RobotBridge:
    def connected(self) -> bool: raise NotImplementedError
    def snapshot(self) -> dict: raise NotImplementedError
    def map_png(self): raise NotImplementedError                   # (png bytes, meta dict) or None
    def set_mode(self, mode: int, who: str) -> tuple[bool, str]: raise NotImplementedError
    def soft_estop(self, engage: bool, who: str) -> tuple[bool, str]: raise NotImplementedError
    def ack_error(self, code: str, who: str) -> tuple[bool, str]: raise NotImplementedError
    def publish_teleop(self, vx: float, wz: float) -> None: raise NotImplementedError
    def publish_override(self, active: bool) -> None: raise NotImplementedError
    def recent_errors(self, limit: int) -> list: raise NotImplementedError
    def catalog_entry(self, code: str, lang: str): raise NotImplementedError
    def events_since(self, last_id: int) -> tuple[int, list]: raise NotImplementedError
    def close(self) -> None: pass


def empty_snapshot(robot: str = "") -> dict:
    """The shape of /api/v1/robot/state. Missing data is null, never an invented value."""
    return {
        "ts": time.time(), "robot": robot,
        "mode": {"name": "MANUAL", "value": 1, "requested": "MANUAL", "transition_allowed": True, "reason": "", "blocking": []},
        "pose": None, "speed": {"linear": 0.0, "angular": 0.0},
        "battery": {"percent": None, "voltage": None},
        "safety": {"state": None, "override": [], "override_denied": False, "nearest_m": None},
        "errors": {"count": 0, "active": []},
        "comm": [],
        "config": {"model": "", "robot": robot, "config_version": "", "config_hash": "", "verified": None},
        "map_version": "",
    }


class FakeBridge(RobotBridge):
    """In-memory robot. Rules are a simplified copy of agv_control/mode_core, enough to test the gateway."""

    def __init__(self, robot: str = "BUSAN_AMR_FAKE"):
        self._lock = threading.Lock()
        self.state = empty_snapshot(robot)
        self.teleop: list[tuple[float, float]] = []
        self.overrides: list[bool] = []
        self.calls: list[tuple] = []
        self.refuse_reason = ""                    # set to make the next mode/ack/estop calls refuse
        self.is_connected = True
        self.map = None
        self._events: deque = deque(maxlen=500)
        self._event_id = 0
        self.recent: list[dict] = []
        self.catalog = {"E001": {"code": "E001", "class": "stop", "name": "Front LiDAR communication lost",
                                 "cause": ["cable"], "fix": ["check the cable"]}}

    # -- helpers for tests ---------------------------------------------------------------
    def push_event(self, event: dict) -> None:
        with self._lock:
            self._event_id += 1
            self._events.append({"id": self._event_id, **event})

    def set_mode_value(self, value: int) -> None:
        with self._lock:
            self.state["mode"].update(value=value, name=MODE_NAME[value], requested=MODE_NAME[value])

    # -- interface ----------------------------------------------------------------------------
    def connected(self) -> bool:
        return self.is_connected

    def snapshot(self) -> dict:
        with self._lock:
            snap = {k: (dict(v) if isinstance(v, dict) else v) for k, v in self.state.items()}
        snap["ts"] = time.time()
        snap["map_version"] = str(self.map[1].get("version", "")) if self.map else ""
        return snap

    def map_png(self):
        return self.map

    def set_mode(self, mode: int, who: str):
        with self._lock:
            self.calls.append(("set_mode", mode, who))
            if self.refuse_reason:
                return False, self.refuse_reason
            if self.state["mode"]["value"] == 4:
                return False, "đang E-STOP"
            if mode == 2 and not who.startswith("engineer:"):
                return False, "MAINTENANCE chỉ dành cho Engineer"
            self.state["mode"].update(value=mode, name=MODE_NAME[mode], requested=MODE_NAME[mode], reason="")
            return True, ""

    def soft_estop(self, engage: bool, who: str):
        with self._lock:
            self.calls.append(("soft_estop", engage, who))
            if self.refuse_reason:
                return False, self.refuse_reason
            value = 4 if engage else 1
            self.state["mode"].update(value=value, name=MODE_NAME[value], requested="MANUAL")
            return True, ""

    def ack_error(self, code: str, who: str):
        with self._lock:
            self.calls.append(("ack_error", code, who))
            if self.refuse_reason:
                return False, self.refuse_reason
            active = self.state["errors"]["active"]
            self.state["errors"]["active"] = [e for e in active if e["code"] != code]
            self.state["errors"]["count"] = len(self.state["errors"]["active"])
            return True, ""

    def publish_teleop(self, vx: float, wz: float) -> None:
        with self._lock:
            self.teleop.append((vx, wz))

    def publish_override(self, active: bool) -> None:
        with self._lock:
            self.overrides.append(bool(active))

    def recent_errors(self, limit: int) -> list:
        return list(self.recent[:limit])

    def catalog_entry(self, code: str, lang: str):
        return self.catalog.get(code)

    def events_since(self, last_id: int):
        with self._lock:
            new = [e for e in self._events if e["id"] > last_id]
            return (self._event_id, new)
