"""Đổi map khi robot đã ở trong cabin thang máy và thang tới tầng đích (bước SWITCH_MAP, 4.21). Thuần Python, test được.

Trình tự (node chỉ việc thực hiện các lệnh trả về):
    1. ("load_map", yaml_path)                -> /map_server/load_map (nav2_msgs/srv/LoadMap)
    2. khi nạp xong: ("initial_pose", x, y, yaw) -> /initialpose (toạ độ cabin trên map tầng mới)
                      ("map_context", {...})     -> /fleet/map_context (HMI, Fleet, cầu MQTT biết map mới)
    3. ("nomotion_update",) mỗi 0.5 s         -> AMCL cập nhật hạt bằng laser khi robot đứng yên
    4. xong khi /amcl_pose gần pose đặt (≤ max_dist_m, ≤ max_yaw_rad) và hiệp phương sai nhỏ (≤ max_cov_xy, ≤ max_cov_yaw)
       Gửi lại initial_pose một lần ở giữa thời hạn nếu chưa hội tụ. Quá timeout_s -> FAILED E031.
Không tìm thấy file map -> FAILED E030 ngay (robot vẫn đứng trong cabin, ACS giữ thang và báo người vận hành).
"""
from __future__ import annotations

import math
from pathlib import Path
from typing import Any, Iterable, Optional

IDLE, LOADING, LOCALIZING, DONE, FAILED = "IDLE", "LOADING", "LOCALIZING", "DONE", "FAILED"


def find_map_yaml(map_id: str, roots: Iterable[Path]) -> Optional[Path]:
    """<root>/<map_id>/active.yaml (kho Fleet/ACS) rồi <root>/<map_id>/<map_id>.yaml, <root>/<map_id>.yaml (thư viện HMI)."""
    if not map_id or "/" in map_id or ".." in map_id:
        return None
    for r in roots:
        r = Path(r).expanduser()
        for cand in (r / map_id / "active.yaml", r / map_id / f"{map_id}.yaml", r / f"{map_id}.yaml"):
            if cand.is_file():
                return cand
    return None


def _ang(a: float) -> float:
    return math.atan2(math.sin(a), math.cos(a))


class MapSwitch:
    def __init__(self, roots: Iterable[Path], timeout_s: float = 15.0, max_dist_m: float = 0.5, max_yaw_rad: float = 0.35,
                 max_cov_xy: float = 0.1, max_cov_yaw: float = 0.1, sim: bool = False) -> None:
        self.roots = [Path(r) for r in roots]
        self.timeout_s, self.max_dist_m, self.max_yaw_rad = float(timeout_s), float(max_dist_m), float(max_yaw_rad)
        self.max_cov_xy, self.max_cov_yaw = float(max_cov_xy), float(max_cov_yaw)
        self.sim = bool(sim)
        self.reset()

    def reset(self) -> None:
        self.state = IDLE
        self.error_code = ""
        self.detail = ""
        self.map_id = ""
        self.target = (0.0, 0.0, 0.0)
        self._t0 = self._t_pose = self._t_nm = 0.0
        self._resent = False
        self._ctx: dict[str, Any] = {}

    def _fail(self, code: str, msg: str) -> list:
        self.state, self.error_code, self.detail = FAILED, code, msg
        return []

    def start(self, step: dict, now: float, robot_id: str = "") -> list:
        self.reset()
        params = step.get("params") or {}
        pose = step.get("pose") if isinstance(step.get("pose"), dict) else {}
        self.map_id = str(params.get("map_id", ""))
        self.target = (float(pose.get("x", 0.0)), float(pose.get("y", 0.0)), float(pose.get("yaw", 0.0)))
        self._t0 = now
        y = Path(params["map_yaml"]).expanduser() if params.get("map_yaml") else find_map_yaml(self.map_id, self.roots)
        if y is None or not y.is_file():
            if not self.sim:
                return self._fail("E030", f"không có map {self.map_id} trên robot (đồng bộ map từ ACS trước)")
            y = Path(f"/sim/{self.map_id}.yaml")
        # không gắn robot_id: topic cục bộ của chính robot (Fleet/cầu MQTT nhận khi robot_id rỗng)
        self._ctx = {"map_id": self.map_id, "map_version": 1, "map_path": str(y),
                     "floor_id": str(params.get("floor_id", "")), "source": "executive:SWITCH_MAP"}
        self.state = LOADING
        self.detail = f"nạp map {self.map_id}"
        return [("load_map", str(y))]

    def on_load_result(self, ok: bool, msg: str, now: float) -> list:
        if self.state != LOADING:
            return []
        if not ok:
            return self._fail("E030", f"map_server không nạp được {self.map_id}: {msg}")
        self.state = LOCALIZING
        self._t_pose = self._t_nm = now
        self.detail = f"định vị trên {self.map_id}"
        return [("initial_pose", *self.target), ("map_context", dict(self._ctx))]

    def on_pose(self, x: float, y: float, yaw: float, cov_xx: float, cov_yy: float, cov_yaw: float, now: float) -> None:
        if self.state != LOCALIZING or now < self._t_pose + 0.2:          # bỏ pose cũ (trước khi đặt initialpose)
            return
        tx, ty, tyaw = self.target
        near = math.hypot(x - tx, y - ty) <= self.max_dist_m and abs(_ang(yaw - tyaw)) <= self.max_yaw_rad
        tight = cov_xx <= self.max_cov_xy and cov_yy <= self.max_cov_xy and cov_yaw <= self.max_cov_yaw
        if near and tight:
            self.state = DONE
            self.detail = f"đã định vị trên {self.map_id}"

    def tick(self, now: float) -> list:
        if self.state in (IDLE, DONE, FAILED):
            return []
        if now - self._t0 > self.timeout_s:
            what = "nạp map" if self.state == LOADING else "định vị AMCL"
            return self._fail("E031", f"quá {self.timeout_s:.0f} s chờ {what} trên {self.map_id}")
        if self.state == LOADING:
            return []
        if self.sim and now - self._t_pose >= 1.0:
            self.state = DONE
            return []
        out: list = []
        if not self._resent and now - self._t0 > self.timeout_s / 2:
            self._resent = True
            self._t_pose = now
            out.append(("initial_pose", *self.target))
        if now - self._t_nm >= 0.5:
            self._t_nm = now
            out.append(("nomotion_update",))
        return out
