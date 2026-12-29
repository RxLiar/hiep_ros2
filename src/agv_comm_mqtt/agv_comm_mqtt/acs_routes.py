"""Đề xuất route lên ACS + nhận đồ thị làn chung từ ACS (4.19) — thuần Python, không ROS, test được.

  HMI --/agv/acs/route_proposal--> [cầu] --acs/v1/<robot>/routes/proposal--> ACS
  HMI <--/agv/acs/route_ack------- [cầu] <--acs/v1/<robot>/routes/ack-------- ACS
  HMI <--/agv/acs/graph (latched)- [cầu] <--acs/v1/fleet/graph(/maps/<id>)--- ACS (retained)

* Hộp thư đi (outbox) lưu đĩa: mất ACS / tắt máy vẫn còn đề xuất; nối lại thì gửi lại; ACS trả cùng kết quả
  cho cùng ``proposal_id`` nên gửi lại an toàn. Xoá khỏi outbox khi nhận ack có trạng thái cuối
  (merged / needs_review / rejected / published / discarded).
* Đồ thị lưu đĩa ``~/.agv_hmi/acs_graph/`` (index.json + maps/<map_id>.json) để HMI đọc cả khi mất ACS
  (chế độ tự chủ vẫn thấy đồ thị cuối cùng).
"""
from __future__ import annotations

import json
import os
import re
import tempfile
import threading
import time
import uuid
from pathlib import Path
from typing import Any, Callable, Optional

MAP_ID_RE = re.compile(r"^(?:M\d{5}|[A-Z][A-Z0-9_-]{2,31}_\d{8}_[A-Z0-9][A-Z0-9-]{0,39})$")
PROPOSAL_SCHEMA = "acs_route_proposal_v1"
ACK_SCHEMA = "acs_route_ack_v1"
INDEX_SCHEMA = "acs_graph_index_v1"
MAP_SCHEMA = "acs_graph_map_v1"
INDEX_TOPIC = "acs/v1/fleet/graph"
MAP_TOPIC_PREFIX = "acs/v1/fleet/graph/maps/"
FINAL_STATES = {"merged", "needs_review", "rejected", "published", "discarded"}
MAX_OUTBOX = 50
MAX_PROPOSAL_BYTES = 256 * 1024
MAX_MAP_BYTES = 4 * 1024 * 1024
DEFAULT_OUTBOX = Path.home() / ".agv_hmi" / "acs_outbox.json"
DEFAULT_GRAPH_DIR = Path.home() / ".agv_hmi" / "acs_graph"

Publish = Callable[[str, str, int, bool], None]


def _atomic_json(path: Path, data: Any) -> None:
    path.parent.mkdir(parents=True, exist_ok=True)
    fd, tmp = tempfile.mkstemp(prefix=f".{path.name}.", dir=str(path.parent))
    with os.fdopen(fd, "w", encoding="utf-8") as fh:
        json.dump(data, fh, ensure_ascii=False)
        fh.flush()
        os.fsync(fh.fileno())
    os.replace(tmp, path)


def _read_json(path: Path, default):
    try:
        return json.loads(path.read_text(encoding="utf-8"))
    except (OSError, ValueError):
        return default


class AcsRouteSync:
    def __init__(self, robot_id: str, publish: Publish, *, outbox_path: str | Path = DEFAULT_OUTBOX,
                 graph_dir: str | Path = DEFAULT_GRAPH_DIR, resend_s: float = 30.0,
                 on_ack: Optional[Callable[[dict], None]] = None,
                 on_graph: Optional[Callable[[dict], None]] = None,
                 clock: Callable[[], float] = time.monotonic,
                 log: Optional[Callable[[str], None]] = None) -> None:
        self.robot_id = str(robot_id)
        self._publish = publish
        self.outbox_path = Path(outbox_path).expanduser()
        self.graph_dir = Path(graph_dir).expanduser()
        self.resend_s = float(resend_s)
        self._on_ack = on_ack or (lambda _a: None)
        self._on_graph = on_graph or (lambda _g: None)
        self._clock = clock
        self._log = log or (lambda _m: None)
        self._lock = threading.RLock()
        self.connected = False
        raw = _read_json(self.outbox_path, [])
        self.outbox: list[dict] = [p for p in raw if isinstance(p, dict) and p.get("proposal_id")] if isinstance(raw, list) else []
        self._sent_at: dict[str, float] = {}
        self.index: dict[str, Any] = _read_json(self.graph_dir / "index.json", {}) or {}
        self.t_proposal = f"acs/v1/{self.robot_id}/routes/proposal"
        self.t_ack = f"acs/v1/{self.robot_id}/routes/ack"
        self.t_status = f"acs/v1/{self.robot_id}/routes/status"      # 5.5.4: retained, đủ cả khi lúc duyệt xe đang tắt
        self.routes: Optional[list[dict]] = None                       # None = ACS bản cũ hoặc chưa nối lần nào
        self.on_status: Callable[[], None] = lambda: None

    # ------------------------------------------------------------------ kết nối
    def subscriptions(self) -> list[tuple[str, int]]:
        return [(self.t_ack, 1), (self.t_status, 1), (INDEX_TOPIC, 1), (MAP_TOPIC_PREFIX + "+", 1)]

    def on_connect(self) -> None:
        with self._lock:
            self.connected = True
            for p in list(self.outbox):
                self._send(p)

    def on_disconnect(self) -> None:
        with self._lock:
            self.connected = False

    def tick(self) -> None:
        with self._lock:
            if not self.connected:
                return
            now = self._clock()
            for p in list(self.outbox):
                if now - self._sent_at.get(p["proposal_id"], -1e9) >= self.resend_s:
                    self._send(p)

    @property
    def graph_version(self) -> int:
        try:
            return int(self.index.get("version", 0))
        except (TypeError, ValueError):
            return 0

    # ------------------------------------------------------------------ đề xuất (từ HMI)
    def submit(self, text: str) -> dict:
        """Nhận JSON đề xuất từ HMI; trả {"ok", "proposal_id"|"error"}."""
        with self._lock:
            if len(text) > MAX_PROPOSAL_BYTES:
                return {"ok": False, "error": "đề xuất quá lớn"}
            try:
                p = json.loads(text)
                if not isinstance(p, dict):
                    raise ValueError("phải là object")
                mid = str(p.get("map_id", "")).strip().upper()
                if not MAP_ID_RE.fullmatch(mid):
                    raise ValueError(f"map_id không hợp lệ: {mid!r}")
                if not isinstance(p.get("visits", []), list) or not isinstance(p.get("stations", []), list):
                    raise ValueError("visits/stations phải là danh sách")
            except ValueError as exc:
                return {"ok": False, "error": str(exc)}
            p["schema"] = PROPOSAL_SCHEMA
            p["map_id"] = mid
            p["robot_id"] = self.robot_id
            p["proposal_id"] = str(p.get("proposal_id") or f"{self.robot_id}-{uuid.uuid4().hex[:10]}")[:64]
            p.setdefault("base_graph_version", self.graph_version)
            p.setdefault("created_at", time.time())
            self.outbox = [q for q in self.outbox if q["proposal_id"] != p["proposal_id"]] + [p]
            if len(self.outbox) > MAX_OUTBOX:
                self.outbox = self.outbox[-MAX_OUTBOX:]
            _atomic_json(self.outbox_path, self.outbox)
            self._send(p)
            return {"ok": True, "proposal_id": p["proposal_id"], "queued": not self.connected}

    def _send(self, p: dict) -> None:
        if not self.connected:
            return
        self._publish(self.t_proposal, json.dumps(p, ensure_ascii=False, separators=(",", ":")), 1, False)
        self._sent_at[p["proposal_id"]] = self._clock()

    # ------------------------------------------------------------------ vào từ MQTT
    def handle(self, topic: str, text: str) -> bool:
        with self._lock:
            if topic == self.t_ack:
                self._handle_ack(text)
                return True
            if topic == self.t_status:
                self._handle_status(text)
                return True
            if topic == INDEX_TOPIC:
                self._handle_index(text)
                return True
            if topic.startswith(MAP_TOPIC_PREFIX):
                self._handle_map(topic[len(MAP_TOPIC_PREFIX):], text)
                return True
            return False

    def _handle_ack(self, text: str) -> None:
        try:
            a = json.loads(text)
            if not isinstance(a, dict) or a.get("schema") != ACK_SCHEMA:
                return
        except ValueError:
            return
        pid = str(a.get("proposal_id", ""))
        if a.get("status") in FINAL_STATES and any(p["proposal_id"] == pid for p in self.outbox):
            self.outbox = [p for p in self.outbox if p["proposal_id"] != pid]
            self._sent_at.pop(pid, None)
            _atomic_json(self.outbox_path, self.outbox)
        self._on_ack(a)

    def _handle_status(self, text: str) -> None:
        try:
            d = json.loads(text)
            if d.get("schema") != "acs_route_status_v1" or not isinstance(d.get("routes"), list):
                return
        except (ValueError, AttributeError):
            return
        self.routes = [r for r in d["routes"] if isinstance(r, dict)][:60]
        self.on_status()

    def share_view(self) -> dict:
        """Cho HMI: đề xuất còn chờ gửi và tình trạng duyệt."""
        with self._lock:
            return {"routes": self.routes, "outbox": [{"proposal_id": p["proposal_id"], "map_id": p.get("map_id", ""),
                    "route_id": str((p.get("route") or {}).get("id", "")), "route_name": str((p.get("route") or {}).get("name", ""))} for p in self.outbox]}

    def _handle_index(self, text: str) -> None:
        if not text:
            return
        try:
            idx = json.loads(text)
            if not isinstance(idx, dict) or idx.get("schema") != INDEX_SCHEMA or not isinstance(idx.get("maps"), dict):
                return
            int(idx.get("version", 0))
        except (ValueError, TypeError):
            return
        self.index = idx
        _atomic_json(self.graph_dir / "index.json", idx)
        self._on_graph(self.summary())

    def _handle_map(self, map_id: str, text: str) -> None:
        if not MAP_ID_RE.fullmatch(map_id):
            return
        path = self.graph_dir / "maps" / f"{map_id}.json"
        if not text:                                   # ACS xoá retained của map này
            try:
                path.unlink()
            except OSError:
                pass
            self._on_graph(self.summary())
            return
        if len(text) > MAX_MAP_BYTES:
            self._log(f"Đồ thị map {map_id} quá lớn, bỏ qua")
            return
        try:
            mp = json.loads(text)
            if (not isinstance(mp, dict) or mp.get("schema") != MAP_SCHEMA or mp.get("map_id") != map_id
                    or not isinstance(mp.get("nodes"), list) or not isinstance(mp.get("edges"), list)):
                return
        except ValueError:
            return
        _atomic_json(path, mp)
        self._on_graph(self.summary())

    def summary(self) -> dict:
        maps = {}
        for mid, info in (self.index.get("maps") or {}).items():
            have = _read_json(self.graph_dir / "maps" / f"{mid}.json", {})
            maps[mid] = {"nodes": info.get("nodes", 0), "edges": info.get("edges", 0),
                         "sha256": info.get("sha256", ""), "cached": have.get("sha256") == info.get("sha256")}
        return {"version": self.graph_version, "dir": str(self.graph_dir), "maps": maps,
                "pending_proposals": len(self.outbox)}
