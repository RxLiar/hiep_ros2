"""Đồng bộ bản đồ robot <-> ACS qua MQTT (4.18) — thuần Python, không import ROS, test được.

Dùng lại nguyên định dạng gói của ``agv_fleet.map_share`` (zip active.yaml + map.<ext>, sha256, mảnh 24 KB) và
cài vào CÙNG kho ``~/.agv_hmi/fleet_maps/<MAP_ID>/`` mà Fleet DDS đang dùng; hai đường không xung đột vì cùng
``map_id`` + ``sha256`` là bỏ qua.

Topic (robot = ``acs/v1/<robot_id>/...``):

  maps/catalog   robot -> ACS  retained  map robot đang có + map đang chạy
  maps/request   ACS -> robot            ACS xin tải lên {request_id, map_id, sha256}
  maps/up        robot -> ACS            mảnh tải lên (chunk của map_share + robot_id, request_id) hoặc lời từ chối
  acs/v1/fleet/maps/catalog  ACS -> mọi robot  retained  map ACS phát (mỗi mục có ``targets``)
  maps/fetch     robot -> ACS            xin tải xuống {map_id, sha256}
  maps/down      ACS -> robot            mảnh tải xuống
  maps/status    robot -> ACS  retained  synced / downloading x% / error + xung đột
  maps/share     robot -> ACS            5.5.4: người ở xe bấm Gửi lên ACS {map_id, name, share_id}; gửi lại tới khi ACS ghi nhận
  maps/known     ACS -> robot  retained  5.5.4: ACS đã lưu map nào của xe, đang ở tầng nào

Nguyên tắc an toàn:
  * KHÔNG BAO GIỜ tự kích hoạt map cho Nav2 (như map_share). Chỉ làm map có sẵn trong kho.
  * KHÔNG ghi đè map cục bộ của robot (thư mục có sẵn mà không phải do Fleet/ACS cài, ``origin != "fleet"``):
    nếu ACS phát cùng map_id nhưng sha khác => báo ``conflict``, giữ nguyên bản của robot.
  * Chỉ nhận mảnh của map chính mình đã xin; kiểm sha256 cả gói; giới hạn kích thước như map_share.
"""
from __future__ import annotations

import base64
import hashlib
import json
import math
import os
import threading
import time
from pathlib import Path
from typing import Any, Callable, Optional

from agv_fleet.map_share import (
    CATALOG_SCHEMA,
    CHUNK_BYTES,
    FLEET_MAP_ROOT,
    LIBRARY_DIR,
    MANIFEST_NAME,
    MAX_BUNDLE_BYTES,
    MapSyncClient,
    _read_json,
    build_bundle,
    find_image,
)
from agv_fleet.protocol import MAP_ID_RE, validate_map_id

ROBOT_CATALOG_SCHEMA = "acs_robot_map_catalog_v1"
ROBOT_STATUS_SCHEMA = "acs_robot_map_status_v1"
UPLOAD_REFUSED_SCHEMA = "acs_map_upload_refused_v1"
FLEET_CATALOG_TOPIC = "acs/v1/fleet/maps/catalog"
MAX_LOCAL_MAPS = 50
MAX_UPLOAD_QUEUE = 3

Publish = Callable[[str, str, int, bool], None]     # (topic, payload, qos, retain)
Logger = Callable[[str], None]


def topics_for(robot_id: str) -> dict[str, str]:
    base = f"acs/v1/{robot_id}/maps"
    return {
        "catalog": f"{base}/catalog",
        "request": f"{base}/request",
        "up": f"{base}/up",
        "fetch": f"{base}/fetch",
        "down": f"{base}/down",
        "status": f"{base}/status",
        "share": f"{base}/share",
        "known": f"{base}/known",
        "fleet_catalog": FLEET_CATALOG_TOPIC,
    }


class LocalMapScanner:
    """Liệt kê map trong kho robot và tính sha256 của gói (giống hệt gói map_share sẽ tạo).

    Gói được dựng lại trong bộ nhớ (không ghi đĩa) và cache theo (mtime, size) của yaml + ảnh.
    """

    def __init__(self, root: Path, chunk_bytes: int = CHUNK_BYTES) -> None:
        self.root = Path(root)
        self.chunk_bytes = int(chunk_bytes)
        self._cache: dict[str, tuple[tuple, dict[str, Any]]] = {}

    def _signature(self, folder: Path) -> Optional[tuple]:
        try:
            yaml_p = folder / "active.yaml"
            img = find_image(folder)
            a, b = yaml_p.stat(), img.stat()
            return (a.st_mtime_ns, a.st_size, img.name, b.st_mtime_ns, b.st_size)
        except (OSError, FileNotFoundError):
            return None

    def bundle(self, map_id: str) -> bytes:
        folder = self.root / map_id
        return build_bundle(folder / "active.yaml", find_image(folder))

    def scan(self) -> dict[str, dict[str, Any]]:
        out: dict[str, dict[str, Any]] = {}
        try:
            children = sorted(self.root.iterdir()) if self.root.is_dir() else []
        except OSError:
            children = []
        for folder in children:
            if len(out) >= MAX_LOCAL_MAPS:
                break
            if not folder.is_dir() or folder.name.startswith(".") or not MAP_ID_RE.fullmatch(folder.name):
                continue
            sig = self._signature(folder)
            if sig is None:
                continue
            cached = self._cache.get(folder.name)
            if cached and cached[0] == sig:
                out[folder.name] = dict(cached[1])
                continue
            try:
                data = self.bundle(folder.name)
            except (OSError, ValueError):
                continue
            if len(data) > MAX_BUNDLE_BYTES:
                continue
            manifest = _read_json(folder / MANIFEST_NAME)
            entry = {
                "map_id": folder.name,
                "name": str(manifest.get("name") or manifest.get("description") or folder.name)[:120],
                "origin": str(manifest.get("origin") or "local"),
                "map_date": str(manifest.get("map_date", "")),
                "agv_code": str(manifest.get("agv_code", "")),
                "checksum": str(manifest.get("checksum", "")),
                "created_at": float(manifest.get("created_at") or manifest.get("received_at") or 0.0),
                "bundle_sha256": hashlib.sha256(data).hexdigest(),
                "bundle_size": len(data),
                "chunks": max(1, math.ceil(len(data) / self.chunk_bytes)),
            }
            self._cache[folder.name] = (sig, entry)
            out[folder.name] = dict(entry)
        return out


class RobotMapSync:
    """Toàn bộ logic đồng bộ map của MỘT robot với ACS. Mọi hàm public an toàn đa luồng (paho + ROS timer)."""

    def __init__(
        self,
        robot_id: str,
        publish: Publish,
        *,
        root: str | Path = FLEET_MAP_ROOT,
        library_dir: str | Path | None = LIBRARY_DIR,
        upload_enabled: bool = True,
        download_enabled: bool = True,
        chunk_bytes: int = CHUNK_BYTES,
        chunks_per_tick: int = 2,
        rescan_period_s: float = 10.0,
        clock: Callable[[], float] = time.monotonic,
        log: Optional[Logger] = None,
        share_path: str | Path = "~/.agv_hmi/acs_map_shares.json",
        on_share: Optional[Callable[[], None]] = None,
        resend_s: float = 20.0,
    ) -> None:
        self.share_path = Path(share_path).expanduser()          # 5.5.4: bản đồ đã bấm gửi mà ACS chưa ghi nhận
        saved = _read_json(self.share_path)
        self.shares: dict[str, dict[str, Any]] = {k: v for k, v in saved.items() if isinstance(v, dict) and MAP_ID_RE.fullmatch(k)}
        self.acs_known: Optional[dict[str, Any]] = None          # None = ACS bản cũ (trước 5.5.4) hoặc chưa nối lần nào
        self._on_share = on_share or (lambda: None)
        self.resend_s, self._share_at = float(resend_s), -1e9
        self.robot_id = str(robot_id)
        self.t = topics_for(self.robot_id)
        self._publish = publish
        self.root = Path(root).expanduser()
        self.upload_enabled = bool(upload_enabled)
        self.download_enabled = bool(download_enabled)
        self.chunk_bytes = int(chunk_bytes)
        self.chunks_per_tick = max(1, int(chunks_per_tick))
        self.rescan_period_s = float(rescan_period_s)
        self._clock = clock
        self._log = log or (lambda _m: None)
        self._lock = threading.RLock()
        self._scanner = LocalMapScanner(self.root, self.chunk_bytes)
        self.local: dict[str, dict[str, Any]] = {}
        self.active_map_id = ""
        self.connected = False
        self._last_scan = -1e9
        self._catalog_sig = ""
        self._status_sig = ""
        self._uploads: list[dict[str, Any]] = []
        self.conflicts: dict[str, str] = {}           # map_id -> lý do (map cục bộ khác sha với ACS)
        self.fleet_floor: dict[str, dict[str, Any]] = {}  # map_id -> {floor_id, floor_level, floor_name}
        self._client = MapSyncClient(
            self.root,
            send_request=self._send_fetch,
            log=self._log,
            on_event=self._on_client_event,
            clock=clock,
            library_dir=library_dir,
        )

    # ------------------------------------------------------------------ kết nối / định kỳ
    def subscriptions(self) -> list[tuple[str, int]]:
        subs = [(self.t["request"], 1), (self.t["known"], 1)]
        if self.download_enabled:
            subs += [(self.t["fleet_catalog"], 1), (self.t["down"], 1)]
        return subs

    def on_connect(self) -> None:
        with self._lock:
            self.connected = True
            self._rescan(force_publish=True)
            self._publish_status(force=True)
            self._send_shares()

    # ------------------------------------------------------------------ 5.5.4: chủ động gửi map lên ACS
    def share(self, map_id: str, name: str = "", share_id: str = "") -> str:
        """HMI bấm Gửi lên ACS. Trả "" hoặc lý do không gửi được. Mất mạng / tắt máy vẫn nhớ, nối lại thì gửi."""
        with self._lock:
            mid = str(map_id or "").strip().upper()
            if not MAP_ID_RE.fullmatch(mid):
                return "map_id"
            self._rescan()
            if mid not in self.local:
                return "unknown_map"
            if not self.upload_enabled:
                return "upload_disabled"
            self.shares[mid] = {"map_id": mid, "name": str(name or self.local[mid]["name"])[:120], "share_id": str(share_id or time.time())[:40]}
            if self.acs_known is not None and mid in self.acs_known:
                self.acs_known[mid] = {**self.acs_known[mid], "shared": False}      # chờ ACS trả lời cho lần gửi này
            self._save_shares()
            self._send_shares()
            self._on_share()
            return ""

    def _save_shares(self) -> None:
        try:
            self.share_path.parent.mkdir(parents=True, exist_ok=True)
            tmp = self.share_path.with_suffix(".tmp")
            tmp.write_text(json.dumps(self.shares, ensure_ascii=False), encoding="utf-8")
            os.replace(tmp, self.share_path)
        except OSError as exc:
            self._log(f"Không lưu được {self.share_path}: {exc}")

    def _send_shares(self) -> None:
        self._share_at = self._clock()
        if self.connected:
            for s in self.shares.values():
                self._publish(self.t["share"], json.dumps({"schema": "acs_map_share_v1", "robot_id": self.robot_id, **s}, ensure_ascii=False,
                                                          separators=(",", ":")), 1, False)

    def _on_known(self, text: str) -> None:
        try:
            d = json.loads(text)
            maps = d.get("maps")
            if d.get("schema") != "acs_maps_known_v1" or not isinstance(maps, dict):
                raise ValueError
        except (ValueError, TypeError, AttributeError):
            return
        self.acs_known = {k: v for k, v in maps.items() if isinstance(v, dict)}
        done = [m for m in self.shares if self.acs_known.get(m, {}).get("shared")]
        if done:
            for m in done:
                del self.shares[m]
            self._save_shares()
        self._on_share()

    def share_view(self) -> dict[str, Any]:
        """Cho HMI: từng map đã tới đâu."""
        with self._lock:
            up = self._uploads[0] if self._uploads else None
            return {"active": self.active_map_id, "local": sorted(self.local), "pending": sorted(self.shares),
                    "known": self.acs_known, "conflicts": dict(self.conflicts),
                    "upload": {"map_id": up["map_id"], "percent": int(100 * up["next"] / max(1, up["total"]))} if up else None}

    def on_disconnect(self) -> None:
        with self._lock:
            self.connected = False
            self._uploads.clear()                   # ACS sẽ xin lại khi nối lại

    def set_active_map(self, map_id: str) -> None:
        with self._lock:
            mid = str(map_id or "").strip().upper()
            if mid and not MAP_ID_RE.fullmatch(mid):
                return
            if mid != self.active_map_id:
                self.active_map_id = mid
                self._publish_catalog(force=True)

    def floor_of(self, map_id: str) -> dict[str, Any]:
        with self._lock:
            return dict(self.fleet_floor.get(str(map_id or "").upper(), {}))

    def tick(self) -> None:
        with self._lock:
            now = self._clock()
            if now - self._last_scan >= self.rescan_period_s:
                self._rescan()
            if not self.connected:
                return
            self._pump_uploads()
            if self.shares and now - self._share_at >= self.resend_s:
                self._send_shares()
            if self.download_enabled:
                self._client.tick()
            self._publish_status()

    # ------------------------------------------------------------------ vào từ MQTT
    def handle(self, topic: str, text: str) -> bool:
        """Trả True nếu topic thuộc đồng bộ map (đã xử lý)."""
        with self._lock:
            if topic == self.t["request"]:
                self._on_request(text)
                return True
            if topic == self.t["known"]:
                self._on_known(text)
                return True
            if self.download_enabled and topic == self.t["fleet_catalog"]:
                self._on_fleet_catalog(text)
                return True
            if self.download_enabled and topic == self.t["down"]:
                self._client.on_chunk(text)
                return True
            return False

    # ------------------------------------------------------------------ catalog / status
    def _rescan(self, force_publish: bool = False) -> None:
        self._last_scan = self._clock()
        self.local = self._scanner.scan()
        self._publish_catalog(force=force_publish)

    def catalog_payload(self) -> dict[str, Any]:
        maps = sorted(self.local.values(), key=lambda e: (-e["created_at"], e["map_id"]))
        return {
            "schema": ROBOT_CATALOG_SCHEMA,
            "robot_id": self.robot_id,
            "active_map_id": self.active_map_id,
            "chunk_bytes": self.chunk_bytes,
            "maps": maps,
        }

    def _publish_catalog(self, force: bool = False) -> None:
        if not self.connected:
            return
        payload = self.catalog_payload()
        sig = json.dumps(payload, sort_keys=True)
        if not force and sig == self._catalog_sig:
            return
        self._catalog_sig = sig
        self._publish(self.t["catalog"], json.dumps(payload, ensure_ascii=False, separators=(",", ":")), 1, True)

    def status_payload(self) -> dict[str, Any]:
        st = self._client.status() if self.download_enabled else {"state": "disabled", "percent": 0, "installed": []}
        up = self._uploads[0] if self._uploads else None
        return {
            "schema": ROBOT_STATUS_SCHEMA,
            "robot_id": self.robot_id,
            "download": {"state": st.get("state", ""), "percent": int(st.get("percent", 0)),
                         "installed": list(st.get("installed", []))},
            "upload": ({"map_id": up["map_id"], "percent": int(100 * up["next"] / max(1, up["total"])),
                        "request_id": up["request_id"]} if up else None),
            "conflicts": [{"map_id": k, "reason": v} for k, v in sorted(self.conflicts.items())],
        }

    def _publish_status(self, force: bool = False) -> None:
        if not self.connected:
            return
        payload = self.status_payload()
        sig = json.dumps(payload, sort_keys=True)
        if not force and sig == self._status_sig:
            return
        self._status_sig = sig
        self._publish(self.t["status"], json.dumps(payload, separators=(",", ":")), 1, True)

    # ------------------------------------------------------------------ tải LÊN (ACS xin)
    def _refuse(self, request_id: str, map_id: str, reason: str) -> None:
        self._publish(self.t["up"], json.dumps({
            "schema": UPLOAD_REFUSED_SCHEMA, "robot_id": self.robot_id,
            "request_id": request_id, "map_id": map_id, "reason": reason,
        }, separators=(",", ":")), 1, False)

    def _on_request(self, text: str) -> None:
        try:
            data = json.loads(text)
            if not isinstance(data, dict):
                raise ValueError
            request_id = str(data.get("request_id", ""))[:64]
            map_id = validate_map_id(data.get("map_id", ""))
        except (ValueError, TypeError):
            self._log("Bỏ qua maps/request không hợp lệ")
            return
        if not self.upload_enabled:
            self._refuse(request_id, map_id, "upload_disabled")
            return
        self._rescan()
        entry = self.local.get(map_id)
        if entry is None:
            self._refuse(request_id, map_id, "unknown_map")
            return
        sha = str(data.get("sha256", "") or "").lower()
        if sha and sha != entry["bundle_sha256"]:
            self._refuse(request_id, map_id, "sha_mismatch")
            return
        if any(u["map_id"] == map_id for u in self._uploads):
            return                                   # đang gửi rồi
        if len(self._uploads) >= MAX_UPLOAD_QUEUE:
            self._refuse(request_id, map_id, "busy")
            return
        try:
            payload = self._scanner.bundle(map_id)
        except (OSError, ValueError) as exc:
            self._refuse(request_id, map_id, f"read_error: {exc}"[:120])
            return
        if hashlib.sha256(payload).hexdigest() != entry["bundle_sha256"]:
            self._refuse(request_id, map_id, "changed_on_disk")
            return
        self._uploads.append({"request_id": request_id, "map_id": map_id, "entry": entry, "data": payload,
                              "next": 0, "total": entry["chunks"]})
        self._log(f"ACS xin map {map_id}: gửi {entry['chunks']} mảnh")

    def _pump_uploads(self) -> None:
        sent = 0
        while self._uploads and sent < self.chunks_per_tick:
            job = self._uploads[0]
            i = job["next"]
            piece = job["data"][i * self.chunk_bytes:(i + 1) * self.chunk_bytes]
            msg = {
                "schema": "agv_fleet_map_chunk_v1",
                "robot_id": self.robot_id,
                "request_id": job["request_id"],
                "map_id": job["map_id"],
                "sha256": job["entry"]["bundle_sha256"],
                "index": i,
                "total": job["total"],
                "data": base64.b64encode(piece).decode("ascii"),
            }
            if i == 0:                               # mảnh đầu kèm mô tả để ACS lưu manifest
                msg["meta"] = {k: job["entry"][k] for k in ("name", "map_date", "agv_code", "checksum",
                                                            "bundle_size", "created_at")}
            self._publish(self.t["up"], json.dumps(msg, separators=(",", ":")), 1, False)
            sent += 1
            job["next"] += 1
            if job["next"] >= job["total"]:
                self._uploads.pop(0)

    # ------------------------------------------------------------------ tải XUỐNG (ACS phát)
    def _send_fetch(self, map_id: str, sha256: str) -> None:
        if not self.connected:
            return
        self._publish(self.t["fetch"], json.dumps({"robot_id": self.robot_id, "map_id": map_id,
                                                   "sha256": sha256}, separators=(",", ":")), 1, False)

    def _on_client_event(self, kind: str, message: str, map_id: str) -> None:
        self._log(message)
        if kind == "map_received":
            self._rescan(force_publish=True)

    def _is_local_original(self, map_id: str) -> bool:
        folder = self.root / map_id
        if not (folder / "active.yaml").is_file():
            return False
        return str(_read_json(folder / MANIFEST_NAME).get("origin", "")) != "fleet"

    def _on_fleet_catalog(self, text: str) -> None:
        try:
            data = json.loads(text)
            if not isinstance(data, dict) or data.get("schema") != CATALOG_SCHEMA:
                raise ValueError("schema")
            raw_maps = data.get("maps", [])
            if not isinstance(raw_maps, list):
                raise ValueError("maps")
        except (ValueError, TypeError):
            self._log("Bỏ qua acs/v1/fleet/maps/catalog không hợp lệ")
            return
        mine: list[dict[str, Any]] = []
        conflicts: dict[str, str] = {}
        floors: dict[str, dict[str, Any]] = {}
        self.local = self._scanner.scan()
        for raw in raw_maps:
            if not isinstance(raw, dict):
                continue
            mid = str(raw.get("map_id", "")).upper()
            if not MAP_ID_RE.fullmatch(mid):
                continue
            fl = raw.get("floor") if isinstance(raw.get("floor"), dict) else None
            if fl:
                floors[mid] = {"floor_id": str(fl.get("floor_id", ""))[:40],
                               "floor_level": fl.get("level"), "floor_name": str(fl.get("name", ""))[:60]}
            targets = raw.get("targets", ["*"])
            if not isinstance(targets, list) or not ("*" in targets or self.robot_id in targets):
                continue
            sha = str(raw.get("bundle_sha256", "")).lower()
            if self._is_local_original(mid):
                have = self.local.get(mid, {}).get("bundle_sha256")
                if have and have != sha:
                    conflicts[mid] = "local_map_differs"   # không ghi đè map robot tự quét
                continue
            mine.append(raw)
        self.conflicts = conflicts
        self.fleet_floor = floors
        filtered = dict(data)
        filtered["maps"] = mine
        if filtered.get("latest") not in {m.get("map_id") for m in mine}:
            filtered["latest"] = ""
        self._client.on_catalog(json.dumps(filtered))
        self._publish_status(force=True)
