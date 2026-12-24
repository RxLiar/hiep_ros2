"""Register HMI maps in the local Fleet map repository.

Each new map receives a stable identifier: ``M`` + five digits (maps made on this computer) or
``<AGV CODE>_<YYYYMMDD>_<DESCRIPTION>`` (maps shared through the Fleet Server, e.g. ``AGV001_20261126_KHO-A``).
The canonical Fleet copy is stored under::

    ~/.agv_hmi/fleet_maps/<MAP_ID>/active.yaml
    ~/.agv_hmi/fleet_maps/<MAP_ID>/map.<ext>
    ~/.agv_hmi/fleet_maps/<MAP_ID>/manifest.json

Routes use the canonical ``active.yaml`` so Nav2 and Fleet Monitor always read
exactly the same YAML/image pair.
"""
from __future__ import annotations

import hashlib
import json
import os
import re
import secrets
import shutil
import tempfile
import time
from pathlib import Path
from typing import Any

import yaml
from agv_hmi.ui.i18n import T  # 4.26: chuỗi tiếng Việt -> bản dịch theo câu gốc

MAP_ID_PREFIX = "M"
MAP_ID_DIGITS = 5
# Keep identical to agv_fleet.protocol.MAP_ID_RE (a test compares the two).
MAP_ID_RE = re.compile(r"^(?:M\d{5}|[A-Z][A-Z0-9_-]{2,31}_\d{8}_[A-Z0-9][A-Z0-9-]{0,39})$")
FLEET_MAP_ROOT = Path.home() / ".agv_hmi" / "fleet_maps"
LIBRARY_DIR = Path.home() / "maps"          # HMI Map library; shared maps are copied there as <MAP_ID>.yaml
REGISTRY_PATH = FLEET_MAP_ROOT / "registry.json"


def _atomic_write_json(path: Path, data: dict[str, Any]) -> None:
    path.parent.mkdir(parents=True, exist_ok=True)
    fd, tmp_name = tempfile.mkstemp(
        prefix=f".{path.name}.", suffix=".tmp", dir=str(path.parent)
    )
    try:
        with os.fdopen(fd, "w", encoding="utf-8") as handle:
            json.dump(data, handle, ensure_ascii=False, indent=2)
            handle.flush()
            os.fsync(handle.fileno())
        os.replace(tmp_name, path)
    finally:
        if os.path.exists(tmp_name):
            os.unlink(tmp_name)


def _normalize_map_id(value: str) -> str:
    map_id = str(value or "").strip().upper()
    if not MAP_ID_RE.fullmatch(map_id):
        raise ValueError(
            T("Map ID phải có dạng M + 5 chữ số (M02101) hoặc MÃ-AGV_YYYYMMDD_MÔ-TẢ (AGV001_20261126_KHO-A)")
        )
    return map_id


def _map_dirs(root: Path):
    """Every folder of the repository whose name is a valid map id (legacy M12345 or shared AGV001_...)."""
    try:
        children = sorted(root.iterdir())
    except OSError:
        return
    for child in children:
        if child.is_dir() and MAP_ID_RE.fullmatch(child.name):
            yield child


def _resolve_image(yaml_path: Path, metadata: dict[str, Any]) -> Path:
    image_value = str(metadata.get("image", "")).strip()
    if not image_value:
        raise ValueError(T("Map YAML thiếu trường image: {}", yaml_path))
    image_path = Path(image_value).expanduser()
    if not image_path.is_absolute():
        image_path = yaml_path.parent / image_path
    image_path = image_path.resolve()
    if not image_path.is_file():
        raise FileNotFoundError(T("Không tìm thấy map image: {}", image_path))
    return image_path


def _map_fingerprint(yaml_path: Path) -> tuple[str, dict[str, Any], Path]:
    metadata = yaml.safe_load(yaml_path.read_text(encoding="utf-8")) or {}
    if not isinstance(metadata, dict):
        raise ValueError(T("Map YAML không hợp lệ: {}", yaml_path))
    image_path = _resolve_image(yaml_path, metadata)

    normalized = {
        "resolution": metadata.get("resolution"),
        "origin": metadata.get("origin"),
        "negate": metadata.get("negate", 0),
        "occupied_thresh": metadata.get("occupied_thresh"),
        "free_thresh": metadata.get("free_thresh"),
        "mode": metadata.get("mode", "trinary"),
    }
    digest = hashlib.sha256()
    digest.update(
        json.dumps(normalized, sort_keys=True, separators=(",", ":")).encode("utf-8")
    )
    digest.update(b"\0")
    with image_path.open("rb") as handle:
        for chunk in iter(lambda: handle.read(1024 * 1024), b""):
            digest.update(chunk)
    return digest.hexdigest(), metadata, image_path


class HmiFleetMapRegistry:
    """Local registry used by Mapping, Routes and Fleet Monitor."""

    def __init__(
        self,
        root: str | os.PathLike[str] = FLEET_MAP_ROOT,
        registry_path: str | os.PathLike[str] | None = None,
        library_dir: str | os.PathLike[str] = LIBRARY_DIR,
    ) -> None:
        self.root = Path(root).expanduser()
        self.library_dir = Path(library_dir).expanduser()
        self.registry_path = (
            Path(registry_path).expanduser()
            if registry_path is not None
            else self.root / "registry.json"
        )
        self.root.mkdir(parents=True, exist_ok=True)

    def load(self) -> dict[str, Any]:
        if not self.registry_path.exists():
            return {"schema": "agv_fleet_map_registry_v1", "maps": {}}
        try:
            data = json.loads(self.registry_path.read_text(encoding="utf-8"))
            if isinstance(data, dict) and isinstance(data.get("maps"), dict):
                return data
        except Exception as exc:
            print(f"[FleetMapRegistry] Không đọc được registry: {exc}")
        return {"schema": "agv_fleet_map_registry_v1", "maps": {}}

    def save(self, data: dict[str, Any]) -> None:
        data["schema"] = "agv_fleet_map_registry_v1"
        data.setdefault("maps", {})
        _atomic_write_json(self.registry_path, data)

    def generate_id(self, data: dict[str, Any] | None = None) -> str:
        registry = data if data is not None else self.load()
        existing = set(registry.get("maps", {}).keys())
        existing.update(path.name for path in _map_dirs(self.root))
        for _ in range(5000):
            map_id = f"M{secrets.randbelow(100000):05d}"
            if map_id not in existing:
                return map_id
        raise RuntimeError(T("Không thể tạo Map ID không trùng sau 5000 lần thử"))

    def _find_by_checksum(
        self, data: dict[str, Any], checksum: str
    ) -> dict[str, Any] | None:
        candidates = [
            record
            for record in data.get("maps", {}).values()
            if isinstance(record, dict) and record.get("checksum") == checksum
        ]
        if not candidates:
            return None
        # Identical map data: the id shared through the Fleet wins over a purely local M12345, so every computer
        # reports the same id for the same map. Among equals the most recently updated record wins.
        return max(candidates, key=lambda item: (bool(item.get("shared")), float(item.get("updated_at", 0.0))))

    def _find_latest_by_source(
        self, data: dict[str, Any], source_yaml: Path
    ) -> dict[str, Any] | None:
        source = str(source_yaml.resolve())
        candidates = [
            record
            for record in data.get("maps", {}).values()
            if isinstance(record, dict) and record.get("source_yaml") == source
        ]
        if not candidates:
            return None
        return max(candidates, key=lambda item: float(item.get("updated_at", 0.0)))

    def _adopt_existing_directory(
        self, data: dict[str, Any], checksum: str
    ) -> dict[str, Any] | None:
        """Import a manually created Mxxxxx/active.yaml into registry.json."""
        for map_dir in _map_dirs(self.root):
            active_yaml = map_dir / "active.yaml"
            if not active_yaml.is_file():
                continue
            try:
                existing_checksum, metadata, image_path = _map_fingerprint(active_yaml)
            except Exception:
                continue
            if existing_checksum != checksum:
                continue

            map_id = _normalize_map_id(map_dir.name)
            manifest_path = map_dir / "manifest.json"
            manifest: dict[str, Any] = {}
            if manifest_path.is_file():
                try:
                    loaded = json.loads(manifest_path.read_text(encoding="utf-8"))
                    if isinstance(loaded, dict):
                        manifest = loaded
                except Exception:
                    manifest = {}
            now = time.time()
            record = {
                "schema": "agv_fleet_map_manifest_v1",
                "map_id": map_id,
                "map_version": max(1, int(manifest.get("map_version", 1))),
                "name": str(manifest.get("name") or map_id),
                "checksum": checksum,
                "source_yaml": str(manifest.get("source_yaml") or active_yaml.resolve()),
                "source_image": str(manifest.get("source_image") or image_path.resolve()),
                "active_yaml": str(active_yaml.resolve()),
                "active_image": str(image_path.resolve()),
                "created_at": float(manifest.get("created_at", now)),
                "updated_at": float(manifest.get("updated_at", now)),
            }
            _atomic_write_json(manifest_path, record)
            data.setdefault("maps", {})[map_id] = record
            self.save(data)
            print(f"[FleetMapRegistry] Đã nhận map thủ công hiện có: {map_id}")
            return record
        return None

    def _write_canonical_copy(
        self,
        map_id: str,
        version: int,
        source_yaml: Path,
        metadata: dict[str, Any],
        source_image: Path,
        checksum: str,
        name: str,
    ) -> dict[str, Any]:
        map_dir = self.root / map_id
        map_dir.mkdir(parents=True, exist_ok=True)

        image_suffix = source_image.suffix.lower() or ".pgm"
        canonical_image = map_dir / f"map{image_suffix}"
        canonical_yaml = map_dir / "active.yaml"
        manifest_path = map_dir / "manifest.json"

        shutil.copy2(source_image, canonical_image)
        active_metadata = dict(metadata)
        active_metadata["image"] = canonical_image.name
        canonical_yaml.write_text(
            yaml.safe_dump(active_metadata, sort_keys=False, allow_unicode=True),
            encoding="utf-8",
        )

        now = time.time()
        manifest = {
            "schema": "agv_fleet_map_manifest_v1",
            "map_id": map_id,
            "map_version": int(version),
            "name": str(name or map_id),
            "checksum": checksum,
            "source_yaml": str(source_yaml.resolve()),
            "source_image": str(source_image.resolve()),
            "active_yaml": str(canonical_yaml.resolve()),
            "active_image": str(canonical_image.resolve()),
            "updated_at": now,
        }
        previous = {}
        if manifest_path.exists():
            try:
                previous = json.loads(manifest_path.read_text(encoding="utf-8"))
            except Exception:
                previous = {}
        manifest["created_at"] = float(previous.get("created_at", now))
        _atomic_write_json(manifest_path, manifest)
        return manifest

    def register_new_map(self, yaml_path: str, name: str = "") -> dict[str, Any]:
        """Allocate a new Map ID for a newly saved Mapping result."""
        source_yaml = Path(yaml_path).expanduser().resolve()
        if not source_yaml.is_file():
            raise FileNotFoundError(T("Không tìm thấy map YAML: {}", source_yaml))
        checksum, metadata, source_image = _map_fingerprint(source_yaml)
        data = self.load()
        map_id = self.generate_id(data)
        version = 1
        record = self._write_canonical_copy(
            map_id=map_id,
            version=version,
            source_yaml=source_yaml,
            metadata=metadata,
            source_image=source_image,
            checksum=checksum,
            name=name or source_yaml.stem,
        )
        data.setdefault("maps", {})[map_id] = record
        self.save(data)
        print(
            f"[FleetMapRegistry] Đã tạo {map_id} v{version}: "
            f"{record['active_yaml']}"
        )
        return dict(record)

    def ensure_registered(
        self,
        yaml_path: str,
        name: str = "",
        preferred_map_id: str = "",
    ) -> dict[str, Any]:
        """Return an existing registration for identical map data or create one.

        Legacy routes containing only ``map_path`` are migrated automatically.
        If the YAML/image content is already registered, its existing Map ID is
        reused. Changed map content receives a new Map ID rather than silently
        reusing coordinates from an older map.
        """
        source_yaml = Path(yaml_path).expanduser().resolve()
        if not source_yaml.is_file():
            raise FileNotFoundError(T("Không tìm thấy map YAML: {}", source_yaml))
        checksum, metadata, source_image = _map_fingerprint(source_yaml)
        data = self.load()

        record: dict[str, Any] | None = None
        if preferred_map_id:
            selected_id = _normalize_map_id(preferred_map_id)
            candidate = data.get("maps", {}).get(selected_id)
            if isinstance(candidate, dict) and candidate.get("checksum") == checksum:
                record = candidate

        if record is None:
            record = self._find_by_checksum(data, checksum)
        if record is None:
            # Preserve manually registered maps such as M02101 even when an
            # older version of the project did not create registry.json.
            record = self._adopt_existing_directory(data, checksum)

        if record is not None:
            # Repair missing canonical files if needed.
            active_yaml = Path(str(record.get("active_yaml", ""))).expanduser()
            active_image = Path(str(record.get("active_image", ""))).expanduser()
            if not active_yaml.is_file() or not active_image.is_file():
                record = self._write_canonical_copy(
                    map_id=str(record["map_id"]),
                    version=max(1, int(record.get("map_version", 1))),
                    source_yaml=source_yaml,
                    metadata=metadata,
                    source_image=source_image,
                    checksum=checksum,
                    name=name or str(record.get("name") or source_yaml.stem),
                )
                data.setdefault("maps", {})[record["map_id"]] = record
                self.save(data)
            return dict(record)

        # The source path may have been overwritten with a genuinely different
        # map. Allocate a new ID so old routes remain bound to their old map.
        return self.register_new_map(str(source_yaml), name=name or source_yaml.stem)

    def get(self, map_id: str) -> dict[str, Any] | None:
        selected_id = _normalize_map_id(map_id)
        record = self.load().get("maps", {}).get(selected_id)
        if isinstance(record, dict):
            return dict(record)
        # A map received from the Fleet Server is installed by the Fleet Agent; if registry.json was being
        # written by another process at that moment, fall back to the manifest in the map folder.
        manifest = self.root / selected_id / "manifest.json"
        try:
            loaded = json.loads(manifest.read_text(encoding="utf-8"))
        except (OSError, ValueError):
            return None
        if isinstance(loaded, dict) and loaded.get("map_id") == selected_id \
                and (self.root / selected_id / "active.yaml").is_file():
            return loaded
        return None

    def list_maps(self) -> list[dict[str, Any]]:
        """All maps of this computer (registry + folders), newest first. Used by the Share-map dialog."""
        records: dict[str, dict[str, Any]] = {}
        for key, record in self.load().get("maps", {}).items():
            if isinstance(record, dict) and MAP_ID_RE.fullmatch(str(key)):
                records[str(key)] = dict(record)
        for folder in _map_dirs(self.root):
            if folder.name in records or not (folder / "active.yaml").is_file():
                continue
            try:
                loaded = json.loads((folder / "manifest.json").read_text(encoding="utf-8"))
            except (OSError, ValueError):
                loaded = {}
            records[folder.name] = {"map_id": folder.name, "name": folder.name, **(loaded if isinstance(loaded, dict) else {})}
        usable = [r for r in records.values() if (self.root / str(r.get("map_id", "")) / "active.yaml").is_file()]
        return sorted(usable, key=lambda r: float(r.get("updated_at", 0.0) or 0.0), reverse=True)

    def backfill_library_copies(self) -> int:
        """Export maps that were shared by an older HMI and never had a library copy (once; returns how many).

        A map whose library file the operator deleted later is NOT exported again: it already has ``library_yaml``.
        """
        try:
            from agv_fleet import map_share
        except ImportError:
            return 0
        done = 0
        for record in self.list_maps():
            map_id = str(record.get("map_id", ""))
            if not record.get("shared") or record.get("library_yaml"):
                continue
            try:
                path = map_share.export_to_library(self.root / map_id, self.library_dir, map_id)
                map_share.set_library_path(self.root, map_id, path)
                done += 1
            except (OSError, ValueError) as exc:
                print(f"[FleetMapRegistry] Không xuất {map_id} vào thư viện map: {exc}")
        return done

    def find_shared_by_checksum(self, checksum: str) -> dict[str, Any] | None:
        """The shared map (if any) whose content is identical to ``checksum`` - used to warn about duplicates."""
        found = [r for r in self.list_maps() if r.get("shared") and r.get("checksum") == checksum]
        return max(found, key=lambda r: float(r.get("shared_at", 0.0) or 0.0)) if found else None

    def library_links(self) -> dict[str, dict[str, Any]]:
        """Resolved library yaml path -> how it relates to the Fleet.

        ``{"kind": "fleet"|"original", "map_id", "description", "map_date", "source_name"}``:

        * ``fleet``    - the copy ``<MAP_ID>.yaml`` created by sharing / receiving a map;
        * ``original`` - the file a map was shared FROM (e.g. ``phong_hop.yaml``), so its Fleet id is visible.
        """
        links: dict[str, dict[str, Any]] = {}
        shared = [r for r in self.list_maps() if r.get("shared")]
        shared.sort(key=lambda r: float(r.get("shared_at", 0.0) or 0.0))       # newest wins below
        for record in shared:
            info = {
                "map_id": str(record.get("map_id", "")),
                "description": str(record.get("description", "")),
                "map_date": str(record.get("map_date", "")),
                "source_name": str(record.get("source_name", "")),
            }
            library_yaml = str(record.get("library_yaml") or "")
            if record.get("origin") != "fleet":
                source = str(record.get("source_yaml") or "")
                if source:
                    links[str(Path(source).resolve())] = {"kind": "original", **info}
            if library_yaml:
                links[str(Path(library_yaml).resolve())] = {"kind": "fleet", **info}
        return links

    def shared_map_ids(self) -> list[str]:
        """Ids of the maps this computer shares (or received) through the Fleet Server, newest first."""
        found = [r for r in self.list_maps() if r.get("shared")]
        found.sort(key=lambda r: float(r.get("shared_at", 0.0) or 0.0), reverse=True)
        return [str(r["map_id"]) for r in found]

    def register_shared_map(
        self,
        yaml_path: str,
        agv_code: str,
        map_date: Any,
        description: str,
    ) -> dict[str, Any]:
        """Copy a map into the repository under a NEW shared id (AGV code + date + description).

        The map becomes visible to the Fleet Server node, which publishes it to every robot. The id is made
        unique automatically (suffix -2, -3 ...) when the same AGV already shared a map that day with the same
        description. Requires the ``agv_fleet`` package (shared with the Fleet Server / Agent).
        """
        try:
            from agv_fleet import map_share
        except ImportError as exc:  # pragma: no cover - depends on the ROS workspace being sourced
            raise RuntimeError(
                T("Không import được gói agv_fleet. Hãy build workspace và source install/setup trước khi mở HMI.")
            ) from exc

        source_yaml = Path(yaml_path).expanduser().resolve()
        if not source_yaml.is_file():
            raise FileNotFoundError(T("Không tìm thấy map YAML: {}", source_yaml))
        description = map_share.clean_description(description)
        checksum, metadata, source_image = _map_fingerprint(source_yaml)
        data = self.load()
        existing = set(data.get("maps", {})) | {p.name for p in _map_dirs(self.root)}
        map_id = map_share.make_map_id(agv_code, map_date, description, existing)

        folder = self.root / map_id
        try:
            self._write_canonical_copy(
                map_id=map_id, version=1, source_yaml=source_yaml, metadata=metadata,
                source_image=source_image, checksum=checksum, name=description,
            )
            manifest = map_share.finalize_share(
                folder, map_id=map_id, agv_code=agv_code, map_date=map_date, description=description,
                source_name=source_yaml.name,
            )
            library_yaml = map_share.export_to_library(folder, self.library_dir, map_id)
        except Exception:
            shutil.rmtree(folder, ignore_errors=True)       # never leave a half-shared map behind
            raise
        manifest = map_share.set_library_path(self.root, map_id, library_yaml)
        data = self.load()
        data.setdefault("maps", {})[map_id] = manifest
        self.save(data)
        print(f"[FleetMapRegistry] Đã chia sẻ map {map_id} ({manifest['bundle_size']} bytes)")
        return dict(manifest)
