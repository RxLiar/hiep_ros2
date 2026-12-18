"""Shared-map support for the AGV fleet (stdlib only, no ROS imports, unit-testable).

Workflow
--------
1. On the Fleet Server computer the HMI ("Share map" button) registers a map under a *shared map id*
   ``<AGV CODE>_<YYYYMMDD>_<DESCRIPTION>`` and calls :func:`finalize_share`, which writes
   ``share_bundle.zip`` + manifest into ``~/.agv_hmi/fleet_maps/<MAP_ID>/``.
2. The Fleet Server node (:class:`MapShareServer`) scans that folder, publishes the catalog on
   ``/fleet/map_catalog`` and streams chunks on ``/fleet/map_chunk`` when a robot asks on ``/fleet/map_request``.
3. Every Fleet Agent (:class:`MapSyncClient`) compares the catalog with its own ``fleet_maps`` folder and
   downloads / installs whatever is missing - automatically, the operator cannot decline it.

Every shared map is also exported to the HMI map library (``~/maps/<MAP_ID>.yaml``) so that the file name there
IS the Fleet map id on every computer (Map Library, "Use in Nav", Fleet Monitor all show the same name).

Maps are never activated for navigation by this module: it only makes them available on the robot.
"""
from __future__ import annotations

import base64
import binascii
import hashlib
import io
import json
import math
import os
import re
import shutil
import tempfile
import time
import unicodedata
import zipfile
from datetime import date, datetime
from pathlib import Path
from typing import Any, Callable, Iterable

from .protocol import MAP_ID_RE, ROBOT_ID_RE, validate_map_id

FLEET_MAP_ROOT = Path.home() / ".agv_hmi" / "fleet_maps"
LIBRARY_DIR = Path.home() / "maps"          # the HMI "Map library" folder
BUNDLE_NAME = "share_bundle.zip"
MANIFEST_NAME = "manifest.json"
MANIFEST_SCHEMA = "agv_fleet_map_manifest_v1"
REGISTRY_SCHEMA = "agv_fleet_map_registry_v1"
CATALOG_SCHEMA = "agv_fleet_map_catalog_v1"
CHUNK_SCHEMA = "agv_fleet_map_chunk_v1"
REQUEST_SCHEMA = "agv_fleet_map_request_v1"

CHUNK_BYTES = 24 * 1024                 # raw bytes per chunk (about 32 KB once base64 encoded)
MAX_BUNDLE_BYTES = 64 * 1024 * 1024
MAX_UNPACKED_BYTES = 256 * 1024 * 1024
MAX_CATALOG_ENTRIES = 50
MAX_DESCRIPTION_LEN = 60
MAX_SLUG_LEN = 40
IMAGE_SUFFIXES = (".pgm", ".png", ".jpg", ".jpeg", ".bmp")
_SHA_RE = re.compile(r"^[0-9a-f]{64}$")

Logger = Callable[[str], None]


# --------------------------------------------------------------------------------------------------
# Map id:  <AGV CODE>_<YYYYMMDD>_<DESCRIPTION>
# --------------------------------------------------------------------------------------------------
def slugify(text: str, max_len: int = MAX_SLUG_LEN) -> str:
    """'Kho A - tầng 1' -> 'KHO-A-TANG-1' (ASCII, upper case, digits and '-' only)."""
    text = str(text or "").replace("đ", "d").replace("Đ", "D")
    text = unicodedata.normalize("NFKD", text)
    text = "".join(ch for ch in text if not unicodedata.combining(ch))
    text = re.sub(r"[^A-Za-z0-9]+", "-", text).strip("-").upper()
    return text[:max_len].strip("-")


def normalize_agv_code(value: str) -> str:
    code = re.sub(r"\s+", "", str(value or "")).upper()
    if not ROBOT_ID_RE.fullmatch(code):
        raise ValueError("AGV code must be 3-32 characters: letters/digits/_/-, starting with a letter")
    return code


def parse_date(value: Any) -> date:
    if isinstance(value, datetime):
        return value.date()
    if isinstance(value, date):
        return value
    text = str(value or "").strip()
    for fmt in ("%Y-%m-%d", "%Y%m%d", "%d/%m/%Y"):
        try:
            return datetime.strptime(text, fmt).date()
        except ValueError:
            continue
    raise ValueError(f"invalid date: {value!r} (use YYYY-MM-DD)")


def make_map_id(agv_code: str, map_date: Any, description: str, existing: Iterable[str] = ()) -> str:
    """Build the shared map id; a numeric suffix ('-2', '-3', ...) keeps it unique among ``existing``."""
    code = normalize_agv_code(agv_code)
    day = parse_date(map_date)
    slug = slugify(description) or "MAP"       # e.g. a description written only in Korean/Chinese
    taken = {str(x).strip().upper() for x in existing}
    prefix = f"{code}_{day:%Y%m%d}_"
    for n in range(1, 1000):
        suffix = "" if n == 1 else f"-{n}"
        candidate = prefix + slug[: MAX_SLUG_LEN - len(suffix)].rstrip("-") + suffix
        if candidate not in taken:
            if not MAP_ID_RE.fullmatch(candidate):
                raise ValueError(f"cannot build a valid map id from {candidate!r}")
            return candidate
    raise RuntimeError("too many maps with the same AGV code, date and description")


def clean_description(text: str) -> str:
    desc = re.sub(r"\s+", " ", str(text or "")).strip()
    if not desc:
        raise ValueError("map description is required")
    return desc[:MAX_DESCRIPTION_LEN]


# --------------------------------------------------------------------------------------------------
# Small file helpers
# --------------------------------------------------------------------------------------------------
def _atomic_write_bytes(path: Path, data: bytes) -> None:
    path.parent.mkdir(parents=True, exist_ok=True)
    fd, tmp = tempfile.mkstemp(prefix=f".{path.name}.", suffix=".tmp", dir=str(path.parent))
    try:
        with os.fdopen(fd, "wb") as handle:
            handle.write(data)
            handle.flush()
            os.fsync(handle.fileno())
        os.replace(tmp, path)
    finally:
        if os.path.exists(tmp):
            os.unlink(tmp)


def _atomic_write_json(path: Path, data: dict[str, Any]) -> None:
    _atomic_write_bytes(path, json.dumps(data, ensure_ascii=False, indent=2).encode("utf-8"))


def _read_json(path: Path) -> dict[str, Any]:
    try:
        data = json.loads(path.read_text(encoding="utf-8"))
        return data if isinstance(data, dict) else {}
    except (OSError, ValueError):
        return {}


def sha256_file(path: Path) -> str:
    digest = hashlib.sha256()
    with path.open("rb") as handle:
        for block in iter(lambda: handle.read(1024 * 1024), b""):
            digest.update(block)
    return digest.hexdigest()


def register_record(root: Path, record: dict[str, Any]) -> None:
    """Add/replace one map in ``registry.json`` (same layout the HMI registry uses)."""
    path = root / "registry.json"
    data = _read_json(path)
    maps = data.get("maps")
    if not isinstance(maps, dict):
        maps = {}
    maps[str(record["map_id"])] = record
    data["maps"] = maps
    data["schema"] = REGISTRY_SCHEMA
    _atomic_write_json(path, data)


def find_image(map_dir: Path) -> Path:
    for suffix in IMAGE_SUFFIXES:
        candidate = map_dir / f"map{suffix}"
        if candidate.is_file():
            return candidate
    raise FileNotFoundError(f"no map image (map.pgm / map.png ...) in {map_dir}")


def library_yaml_path(library_dir: str | os.PathLike[str], map_id: str) -> Path:
    return Path(library_dir).expanduser() / f"{validate_map_id(map_id)}.yaml"


def export_to_library(map_dir: Path, library_dir: str | os.PathLike[str], map_id: str) -> Path:
    """Copy a map into the HMI map library as ``<MAP_ID>.yaml`` + ``<MAP_ID>.<image ext>``.

    The file name carries the Fleet map id, so the same name identifies the map on every computer.
    An existing file is never overwritten (the operator may have edited it). The yaml is written last, so the
    library never lists a map whose image is missing. Returns the yaml path.
    """
    map_dir = Path(map_dir)
    dest_yaml = library_yaml_path(library_dir, map_id)
    if dest_yaml.exists():
        return dest_yaml
    image = find_image(map_dir)
    text = (map_dir / "active.yaml").read_text(encoding="utf-8")
    dest_image = dest_yaml.with_suffix(image.suffix.lower())
    text, count = re.subn(r"(?m)^image:.*$", f"image: {dest_image.name}", text, count=1)
    if count != 1:
        raise ValueError("active.yaml has no 'image:' line")
    dest_yaml.parent.mkdir(parents=True, exist_ok=True)
    if not dest_image.exists():
        _atomic_write_bytes(dest_image, image.read_bytes())
    _atomic_write_bytes(dest_yaml, text.encode("utf-8"))
    return dest_yaml


def set_library_path(root: Path, map_id: str, library_yaml: Path) -> dict[str, Any]:
    """Remember where the library copy of a map lives (manifest + registry); returns the manifest."""
    root = Path(root)
    manifest_path = root / validate_map_id(map_id) / MANIFEST_NAME
    manifest = _read_json(manifest_path)
    manifest["library_yaml"] = str(library_yaml)
    _atomic_write_json(manifest_path, manifest)
    register_record(root, manifest)
    return manifest


# --------------------------------------------------------------------------------------------------
# Bundle (one zip: active.yaml + map image), deterministic so the same map always has the same sha256
# --------------------------------------------------------------------------------------------------
def build_bundle(active_yaml: Path, image: Path) -> bytes:
    buf = io.BytesIO()
    with zipfile.ZipFile(buf, "w", zipfile.ZIP_DEFLATED, compresslevel=6) as archive:
        for name, path in (("active.yaml", active_yaml), (image.name, image)):
            info = zipfile.ZipInfo(name, date_time=(2020, 1, 1, 0, 0, 0))
            info.compress_type = zipfile.ZIP_DEFLATED
            info.external_attr = 0o644 << 16
            archive.writestr(info, path.read_bytes())
    return buf.getvalue()


def finalize_share(
    map_dir: Path,
    *,
    map_id: str,
    agv_code: str,
    map_date: Any,
    description: str,
    source_name: str = "",
    now: float | None = None,
) -> dict[str, Any]:
    """Turn ``<root>/<map_id>/`` (active.yaml + map.<ext> + manifest.json) into a shared map.

    Writes ``share_bundle.zip`` and the sharing fields of the manifest; returns the updated manifest.
    """
    map_dir = Path(map_dir)
    map_id = validate_map_id(map_id)
    yaml_path = map_dir / "active.yaml"
    if not yaml_path.is_file():
        raise FileNotFoundError(f"missing {yaml_path}")
    image = find_image(map_dir)
    bundle = build_bundle(yaml_path, image)
    if len(bundle) > MAX_BUNDLE_BYTES:
        raise ValueError(f"map is too large to share ({len(bundle) // (1024 * 1024)} MB, limit "
                         f"{MAX_BUNDLE_BYTES // (1024 * 1024)} MB)")
    _atomic_write_bytes(map_dir / BUNDLE_NAME, bundle)

    manifest = _read_json(map_dir / MANIFEST_NAME)
    manifest.update({
        "schema": MANIFEST_SCHEMA,
        "map_id": map_id,
        "shared": True,
        "origin": "local",
        "agv_code": normalize_agv_code(agv_code),
        "map_date": parse_date(map_date).isoformat(),
        "description": clean_description(description),
        "source_name": str(source_name or "")[:120],      # file name the map had where it was shared from
        "shared_at": float(now if now is not None else time.time()),
        "bundle_sha256": hashlib.sha256(bundle).hexdigest(),
        "bundle_size": len(bundle),
    })
    _atomic_write_json(map_dir / MANIFEST_NAME, manifest)
    return manifest


# --------------------------------------------------------------------------------------------------
# Server side: catalog + chunk streaming
# --------------------------------------------------------------------------------------------------
def _entry_from_manifest(manifest: dict[str, Any], chunk_bytes: int) -> dict[str, Any]:
    size = int(manifest["bundle_size"])
    return {
        "map_id": validate_map_id(manifest["map_id"]),
        "agv_code": str(manifest.get("agv_code", "")),
        "map_date": str(manifest.get("map_date", "")),
        "description": str(manifest.get("description", "")),
        "source_name": str(manifest.get("source_name", ""))[:120],
        "shared_at": float(manifest.get("shared_at", 0.0)),
        "checksum": str(manifest.get("checksum", "")),
        "bundle_sha256": str(manifest["bundle_sha256"]).lower(),
        "bundle_size": size,
        "chunks": max(1, math.ceil(size / chunk_bytes)),
    }


class MapShareServer:
    """Reads the shared maps of this computer, builds the catalog and streams chunks on request."""

    def __init__(
        self,
        root: str | os.PathLike[str] = FLEET_MAP_ROOT,
        *,
        chunk_bytes: int = CHUNK_BYTES,
        request_cooldown: float = 1.0,
        log: Logger | None = None,
    ) -> None:
        self.root = Path(root).expanduser()
        self.chunk_bytes = int(chunk_bytes)
        self.request_cooldown = float(request_cooldown)
        self._log = log or (lambda _m: None)
        self.entries: dict[str, dict[str, Any]] = {}
        self._hash_cache: dict[str, tuple[int, int, str]] = {}
        self._warned: set[str] = set()
        self._signature = ""
        self._queue: list[dict[str, Any]] = []
        self._finished_at: dict[str, float] = {}

    # -- catalog ----------------------------------------------------------------------------------
    def _bundle_sha(self, path: Path) -> str:
        stat = path.stat()
        cached = self._hash_cache.get(str(path))
        if cached and cached[0] == stat.st_size and cached[1] == stat.st_mtime_ns:
            return cached[2]
        sha = sha256_file(path)
        self._hash_cache[str(path)] = (stat.st_size, stat.st_mtime_ns, sha)
        return sha

    def _warn_once(self, key: str, message: str) -> None:
        if key not in self._warned:
            self._warned.add(key)
            self._log(message)

    def scan(self) -> bool:
        """Re-read the shared maps. Returns True when the catalog changed (and must be re-published)."""
        found: dict[str, dict[str, Any]] = {}
        try:
            children = sorted(self.root.iterdir()) if self.root.is_dir() else []
        except OSError:
            children = []
        for folder in children:
            if not folder.is_dir() or folder.name.startswith("."):
                continue
            manifest_path, bundle_path = folder / MANIFEST_NAME, folder / BUNDLE_NAME
            if not manifest_path.is_file() or not bundle_path.is_file():
                continue
            manifest = _read_json(manifest_path)
            if not manifest.get("shared") or manifest.get("origin") == "fleet":
                continue
            try:
                entry = _entry_from_manifest(manifest, self.chunk_bytes)
                if entry["map_id"] != folder.name:
                    raise ValueError("map_id does not match its folder name")
                if not _SHA_RE.fullmatch(entry["bundle_sha256"]):
                    raise ValueError("bad bundle_sha256")
                if bundle_path.stat().st_size != entry["bundle_size"]:
                    raise ValueError("bundle size differs from the manifest")
                if self._bundle_sha(bundle_path) != entry["bundle_sha256"]:
                    raise ValueError("bundle sha256 differs from the manifest")
            except (KeyError, ValueError, OSError) as exc:
                self._warn_once(folder.name + str(exc), f"Ignoring shared map {folder.name}: {exc}")
                continue
            found[entry["map_id"]] = entry

        newest_first = sorted(found.values(), key=lambda e: (e["shared_at"], e["map_id"]), reverse=True)
        keep = {e["map_id"] for e in newest_first[:MAX_CATALOG_ENTRIES]}
        self.entries = {k: v for k, v in found.items() if k in keep}
        signature = json.dumps(self.public_entries(MAX_CATALOG_ENTRIES), sort_keys=True)
        changed = signature != self._signature
        self._signature = signature
        return changed

    def public_entries(self, limit: int = MAX_CATALOG_ENTRIES) -> list[dict[str, Any]]:
        """Entries, newest first."""
        ordered = sorted(self.entries.values(), key=lambda e: (e["shared_at"], e["map_id"]), reverse=True)
        return [dict(e) for e in ordered[:limit]]

    @property
    def latest(self) -> str:
        entries = self.public_entries(1)
        return entries[0]["map_id"] if entries else ""

    def catalog_json(self) -> str:
        return json.dumps(
            {
                "schema": CATALOG_SCHEMA,
                "generated_at": time.time(),
                "latest": self.latest,
                "maps": self.public_entries(),
            },
            ensure_ascii=False,
            separators=(",", ":"),
        )

    # -- requests / chunks ------------------------------------------------------------------------
    def handle_request(self, text: str, now: float) -> str:
        """Queue a download. Returns: queued | busy | cooldown | unknown | invalid."""
        try:
            data = json.loads(text)
            if not isinstance(data, dict):
                raise ValueError("not an object")
            map_id = validate_map_id(data.get("map_id", ""))
        except (ValueError, TypeError):
            return "invalid"
        entry = self.entries.get(map_id)
        if entry is None:
            return "unknown"
        sha = str(data.get("sha256", "")).lower()
        if sha and sha != entry["bundle_sha256"]:
            return "unknown"
        if any(item["map_id"] == map_id for item in self._queue):
            return "busy"
        if now - self._finished_at.get(map_id, -1e9) < self.request_cooldown:
            return "cooldown"
        try:
            payload = (self.root / map_id / BUNDLE_NAME).read_bytes()
        except OSError as exc:
            self._log(f"Cannot read bundle of {map_id}: {exc}")
            return "unknown"
        if hashlib.sha256(payload).hexdigest() != entry["bundle_sha256"]:
            self._log(f"Bundle of {map_id} changed on disk; refusing to send it")
            return "unknown"
        self._queue.append({"map_id": map_id, "entry": entry, "data": payload, "next": 0})
        return "queued"

    @property
    def sending(self) -> bool:
        return bool(self._queue)

    def pop_chunks(self, count: int, now: float) -> list[str]:
        """Up to ``count`` chunk messages (JSON strings), taken from the queue in order."""
        out: list[str] = []
        while self._queue and len(out) < max(1, int(count)):
            job = self._queue[0]
            entry, data, index = job["entry"], job["data"], job["next"]
            piece = data[index * self.chunk_bytes:(index + 1) * self.chunk_bytes]
            out.append(json.dumps(
                {
                    "schema": CHUNK_SCHEMA,
                    "map_id": entry["map_id"],
                    "sha256": entry["bundle_sha256"],
                    "index": index,
                    "total": entry["chunks"],
                    "data": base64.b64encode(piece).decode("ascii"),
                },
                separators=(",", ":"),
            ))
            job["next"] += 1
            if job["next"] >= entry["chunks"]:
                self._finished_at[entry["map_id"]] = now
                self._queue.pop(0)
        return out


# --------------------------------------------------------------------------------------------------
# Client side: safe install + automatic synchronisation
# --------------------------------------------------------------------------------------------------
def install_bundle(
    root: Path,
    entry: dict[str, Any],
    data: bytes,
    now: float | None = None,
    library_dir: str | os.PathLike[str] | None = None,
) -> dict[str, Any]:
    """Verify and install a received bundle under ``<root>/<map_id>/``; returns the manifest written.

    With ``library_dir`` the map is also exported there as ``<MAP_ID>.yaml`` (see :func:`export_to_library`).
    """
    root = Path(root)
    map_id = validate_map_id(entry.get("map_id", ""))
    expected = str(entry.get("bundle_sha256", "")).lower()
    if len(data) > MAX_BUNDLE_BYTES:
        raise ValueError("bundle is larger than the allowed maximum")
    if hashlib.sha256(data).hexdigest() != expected:
        raise ValueError("sha256 mismatch - the download is corrupted")

    try:
        archive = zipfile.ZipFile(io.BytesIO(data))
    except zipfile.BadZipFile as exc:
        raise ValueError(f"bundle is not a valid zip: {exc}") from exc
    with archive:
        infos = archive.infolist()
        names = [info.filename for info in infos]
        images = [n for n in names if n.startswith("map") and Path(n).suffix.lower() in IMAGE_SUFFIXES
                  and n == f"map{Path(n).suffix.lower()}"]
        if sorted(names) != sorted(["active.yaml", *images]) or len(images) != 1:
            raise ValueError(f"unexpected bundle content: {names}")
        if sum(info.file_size for info in infos) > MAX_UNPACKED_BYTES:
            raise ValueError("bundle expands to more than the allowed size")
        files = {info.filename: archive.read(info.filename) for info in infos}

    image_name = images[0]
    stamp = float(now if now is not None else time.time())
    final = root / map_id
    stage = root / f".{map_id}.part-{os.getpid()}"
    shutil.rmtree(stage, ignore_errors=True)
    stage.mkdir(parents=True, exist_ok=True)
    try:
        for name, payload in files.items():
            (stage / name).write_bytes(payload)
        record = {
            "schema": MANIFEST_SCHEMA,
            "map_id": map_id,
            "map_version": 1,
            "name": str(entry.get("description") or map_id),
            "checksum": str(entry.get("checksum", "")),
            "source_yaml": str(final / "active.yaml"),
            "source_image": str(final / image_name),
            "active_yaml": str(final / "active.yaml"),
            "active_image": str(final / image_name),
            "created_at": stamp,
            "updated_at": stamp,
            "shared": True,
            "origin": "fleet",
            "agv_code": str(entry.get("agv_code", "")),
            "map_date": str(entry.get("map_date", "")),
            "description": str(entry.get("description", "")),
            "source_name": str(entry.get("source_name", "")),
            "shared_at": float(entry.get("shared_at", 0.0)),
            "bundle_sha256": expected,
            "bundle_size": len(data),
            "received_at": stamp,
        }
        _atomic_write_json(stage / MANIFEST_NAME, record)
        old = None
        if final.exists():
            old = root / f".{map_id}.old-{os.getpid()}"
            shutil.rmtree(old, ignore_errors=True)
            os.replace(final, old)
        os.replace(stage, final)
        if old is not None:
            shutil.rmtree(old, ignore_errors=True)
    finally:
        shutil.rmtree(stage, ignore_errors=True)
    register_record(root, record)
    if library_dir:
        try:
            record = set_library_path(root, map_id, export_to_library(final, library_dir, map_id))
        except (OSError, ValueError):
            pass                       # the map is installed; only the library copy failed (retried on the next catalog)
    return record


def _clean_catalog_entry(raw: Any) -> dict[str, Any] | None:
    if not isinstance(raw, dict):
        return None
    try:
        map_id = validate_map_id(raw.get("map_id", ""))
        sha = str(raw.get("bundle_sha256", "")).lower()
        size = int(raw.get("bundle_size", 0))
        if not _SHA_RE.fullmatch(sha) or not 0 < size <= MAX_BUNDLE_BYTES:
            return None
        return {
            "map_id": map_id,
            "agv_code": str(raw.get("agv_code", "")),
            "map_date": str(raw.get("map_date", "")),
            "description": str(raw.get("description", ""))[:MAX_DESCRIPTION_LEN * 2],
            "source_name": str(raw.get("source_name", ""))[:120],
            "shared_at": float(raw.get("shared_at", 0.0)),
            "checksum": str(raw.get("checksum", "")),
            "bundle_sha256": sha,
            "bundle_size": size,
            "chunks": max(1, int(raw.get("chunks", 0)) or 1),
        }
    except (TypeError, ValueError):
        return None


class MapSyncClient:
    """Keeps this robot's ``fleet_maps`` folder in step with the server catalog (mandatory sync)."""

    def __init__(
        self,
        root: str | os.PathLike[str] = FLEET_MAP_ROOT,
        *,
        send_request: Callable[[str, str], None],
        log: Logger | None = None,
        on_event: Callable[[str, str, str], None] | None = None,
        clock: Callable[[], float] = time.monotonic,
        library_dir: str | os.PathLike[str] | None = None,
        progress_timeout: float = 10.0,
        max_retries: int = 5,
        error_backoff: float = 60.0,
    ) -> None:
        self.root = Path(root).expanduser()
        self._send_request = send_request
        self._log = log or (lambda _m: None)
        self._on_event = on_event or (lambda _t, _m, _id: None)
        self._clock = clock
        self.library_dir = Path(library_dir).expanduser() if library_dir else None
        self.progress_timeout = float(progress_timeout)
        self.max_retries = int(max_retries)
        self.error_backoff = float(error_backoff)
        self.entries: dict[str, dict[str, Any]] = {}
        self.latest = ""
        self._active: dict[str, Any] | None = None
        self._blocked_until: dict[str, float] = {}
        self._have_catalog = False
        self._failed = False

    # -- what is already installed ----------------------------------------------------------------
    def is_installed(self, entry: dict[str, Any]) -> bool:
        folder = self.root / entry["map_id"]
        if not (folder / "active.yaml").is_file():
            return False
        return _read_json(folder / MANIFEST_NAME).get("bundle_sha256") == entry["bundle_sha256"]

    def _ordered(self) -> list[dict[str, Any]]:
        return sorted(self.entries.values(), key=lambda e: (e["map_id"] == self.latest, e["shared_at"]), reverse=True)

    def missing(self) -> list[dict[str, Any]]:
        return [e for e in self._ordered() if not self.is_installed(e)]

    def installed_ids(self, limit: int = 12) -> list[str]:
        return [e["map_id"] for e in self._ordered() if self.is_installed(e)][:limit]

    def status(self) -> dict[str, Any]:
        if self._active is not None:
            total = max(1, self._active["total"])
            state, percent = "downloading", int(100 * len(self._active["chunks"]) / total)
        elif not self._have_catalog:
            state, percent = "", 0
        elif self.missing():
            state, percent = ("error" if self._failed else "downloading"), 0
        else:
            state, percent = "synced", 100
        return {"state": state, "percent": percent, "latest": self.latest, "installed": self.installed_ids()}

    # -- inputs -----------------------------------------------------------------------------------
    def on_catalog(self, text: str) -> None:
        try:
            data = json.loads(text)
            if not isinstance(data, dict) or data.get("schema") != CATALOG_SCHEMA:
                raise ValueError("unknown catalog schema")
            entries = {}
            for raw in data.get("maps", []):
                entry = _clean_catalog_entry(raw)
                if entry is not None:
                    entries[entry["map_id"]] = entry
        except (ValueError, TypeError) as exc:
            self._log(f"Ignoring invalid /fleet/map_catalog: {exc}")
            return
        self.entries = entries
        latest = str(data.get("latest", ""))
        self.latest = latest if latest in entries else (self._ordered()[0]["map_id"] if entries else "")
        self._have_catalog = True
        if self._active is not None and self._active["map_id"] not in entries:
            self._active = None           # the server withdrew that map
        self._ensure_library_copies()
        self._kick()

    def on_chunk(self, text: str) -> None:
        job = self._active
        if job is None:
            return
        try:
            data = json.loads(text)
            if data.get("schema") != CHUNK_SCHEMA or data.get("map_id") != job["map_id"] \
                    or str(data.get("sha256", "")).lower() != job["sha"]:
                return
            total, index = int(data["total"]), int(data["index"])
            if total != job["total"] or not 0 <= index < total:
                return
            payload = base64.b64decode(str(data["data"]), validate=True)
        except (ValueError, TypeError, KeyError, binascii.Error):
            return
        if len(payload) > CHUNK_BYTES * 2:
            return
        if index not in job["chunks"]:
            job["chunks"][index] = payload
            job["last_progress"] = self._clock()
        if len(job["chunks"]) == job["total"]:
            self._complete(job)

    def _ensure_library_copies(self) -> None:
        """Re-create ``~/maps/<MAP_ID>.yaml`` for installed maps whose library copy was deleted."""
        if self.library_dir is None:
            return
        for entry in self.entries.values():
            if not self.is_installed(entry) or library_yaml_path(self.library_dir, entry["map_id"]).exists():
                continue
            try:
                path = export_to_library(self.root / entry["map_id"], self.library_dir, entry["map_id"])
                set_library_path(self.root, entry["map_id"], path)
                self._log(f"Map {entry['map_id']}: library copy restored in {path}")
            except (OSError, ValueError) as exc:
                self._log(f"Map {entry['map_id']}: cannot export to the map library: {exc}")

    # -- state machine ----------------------------------------------------------------------------
    def tick(self) -> None:
        job = self._active
        if job is None:
            self._kick()
            return
        if self._clock() - job["last_progress"] <= self.progress_timeout:
            return
        job["retries"] += 1
        if job["retries"] > self.max_retries:
            self._fail(job, "no data received from the Fleet Server")
            return
        self._log(f"Map {job['map_id']}: no progress, asking again ({job['retries']}/{self.max_retries})")
        job["last_progress"] = self._clock()
        self._send_request(job["map_id"], job["sha"])

    def _kick(self) -> None:
        if self._active is not None:
            return
        now = self._clock()
        for entry in self.missing():
            if self._blocked_until.get(entry["map_id"], 0.0) > now:
                continue
            self._active = {
                "map_id": entry["map_id"], "sha": entry["bundle_sha256"], "entry": entry,
                "total": entry["chunks"], "chunks": {}, "last_progress": now, "retries": 0,
            }
            self._failed = False
            self._log(f"New shared map {entry['map_id']} ({entry['description']}): downloading")
            self._send_request(entry["map_id"], entry["bundle_sha256"])
            return

    def _fail(self, job: dict[str, Any], reason: str) -> None:
        self._log(f"Map {job['map_id']}: {reason}; will retry in {self.error_backoff:.0f}s")
        self._blocked_until[job["map_id"]] = self._clock() + self.error_backoff
        self._failed = True
        self._active = None
        self._on_event("map_sync_failed", f"Cannot receive map {job['map_id']}: {reason}", job["map_id"])
        self._kick()

    def _complete(self, job: dict[str, Any]) -> None:
        data = b"".join(job["chunks"][i] for i in range(job["total"]))
        try:
            install_bundle(self.root, job["entry"], data, library_dir=self.library_dir)
        except (ValueError, OSError) as exc:
            job["chunks"].clear()
            job["retries"] += 1
            if job["retries"] > self.max_retries:
                self._fail(job, f"install failed: {exc}")
            else:
                self._log(f"Map {job['map_id']}: {exc}; downloading again")
                job["last_progress"] = self._clock()
                self._send_request(job["map_id"], job["sha"])
            return
        self._log(f"Map {job['map_id']} installed in {self.root / job['map_id']}")
        self._on_event("map_received", f"Received shared map {job['map_id']}", job["map_id"])
        self._active = None
        self._failed = False
        self._kick()


def make_request(robot_id: str, map_id: str, sha256: str) -> str:
    return json.dumps(
        {"schema": REQUEST_SCHEMA, "robot_id": robot_id, "map_id": map_id, "sha256": sha256, "stamp": time.time()},
        separators=(",", ":"),
    )
