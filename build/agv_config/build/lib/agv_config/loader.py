"""loader.py - find, merge, validate and fingerprint the configuration of one robot.

Three layers, later ones win:
    models/<MODEL>.yaml     defaults of the product line
    robots/<ROBOT_ID>.yaml  this robot (names its model with `model:`)
    overrides (optional)    run-time changes from the HMI / an engineer; only OVERRIDABLE_PREFIXES keys
The result is validated against schema.SCHEMA and gets a sha256 `config_hash`.
"""
from __future__ import annotations

import copy
import hashlib
import json
import os
from dataclasses import dataclass, field

import yaml

from agv_config import derive as D
from agv_config import schema as S

CONFIG_ENV = "AGV_CONFIG_DIR"


class ConfigError(Exception):
    """The configuration cannot be used. `.errors` lists every problem (not only the first)."""

    def __init__(self, errors: list[str]):
        super().__init__("; ".join(errors[:3]) + (f" (+{len(errors) - 3} lỗi nữa)" if len(errors) > 3 else ""))
        self.errors = list(errors)


@dataclass
class Resolved:
    robot_id: str
    data: dict                              # validated, with defaults
    derived: dict
    warnings: list[str]
    sources: list[dict] = field(default_factory=list)       # [{"path":..., "sha256":...}]
    config_hash: str = ""

    @property
    def short_hash(self) -> str:
        return self.config_hash[:12]


def default_config_root(explicit: str | None = None) -> str:
    """explicit argument > $AGV_CONFIG_DIR > installed share/agv_config/config > ./config of the source tree."""
    if explicit:
        return os.path.abspath(os.path.expanduser(explicit))
    if os.environ.get(CONFIG_ENV):
        return os.path.abspath(os.path.expanduser(os.environ[CONFIG_ENV]))
    try:
        from ament_index_python.packages import get_package_share_directory
        return os.path.join(get_package_share_directory("agv_config"), "config")
    except Exception:
        return os.path.join(os.path.dirname(os.path.dirname(os.path.abspath(__file__))), "config")


def _sha256_file(path: str) -> str:
    h = hashlib.sha256()
    with open(path, "rb") as fh:
        h.update(fh.read())
    return h.hexdigest()


def _read_yaml(path: str) -> dict:
    try:
        with open(path, "r", encoding="utf-8") as fh:
            data = yaml.safe_load(fh)
    except FileNotFoundError:
        raise ConfigError([f"không thấy file cấu hình: {path}"]) from None
    except yaml.YAMLError as exc:
        raise ConfigError([f"{path}: YAML sai cú pháp ({exc})"]) from None
    if data is None:
        return {}
    if not isinstance(data, dict):
        raise ConfigError([f"{path}: nội dung phải là một mapping YAML"])
    return data


def deep_merge(base: dict, over: dict) -> dict:
    """Return base with `over` applied. Dicts merge key by key, everything else (lists too) is replaced."""
    out = copy.deepcopy(base)
    for k, v in over.items():
        if isinstance(v, dict) and isinstance(out.get(k), dict):
            out[k] = deep_merge(out[k], v)
        else:
            out[k] = copy.deepcopy(v)
    return out


def flatten(d: dict, prefix: str = "") -> dict:
    out = {}
    for k, v in d.items():
        key = f"{prefix}{k}"
        if isinstance(v, dict):
            out.update(flatten(v, key + "."))
        else:
            out[key] = v
    return out


def canonical_hash(data: dict) -> str:
    blob = json.dumps(data, sort_keys=True, separators=(",", ":"), ensure_ascii=False).encode("utf-8")
    return hashlib.sha256(blob).hexdigest()


def list_robots(root: str | None = None) -> list[str]:
    folder = os.path.join(default_config_root(root), "robots")
    try:
        return sorted(f[:-5] for f in os.listdir(folder) if f.endswith(".yaml"))
    except OSError:
        return []


def resolve(robot_id: str, root: str | None = None, overrides_path: str | None = None) -> Resolved:
    """Load, merge, validate. Raises ConfigError with ALL problems; returns Resolved when usable."""
    root = default_config_root(root)
    robot_path = os.path.join(root, "robots", f"{robot_id}.yaml")
    robot_layer = _read_yaml(robot_path)
    model = robot_layer.get("model")
    if not isinstance(model, str):
        raise ConfigError([f"{robot_path}: thiếu 'model:' (tên dòng sản phẩm, ví dụ BUSAN_AMR)"])
    model_path = os.path.join(root, "models", f"{model.lower()}.yaml")
    merged = deep_merge(_read_yaml(model_path), robot_layer)
    sources = [{"path": model_path, "sha256": _sha256_file(model_path)},
               {"path": robot_path, "sha256": _sha256_file(robot_path)}]

    errors: list[str] = []
    robot_sec = merged.setdefault("robot", {})
    if not isinstance(robot_sec, dict):
        raise ConfigError(["robot: phải là một nhóm (mapping)"])
    if robot_sec.get("name", robot_id) != robot_id:
        errors.append(f"robot.name={robot_sec.get('name')!r} khác tên file robots/{robot_id}.yaml")
    robot_sec["name"] = robot_id

    if overrides_path and os.path.exists(overrides_path):
        over = _read_yaml(overrides_path)
        for key in flatten(over):
            if not key.startswith(S.OVERRIDABLE_PREFIXES):
                errors.append(f"{overrides_path}: '{key}' không được ghi đè lúc vận hành "
                              f"(chỉ {', '.join(p + '*' for p in S.OVERRIDABLE_PREFIXES)})")
        merged = deep_merge(merged, over)
        sources.append({"path": overrides_path, "sha256": _sha256_file(overrides_path)})

    data, verr, warnings = S.validate(merged)
    errors.extend(verr)
    if errors:
        raise ConfigError(errors)
    derived = D.derive(data)
    warnings = warnings + list(derived["notes"])
    return Resolved(robot_id=robot_id, data=data, derived=derived, warnings=warnings,
                    sources=sources, config_hash=canonical_hash(data))


def verify(resolved_hash: str, robot_id: str, root: str | None = None, overrides_path: str | None = None) -> bool:
    """Do the files on disk still produce the same hash? (False = somebody edited them after generation.)"""
    try:
        return resolve(robot_id, root, overrides_path).config_hash == resolved_hash
    except ConfigError:
        return False
