"""catalog.py - load and validate error_catalog.yaml (the single definition of every error)."""
from __future__ import annotations

import os
import re
from dataclasses import dataclass

import yaml

CLASS_WARNING, CLASS_STOP, CLASS_SAFETY = 0, 1, 2
CLASS_BY_NAME = {"warning": CLASS_WARNING, "stop": CLASS_STOP, "safety": CLASS_SAFETY}
CLASS_NAME = {v: k for k, v in CLASS_BY_NAME.items()}
BLOCK_BITS = {"auto": 1, "manual": 2}
ACK_LEVELS = ("none", "operator", "engineer", "physical")
CODE_RE = re.compile(r"^E\d{3}$")
LANGS = ("vi", "en", "ko")


class CatalogError(Exception):
    def __init__(self, errors: list[str]):
        super().__init__("; ".join(errors[:3]) + (f" (+{len(errors) - 3})" if len(errors) > 3 else ""))
        self.errors = list(errors)


@dataclass(frozen=True)
class Escalation:
    after_s: float
    to_class: int
    blocks: tuple


@dataclass(frozen=True)
class Entry:
    code: str
    cls: int
    source: str
    blocks: tuple
    ack: str
    debounce_s: float
    clear_after_s: float
    name: dict
    cause: dict
    fix: dict
    escalation: Escalation | None = None

    def blocks_mask(self, escalated: bool = False) -> int:
        blocks = self.escalation.blocks if (escalated and self.escalation) else self.blocks
        return sum(BLOCK_BITS[b] for b in blocks)

    def effective_class(self, escalated: bool = False) -> int:
        return self.escalation.to_class if (escalated and self.escalation) else self.cls

    def text(self, which: str, lang: str = "vi"):
        """name (str) / cause (list) / fix (list) in `lang`, falling back to en, then vi."""
        table = getattr(self, which)
        for key in (lang, "en", "vi"):
            if key in table:
                return table[key]
        return "" if which == "name" else []


def default_catalog_path() -> str:
    try:
        from ament_index_python.packages import get_package_share_directory
        p = os.path.join(get_package_share_directory("agv_diagnostics"), "config", "error_catalog.yaml")
        if os.path.exists(p):
            return p
    except Exception:
        pass
    return os.path.join(os.path.dirname(os.path.dirname(os.path.abspath(__file__))), "config", "error_catalog.yaml")


def _texts(value, where: str, want_list: bool, errors: list[str]) -> dict:
    if not isinstance(value, dict):
        errors.append(f"{where}: phải là mapping {{vi: ..., en: ...}}")
        return {}
    out = {}
    for lang, v in value.items():
        if lang not in LANGS:
            errors.append(f"{where}.{lang}: ngôn ngữ lạ (chỉ {', '.join(LANGS)})")
        elif want_list and not (isinstance(v, list) and v and all(isinstance(i, str) and i for i in v)):
            errors.append(f"{where}.{lang}: phải là danh sách chuỗi không rỗng")
        elif not want_list and not (isinstance(v, str) and v):
            errors.append(f"{where}.{lang}: phải là chuỗi không rỗng")
        else:
            out[lang] = v
    for lang in ("vi", "en"):
        if lang not in out:
            errors.append(f"{where}: thiếu bản '{lang}'")
    return out


def parse(doc: dict) -> dict[str, Entry]:
    errors: list[str] = []
    entries: dict[str, Entry] = {}
    if not isinstance(doc, dict) or not isinstance(doc.get("errors"), list):
        raise CatalogError(["file phải có khóa 'errors:' là một danh sách"])
    for i, raw in enumerate(doc["errors"]):
        code = raw.get("code") if isinstance(raw, dict) else None
        where = code if isinstance(code, str) else f"errors[{i}]"
        if not isinstance(raw, dict) or not isinstance(code, str) or not CODE_RE.match(code):
            errors.append(f"{where}: mã lỗi phải dạng E### (ví dụ E001)")
            continue
        if code in entries:
            errors.append(f"{code}: trùng mã")
        cls_name = raw.get("class")
        if cls_name not in CLASS_BY_NAME:
            errors.append(f"{code}: class phải là một trong {list(CLASS_BY_NAME)}")
            continue
        default_blocks = [] if cls_name == "warning" else ["auto", "manual"]
        blocks = raw.get("blocks", default_blocks)
        if not isinstance(blocks, list) or any(b not in BLOCK_BITS for b in blocks):
            errors.append(f"{code}: blocks phải là danh sách con của {list(BLOCK_BITS)}")
            blocks = default_blocks
        if cls_name == "warning" and blocks:
            errors.append(f"{code}: lỗi 'warning' không được chặn chế độ nào (đặt class: stop nếu cần chặn)")
        ack = raw.get("ack", "none")
        if ack not in ACK_LEVELS:
            errors.append(f"{code}: ack phải là một trong {list(ACK_LEVELS)}")
        if cls_name == "safety" and ack == "none" and code != "E018":
            errors.append(f"{code}: lỗi 'safety' phải chốt (ack khác none)")
        nums = {}
        for key, default in (("debounce_s", 0.0), ("clear_after_s", 1.0)):
            v = raw.get(key, default)
            if isinstance(v, bool) or not isinstance(v, (int, float)) or v < 0:
                errors.append(f"{code}: {key} phải là số >= 0")
                v = default
            nums[key] = float(v)
        esc = None
        if "escalation" in raw:
            e = raw["escalation"]
            ok = (isinstance(e, dict) and isinstance(e.get("after_s"), (int, float)) and e.get("to") in CLASS_BY_NAME
                  and isinstance(e.get("blocks", []), list) and all(b in BLOCK_BITS for b in e.get("blocks", [])))
            if not ok:
                errors.append(f"{code}: escalation phải là {{after_s: <số>, to: stop|safety, blocks: [...]}}")
            elif CLASS_BY_NAME[e["to"]] <= CLASS_BY_NAME[cls_name]:
                errors.append(f"{code}: escalation phải nâng lên class cao hơn '{cls_name}'")
            else:
                esc = Escalation(float(e["after_s"]), CLASS_BY_NAME[e["to"]], tuple(e.get("blocks", ["auto"])))
        entries[code] = Entry(
            code=code, cls=CLASS_BY_NAME[cls_name], source=str(raw.get("source", "")), blocks=tuple(blocks), ack=ack,
            debounce_s=nums["debounce_s"], clear_after_s=nums["clear_after_s"],
            name=_texts(raw.get("name"), f"{code}.name", False, errors),
            cause=_texts(raw.get("cause"), f"{code}.cause", True, errors),
            fix=_texts(raw.get("fix"), f"{code}.fix", True, errors), escalation=esc)
    if errors:
        raise CatalogError(errors)
    return entries


def load_catalog(path: str | None = None) -> dict[str, Entry]:
    path = path or default_catalog_path()
    try:
        with open(path, "r", encoding="utf-8") as fh:
            return parse(yaml.safe_load(fh))
    except FileNotFoundError:
        raise CatalogError([f"không thấy file danh mục lỗi: {path}"]) from None
    except yaml.YAMLError as exc:
        raise CatalogError([f"{path}: YAML sai cú pháp ({exc})"]) from None
