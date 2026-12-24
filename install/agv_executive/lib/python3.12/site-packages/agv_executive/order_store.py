"""Lưu trạng thái executive xuống đĩa (ghi nguyên tử) để sống sót qua mất điện / khởi động lại.

Thư mục mặc định: ~/.agv/executive/
  active_order.json   order đang chạy + chỉ số bước (khôi phục ở trạng thái PAUSED, chờ RESUME)
  program.json        chương trình tự chủ (đồng bộ từ HMI/ACS khi còn kết nối)
  history.json        20 order gần nhất (để đối soát với ACS khi nối lại)
  flags.json          cờ bền: acs_isolated
"""
from __future__ import annotations

import json
import os
import tempfile
from datetime import datetime, timezone
from typing import Any, Optional

HISTORY_LIMIT = 20


def _now_iso() -> str:
    return datetime.now(timezone.utc).isoformat(timespec="seconds")


class OrderStore:
    def __init__(self, directory: str) -> None:
        self.dir = os.path.expanduser(directory)
        self.last_error = ""
        try:
            os.makedirs(self.dir, exist_ok=True)
        except OSError as exc:
            self.last_error = str(exc)

    # ── low level ──────────────────────────────────────────────
    def _path(self, name: str) -> str:
        return os.path.join(self.dir, name)

    def _write(self, name: str, data: Any) -> bool:
        try:
            fd, tmp = tempfile.mkstemp(dir=self.dir, prefix=name + ".", suffix=".tmp")
            with os.fdopen(fd, "w", encoding="utf-8") as fh:
                json.dump(data, fh, ensure_ascii=False)
                fh.flush()
                os.fsync(fh.fileno())
            os.replace(tmp, self._path(name))
            return True
        except OSError as exc:
            self.last_error = str(exc)
            return False

    def _read(self, name: str, default: Any = None) -> Any:
        try:
            with open(self._path(name), encoding="utf-8") as fh:
                return json.load(fh)
        except (OSError, ValueError):
            return default

    def _remove(self, name: str) -> None:
        try:
            os.remove(self._path(name))
        except OSError:
            pass

    # ── active order ───────────────────────────────────────────
    def save_active(self, order: dict, step_idx: int, source: str, state: str) -> bool:
        return self._write("active_order.json", {
            "order": order, "step_idx": int(step_idx), "source": source, "state": state, "saved_at": _now_iso()})

    def load_active(self) -> Optional[dict]:
        d = self._read("active_order.json")
        if isinstance(d, dict) and isinstance(d.get("order"), dict):
            return d
        return None

    def clear_active(self) -> None:
        self._remove("active_order.json")

    # ── standalone program ─────────────────────────────────────
    def save_program(self, program: dict) -> bool:
        return self._write("program.json", program)

    def load_program(self) -> Optional[dict]:
        d = self._read("program.json")
        return d if isinstance(d, dict) else None

    def clear_program(self) -> None:
        self._remove("program.json")

    # ── history ────────────────────────────────────────────────
    def load_history(self) -> list:
        d = self._read("history.json", [])
        return d if isinstance(d, list) else []

    def append_history(self, entry: dict) -> list:
        hist = self.load_history()
        e = dict(entry)
        e.setdefault("finished_at", _now_iso())
        hist.append(e)
        hist = hist[-HISTORY_LIMIT:]
        self._write("history.json", hist)
        return hist

    # ── flags ──────────────────────────────────────────────────
    def load_flags(self) -> dict:
        d = self._read("flags.json", {})
        return d if isinstance(d, dict) else {}

    def set_flag(self, key: str, value: Any) -> None:
        f = self.load_flags()
        f[key] = value
        self._write("flags.json", f)
