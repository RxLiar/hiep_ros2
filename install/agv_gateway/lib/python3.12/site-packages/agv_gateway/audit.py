"""audit.py - who did what, when (JSON lines, size-rotated). Every command that changes the robot is written here."""
from __future__ import annotations

import json
import os
import threading
import time


class AuditLog:
    def __init__(self, path: str, max_bytes: int = 5_000_000, backups: int = 5):
        self.path = os.path.expanduser(path)
        self.max_bytes, self.backups = int(max_bytes), int(backups)
        self._lock = threading.Lock()
        os.makedirs(os.path.dirname(os.path.abspath(self.path)), exist_ok=True)

    def record(self, user: str, role: str, action: str, detail: str = "", result: str = "ok", ip: str = "") -> None:
        row = {"ts": time.strftime("%Y-%m-%dT%H:%M:%S", time.localtime()), "user": user, "role": role, "ip": ip,
               "action": action, "detail": detail, "result": result}
        line = json.dumps(row, ensure_ascii=False) + "\n"
        with self._lock:
            self._rotate_if_needed(len(line))
            with open(self.path, "a", encoding="utf-8") as fh:
                fh.write(line)

    def _rotate_if_needed(self, incoming: int) -> None:
        try:
            if os.path.getsize(self.path) + incoming <= self.max_bytes:
                return
        except OSError:
            return
        for i in range(self.backups - 1, 0, -1):
            src = f"{self.path}.{i}"
            if os.path.exists(src):
                os.replace(src, f"{self.path}.{i + 1}")
        os.replace(self.path, f"{self.path}.1")

    def tail(self, limit: int = 50) -> list[dict]:
        try:
            with open(self.path, "r", encoding="utf-8") as fh:
                lines = fh.readlines()[-limit:]
        except OSError:
            return []
        out = []
        for line in lines:
            try:
                out.append(json.loads(line))
            except ValueError:
                pass
        return out
