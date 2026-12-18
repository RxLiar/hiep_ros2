"""error_log.py - persistent error history in SQLite (survives restarts and an unplanned power cut).

Every raised / cleared / acknowledged event is one row, with a JSON snapshot of the context at that moment
(pose, mission, battery, mode, config hash). The log is written by error_manager, so it exists even when no HMI is open.
"""
from __future__ import annotations

import json
import os
import sqlite3
import threading
import time

from agv_diagnostics.error_core import Event

DEFAULT_PATH = os.path.join(os.path.expanduser("~"), ".agv", "errors.db")
SCHEMA = """
CREATE TABLE IF NOT EXISTS error_events (
    id INTEGER PRIMARY KEY AUTOINCREMENT,
    ts REAL NOT NULL, ts_iso TEXT NOT NULL, code TEXT NOT NULL, class INTEGER NOT NULL, state INTEGER NOT NULL,
    source TEXT, detail TEXT, trace_id TEXT, config_hash TEXT, occurrences INTEGER, context_json TEXT
);
CREATE INDEX IF NOT EXISTS idx_error_ts ON error_events(ts);
CREATE INDEX IF NOT EXISTS idx_error_code ON error_events(code, ts);
"""


class ErrorLog:
    def __init__(self, path: str = DEFAULT_PATH, max_rows: int = 200_000, keep_days: float = 365.0):
        path = os.path.expanduser(path)
        if path != ":memory:":
            os.makedirs(os.path.dirname(os.path.abspath(path)), exist_ok=True)
        self.path, self.max_rows, self.keep_days = path, int(max_rows), float(keep_days)
        self._lock = threading.Lock()
        self._db = sqlite3.connect(path, check_same_thread=False)
        self._db.row_factory = sqlite3.Row
        with self._lock:
            if path != ":memory:":
                self._db.execute("PRAGMA journal_mode=WAL")
                self._db.execute("PRAGMA synchronous=NORMAL")
            self._db.executescript(SCHEMA)
            self._db.commit()
        self._since_prune = 0

    def record(self, ev: Event, wall_time: float | None = None) -> int:
        wall = time.time() if wall_time is None else wall_time
        iso = time.strftime("%Y-%m-%dT%H:%M:%S", time.localtime(wall)) + f".{int((wall % 1) * 1000):03d}"
        ctx = ev.context or {}
        with self._lock:
            cur = self._db.execute(
                "INSERT INTO error_events(ts, ts_iso, code, class, state, source, detail, trace_id, config_hash, "
                "occurrences, context_json) VALUES (?,?,?,?,?,?,?,?,?,?,?)",
                (wall, iso, ev.code, ev.error_class, ev.state, ev.source, ev.detail, ev.trace_id,
                 str(ctx.get("config_hash", "")), ev.occurrences, json.dumps(ctx, ensure_ascii=False, default=str)))
            self._db.commit()
            self._since_prune += 1
            row_id = int(cur.lastrowid)
        if self._since_prune >= 500:
            self.prune()
        return row_id

    def query(self, limit: int = 100, code: str | None = None, since: float | None = None) -> list[dict]:
        sql, args = "SELECT * FROM error_events", []
        where = []
        if code:
            where.append("code = ?"); args.append(code)
        if since is not None:
            where.append("ts >= ?"); args.append(since)
        if where:
            sql += " WHERE " + " AND ".join(where)
        sql += " ORDER BY id DESC LIMIT ?"
        args.append(int(limit))
        with self._lock:
            rows = self._db.execute(sql, args).fetchall()
        out = []
        for r in rows:
            d = dict(r)
            d["context"] = json.loads(d.pop("context_json") or "{}")
            out.append(d)
        return out

    def count(self) -> int:
        with self._lock:
            return int(self._db.execute("SELECT COUNT(*) FROM error_events").fetchone()[0])

    def prune(self) -> int:
        """Drop rows older than keep_days and keep at most max_rows (newest). Returns how many were removed."""
        self._since_prune = 0
        with self._lock:
            before = self._db.total_changes
            self._db.execute("DELETE FROM error_events WHERE ts < ?", (time.time() - self.keep_days * 86400.0,))
            self._db.execute("DELETE FROM error_events WHERE id <= (SELECT MAX(id) FROM error_events) - ?", (self.max_rows,))
            self._db.commit()
            return self._db.total_changes - before

    def close(self) -> None:
        with self._lock:
            self._db.close()
