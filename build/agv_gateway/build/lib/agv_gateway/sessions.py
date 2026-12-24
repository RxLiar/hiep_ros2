"""sessions.py - who may drive (pure Python).

Any number of clients may WATCH. Only one may DRIVE at a time: the holder of the control lease.
The lease is kept alive by the teleop messages themselves; if they stop for `lease_timeout_s` it is free again.
An engineer may take it over by force (the previous holder is told).
"""
from __future__ import annotations

from dataclasses import dataclass


@dataclass
class Holder:
    session: str
    user: str
    role: str
    since: float
    last_beat: float


class ControlLease:
    def __init__(self, lease_timeout_s: float = 1.5):
        self.lease_timeout_s = lease_timeout_s
        self._holder: Holder | None = None
        self.taken_over_from: str | None = None          # session that lost the lease to a takeover (read once)

    def holder(self, now: float) -> Holder | None:
        h = self._holder
        if h is not None and now - h.last_beat > self.lease_timeout_s:
            self._holder = None
        return self._holder

    def acquire(self, session: str, user: str, role: str, now: float, force: bool = False) -> tuple[bool, str]:
        h = self.holder(now)
        if h is None or h.session == session:
            self._holder = Holder(session, user, role, h.since if h else now, now)
            return True, ""
        if force and role == "engineer":
            self.taken_over_from = h.session
            self._holder = Holder(session, user, role, now, now)
            return True, ""
        return False, f"{h.user} đang điều khiển robot"

    def beat(self, session: str, now: float) -> bool:
        h = self.holder(now)
        if h is None or h.session != session:
            return False
        h.last_beat = now
        return True

    def release(self, session: str) -> bool:
        if self._holder is not None and self._holder.session == session:
            self._holder = None
            return True
        return False

    def is_holder(self, session: str, now: float) -> bool:
        h = self.holder(now)
        return h is not None and h.session == session

    def info(self, now: float) -> dict | None:
        h = self.holder(now)
        return None if h is None else {"user": h.user, "role": h.role, "since_s": round(now - h.since, 1)}
