"""report_util.py - how a detector tells the error manager about a condition (pure Python).

A detector publishes an ErrorEvent on /agv/errors/report: state RAISED = "the condition is present", CLEARED = "absent".
To survive message loss it repeats the current state every `refresh_s` seconds; it publishes at once on a change.
"""
from __future__ import annotations


class ReportThrottle:
    def __init__(self, refresh_s: float = 5.0):
        self.refresh_s = refresh_s
        self._last: dict[str, tuple[bool, str, float]] = {}

    def due(self, code: str, present: bool, detail: str, now: float) -> bool:
        """True when this (code, present, detail) must be published now."""
        prev = self._last.get(code)
        if prev is None:
            if not present:
                self._last[code] = (present, detail, now)         # first sight of "absent": nothing to tell yet
                return False
            self._last[code] = (present, detail, now)
            return True
        was_present, was_detail, at = prev
        if present != was_present or (present and detail != was_detail) or now - at >= self.refresh_s:
            self._last[code] = (present, detail, now)
            return True
        return False
