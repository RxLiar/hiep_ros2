"""Same throttle as agv_diagnostics.report_util (kept here so agv_control depends only on agv_interfaces)."""
from __future__ import annotations


class ReportThrottle:
    def __init__(self, refresh_s: float = 5.0):
        self.refresh_s = refresh_s
        self._last: dict[str, tuple[bool, str, float]] = {}

    def due(self, code: str, present: bool, detail: str, now: float) -> bool:
        prev = self._last.get(code)
        if prev is None:
            self._last[code] = (present, detail, now)
            return present
        was_present, was_detail, at = prev
        if present != was_present or (present and detail != was_detail) or now - at >= self.refresh_s:
            self._last[code] = (present, detail, now)
            return True
        return False
