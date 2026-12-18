"""watchdog_core.py - "has this topic gone quiet?" (pure Python).

A rule says: topic X must deliver a message at least every `timeout_s`; if not, error `code` is present.
A topic that NEVER arrives is a failure too, once `grace_s` has passed since start (an adapter that did not start).
Several rules may share a code (E019 for every critical node); the detail then lists every failing rule.
"""
from __future__ import annotations

from dataclasses import dataclass


@dataclass(frozen=True)
class WatchRule:
    name: str
    code: str
    topic: str
    msg_type: str                  # "sensor_msgs/msg/LaserScan"
    timeout_s: float
    grace_s: float = 10.0
    qos: str = "default"           # "default" | "sensor" | "latched"


def rules_from_list(items: list[dict]) -> list[WatchRule]:
    out = []
    for i, it in enumerate(items or []):
        try:
            out.append(WatchRule(name=str(it["name"]), code=str(it["code"]), topic=str(it["topic"]),
                                 msg_type=str(it["type"]), timeout_s=float(it["timeout_s"]),
                                 grace_s=float(it.get("grace_s", 10.0)), qos=str(it.get("qos", "default"))))
        except (KeyError, TypeError, ValueError) as exc:
            raise ValueError(f"watchdogs[{i}]: thiếu hoặc sai khóa {exc}") from None
        if out[-1].timeout_s <= 0:
            raise ValueError(f"watchdogs[{i}] ({out[-1].name}): timeout_s phải > 0")
    names = [r.name for r in out]
    if len(set(names)) != len(names):
        raise ValueError("watchdogs: tên rule bị trùng")
    return out


class Watchdog:
    def __init__(self, rules: list[WatchRule], start: float):
        self.rules = list(rules)
        self.start = start
        self._last: dict[str, float] = {}

    def feed(self, name: str, now: float) -> None:
        self._last[name] = now

    def failing(self, now: float) -> dict[str, str]:
        """{rule name: why} for every rule that is failing now."""
        bad = {}
        for r in self.rules:
            last = self._last.get(r.name)
            if last is None:
                if now - self.start >= r.grace_s:
                    bad[r.name] = f"{r.topic}: chưa nhận được thông điệp nào sau {r.grace_s:g} s"
            elif now - last > r.timeout_s:
                bad[r.name] = f"{r.topic}: im lặng {now - last:.1f} s (giới hạn {r.timeout_s:g} s)"
        return bad

    def by_code(self, now: float) -> dict[str, tuple[bool, str]]:
        """{error code: (present, detail)} for every code that has at least one rule."""
        bad = self.failing(now)
        out: dict[str, tuple[bool, list[str]]] = {}
        for r in self.rules:
            present, details = out.setdefault(r.code, (False, []))
            if r.name in bad:
                details.append(f"{r.name} ({bad[r.name]})")
                out[r.code] = (True, details)
        return {code: (present, "; ".join(details)) for code, (present, details) in out.items()}
