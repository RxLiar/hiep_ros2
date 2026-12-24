"""comm_core.py - health of every communication link (pure Python).

* LinkTracker  : used INSIDE an adapter (CAN, OPC UA, MQTT, gateway) to count traffic and publish one CommLink.
* CommAggregator: used by comm_health_node: keeps the latest CommLink of every adapter, marks silent adapters as
                  disconnected, and turns link states into error conditions with a small rule table.
States follow agv_interfaces/CommLink: 0 unknown, 1 connected, 2 degraded, 3 disconnected.
"""
from __future__ import annotations

from dataclasses import dataclass, field

UNKNOWN, CONNECTED, DEGRADED, DISCONNECTED = 0, 1, 2, 3
STATE_NAME = {UNKNOWN: "unknown", CONNECTED: "connected", DEGRADED: "degraded", DISCONNECTED: "disconnected"}


class LinkTracker:
    """Counters of one link. rx()/tx()/error() are called by the adapter; snapshot() is published at ~1 Hz."""

    def __init__(self, name: str, protocol: str, timeout_s: float = 2.0, degraded_after_s: float | None = None):
        self.name, self.protocol, self.timeout_s = name, protocol, float(timeout_s)
        self.degraded_after_s = float(degraded_after_s) if degraded_after_s is not None else self.timeout_s / 2.0
        self.rx_count = self.tx_count = self.error_count = 0
        self._last_rx: float | None = None
        self.latency_ms = -1.0
        self.last_error_code = ""
        self.detail = ""
        self.connected_hint: bool | None = None      # e.g. a TCP session that is known to be closed

    def rx(self, now: float, latency_ms: float | None = None) -> None:
        self.rx_count += 1
        self._last_rx = now
        if latency_ms is not None:
            self.latency_ms = float(latency_ms)

    def tx(self) -> None:
        self.tx_count += 1

    def error(self, code: str = "", detail: str = "") -> None:
        self.error_count += 1
        if code:
            self.last_error_code = code
        if detail:
            self.detail = detail

    def snapshot(self, now: float) -> dict:
        age = -1.0 if self._last_rx is None else now - self._last_rx
        if self.connected_hint is False or self._last_rx is None or age > self.timeout_s:
            state = DISCONNECTED if (self._last_rx is not None or self.connected_hint is False) else UNKNOWN
        elif age > self.degraded_after_s:
            state = DEGRADED
        else:
            state = CONNECTED
        return {"name": self.name, "protocol": self.protocol, "state": state, "last_rx_age_s": age,
                "rx_count": self.rx_count, "tx_count": self.tx_count, "error_count": self.error_count,
                "latency_ms": self.latency_ms, "last_error_code": self.last_error_code, "detail": self.detail}


@dataclass
class _Seen:
    link: dict
    at: float


@dataclass
class CommRule:
    link: str                       # link name, e.g. "can:keya" or "opcua:ST_A"; "*" prefix match with trailing *
    code: str                       # error code E0xx
    when: str = "disconnected"      # "disconnected" | "degraded"  (degraded = degraded or worse)

    def matches(self, name: str) -> bool:
        return name.startswith(self.link[:-1]) if self.link.endswith("*") else name == self.link


def rules_from_list(items: list[dict]) -> list[CommRule]:
    out = []
    for i, it in enumerate(items or []):
        try:
            r = CommRule(link=str(it["link"]), code=str(it["code"]), when=str(it.get("when", "disconnected")))
        except KeyError as exc:
            raise ValueError(f"comm_rules[{i}]: thiếu khóa {exc}") from None
        if r.when not in ("disconnected", "degraded"):
            raise ValueError(f"comm_rules[{i}]: when phải là disconnected hoặc degraded")
        out.append(r)
    return out


class CommAggregator:
    def __init__(self, start: float, stale_after_s: float = 3.0, expected: list[str] | None = None,
                 grace_s: float = 15.0, rules: list[CommRule] | None = None):
        self.start, self.stale_after_s, self.grace_s = start, float(stale_after_s), float(grace_s)
        self.expected = list(expected or [])
        self.rules = list(rules or [])
        self._links: dict[str, _Seen] = {}

    def update(self, link: dict, now: float) -> None:
        self._links[link["name"]] = _Seen(dict(link), now)

    def links(self, now: float) -> list[dict]:
        """Latest state of every known link. An adapter that stopped reporting is shown as disconnected."""
        out = []
        for name in sorted(set(self._links) | set(self.expected)):
            seen = self._links.get(name)
            if seen is None:
                if now - self.start >= self.grace_s:
                    out.append({"name": name, "protocol": "", "state": DISCONNECTED, "last_rx_age_s": -1.0,
                                "rx_count": 0, "tx_count": 0, "error_count": 0, "latency_ms": -1.0,
                                "last_error_code": "", "detail": "adapter chưa bao giờ báo cáo"})
                else:
                    out.append({"name": name, "protocol": "", "state": UNKNOWN, "last_rx_age_s": -1.0, "rx_count": 0,
                                "tx_count": 0, "error_count": 0, "latency_ms": -1.0, "last_error_code": "",
                                "detail": "đang khởi động"})
                continue
            link = dict(seen.link)
            if now - seen.at > self.stale_after_s:
                link["state"] = DISCONNECTED
                link["detail"] = f"adapter im lặng {now - seen.at:.1f} s"
            out.append(link)
        return out

    def conditions(self, now: float) -> dict[str, tuple[bool, str]]:
        """{error code: (present, detail)} for every code of the rule table."""
        links = self.links(now)
        result: dict[str, tuple[bool, list[str]]] = {r.code: (False, []) for r in self.rules}
        for r in self.rules:
            for link in links:
                if not r.matches(link["name"]):
                    continue
                bad = link["state"] == DISCONNECTED or (r.when == "degraded" and link["state"] == DEGRADED)
                if bad:
                    present, details = result[r.code]
                    details.append(f"{link['name']}: {STATE_NAME[link['state']]}" + (f" ({link['detail']})" if link.get("detail") else ""))
                    result[r.code] = (True, details)
        return {code: (present, "; ".join(details)) for code, (present, details) in result.items()}
