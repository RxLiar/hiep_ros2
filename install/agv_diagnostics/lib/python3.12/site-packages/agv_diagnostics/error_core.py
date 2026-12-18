"""error_core.py - the state machine of every error (pure Python, time is passed in, no ROS).

A condition is REPORTED (present / absent). The manager decides what becomes an error:
  * debounce  : the condition must last `debounce_s` before the error is raised (no flicker)
  * clear     : it must be absent for `clear_after_s` before it is cleared
  * latch     : with ack != none the error stays active after the condition ended (state WAITING_ACK) until
                somebody with the right role acknowledges it
  * escalate  : a warning that lasts long enough turns into a stop
The manager never talks to ROS; error_manager_node feeds it and publishes what it returns.
"""
from __future__ import annotations

from dataclasses import dataclass, field

from agv_diagnostics.catalog import BLOCK_BITS, CLASS_SAFETY, Entry

RAISED, CLEARED, ACKNOWLEDGED, WAITING_ACK = 0, 1, 2, 3


class UnknownError(KeyError):
    pass


@dataclass
class Event:
    ts: float
    code: str
    error_class: int
    state: int
    blocks: int
    source: str
    detail: str
    trace_id: str
    occurrences: int
    context: dict = field(default_factory=dict)


@dataclass
class _Err:
    entry: Entry
    present: bool = False
    present_since: float | None = None
    absent_since: float | None = None
    active: bool = False
    gone: bool = False                 # active only because it is latched
    raised_at: float = 0.0
    occurrences: int = 0
    detail: str = ""
    source: str = ""
    trace_id: str = ""
    escalated: bool = False
    seen: bool = False


def role_of(who: str) -> str:
    """'engineer:hiep' -> engineer, 'local:button' -> local, 'operator:x' or a bare name -> operator."""
    head = (who or "").split(":", 1)[0].strip().lower()
    return head if head in ("engineer", "local", "operator") and ":" in who else ("operator" if who else "")


def may_acknowledge(ack: str, who: str) -> bool:
    role = role_of(who)
    if ack == "operator":
        return role in ("operator", "engineer")
    if ack == "engineer":
        return role == "engineer"
    if ack == "physical":
        return role == "local"
    return False


class ErrorManager:
    def __init__(self, catalog: dict[str, Entry], context_fn=None):
        self._errs = {code: _Err(entry) for code, entry in catalog.items()}
        self._context_fn = context_fn

    # -- input ---------------------------------------------------------------------
    def report(self, code: str, present: bool, now: float, detail: str = "", source: str = "",
               trace_id: str = "") -> list[Event]:
        e = self._errs.get(code)
        if e is None:
            raise UnknownError(code)
        if present:
            if not e.present:
                e.present, e.present_since, e.absent_since = True, now, None
            if detail:
                e.detail = detail
            if source:
                e.source = source
            if trace_id:
                e.trace_id = trace_id
        elif e.present or e.absent_since is None:
            if e.present:
                e.present, e.present_since, e.absent_since = False, None, now
            elif e.absent_since is None:
                e.absent_since = now
        return self._evaluate(e, now)

    def tick(self, now: float) -> list[Event]:
        out: list[Event] = []
        for e in self._errs.values():
            out.extend(self._evaluate(e, now))
        return out

    def acknowledge(self, code: str, who: str, now: float) -> tuple[bool, str, list[Event]]:
        e = self._errs.get(code)
        if e is None:
            return False, f"mã lỗi {code} không tồn tại", []
        if not e.active:
            return False, "lỗi này đang không bật", []
        ack = e.entry.ack
        if ack == "none":
            e.seen = True
            return True, "", []                                   # only marks it as seen
        if not may_acknowledge(ack, who):
            need = {"operator": "Operator hoặc Engineer", "engineer": "Engineer", "physical": "nút reset tại xe (local:)"}[ack]
            return False, f"{code} cần xác nhận bởi {need}", []
        if not e.gone:
            return False, "nguyên nhân vẫn còn, chưa thể xác nhận", []
        e.active = e.gone = e.escalated = False
        return True, "", [self._event(e, ACKNOWLEDGED, now)]

    # -- queries ---------------------------------------------------------------------
    def active_events(self, now: float) -> list[Event]:
        return [self._event(e, WAITING_ACK if e.gone else RAISED, now) for e in self._errs.values() if e.active]

    def active_codes(self) -> list[str]:
        return sorted(c for c, e in self._errs.items() if e.active)

    def blocking(self, mode: str) -> list[str]:
        """Codes of active errors that forbid `mode` ('auto' | 'manual')."""
        bit = BLOCK_BITS[mode]
        return sorted(c for c, e in self._errs.items() if e.active and e.entry.blocks_mask(e.escalated) & bit)

    def safety_codes(self) -> list[str]:
        return sorted(c for c, e in self._errs.items()
                      if e.active and e.entry.effective_class(e.escalated) == CLASS_SAFETY)

    def is_active(self, code: str) -> bool:
        return self._errs[code].active

    # -- internals ---------------------------------------------------------------------
    def _evaluate(self, e: _Err, now: float) -> list[Event]:
        en, out = e.entry, []
        if not e.active:
            if e.present and e.present_since is not None and now - e.present_since >= en.debounce_s:
                e.active, e.gone, e.seen, e.escalated = True, False, False, False
                e.raised_at = now
                e.occurrences += 1
                out.append(self._event(e, RAISED, now))
            return out
        if e.present:
            if e.gone:                                           # the condition came back while latched
                e.gone = False
                out.append(self._event(e, RAISED, now))
            if en.escalation and not e.escalated and now - e.raised_at >= en.escalation.after_s:
                e.escalated = True
                out.append(self._event(e, RAISED, now, extra="escalated"))
        elif not e.gone and e.absent_since is not None and now - e.absent_since >= en.clear_after_s:
            if en.ack == "none":
                e.active = e.escalated = False
                out.append(self._event(e, CLEARED, now))
            else:
                e.gone = True
                out.append(self._event(e, WAITING_ACK, now))
        return out

    def _event(self, e: _Err, state: int, now: float, extra: str = "") -> Event:
        detail = e.detail + (f" [{extra}]" if extra else "")
        ctx = {}
        if self._context_fn is not None:
            try:
                ctx = dict(self._context_fn())
            except Exception:                                    # a broken context provider must not hide an error
                ctx = {"context_error": True}
        return Event(ts=now, code=e.entry.code, error_class=e.entry.effective_class(e.escalated), state=state,
                     blocks=e.entry.blocks_mask(e.escalated), source=e.source or e.entry.source, detail=detail.strip(),
                     trace_id=e.trace_id, occurrences=e.occurrences, context=ctx)
