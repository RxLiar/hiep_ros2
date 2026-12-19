"""Phản chiếu /agv/mission/state của executive thành sự kiện UI cho HMI — thuần Python.

HMI giữ order nó vừa gửi (có meta cho từng step). Mỗi MissionState mới -> feed() trả về danh sách sự kiện:
  ("wp_status", wp, "moving|task|done|stuck")   ("stuck", wp)             ("confirm", wp, kind, prompt)
  ("paused",) ("resumed",) ("restored",)         ("done",) ("cancelled", detail)
  ("progress", pct, step, total, detail)         ("foreign", order_id, source, state_name, step, total, detail)
"""
from __future__ import annotations

from typing import Optional

IDLE, EXECUTING, PAUSED, WAITING_TRANSFER, CHARGING, COMPLETED, FAILED, CANCELLED, CONFIRM = range(9)
NAMES = {IDLE: "IDLE", EXECUTING: "EXECUTING", PAUSED: "PAUSED", WAITING_TRANSFER: "WAITING_TRANSFER",
         CHARGING: "CHARGING", COMPLETED: "COMPLETED", FAILED: "FAILED", CANCELLED: "CANCELLED", CONFIRM: "WAITING_CONFIRM"}
TASK_KINDS = ("group", "task", "fork", "confirm", "manual_arrive", "manual_leave")


class ExecMirror:
    def __init__(self, order: Optional[dict]) -> None:
        self.order = order
        self.order_id = str(order["order_id"]) if order else ""
        self.n_wps = (max((s.get("meta") or {}).get("wp", -1) for s in order["steps"]) + 1) if order else 0
        self._wp: dict[int, str] = {}
        self._last_key = None
        self._confirm_key = None
        self._stuck_key = None
        self._paused = False
        self._restored = False
        self._ended = False
        self._foreign_key = None

    # ── helpers ────────────────────────────────────────────────
    def _set(self, ev: list, wp: int, status: str) -> None:
        if wp >= 0 and self._wp.get(wp) != status:
            self._wp[wp] = status
            ev.append(("wp_status", wp, status))

    def step_meta(self, idx: int) -> dict:
        if self.order and 0 <= idx < len(self.order["steps"]):
            return self.order["steps"][idx].get("meta") or {}
        return {}

    def current_wp(self, idx: int) -> int:
        return int(self.step_meta(idx).get("wp", -1))

    # ── main ───────────────────────────────────────────────────
    def feed(self, ms: dict) -> list[tuple]:
        ev: list[tuple] = []
        state, idx, total = int(ms.get("state", IDLE)), int(ms.get("step", 0)), int(ms.get("total", 0))
        detail = str(ms.get("detail", ""))
        oid = str(ms.get("order_id", ""))

        if oid != self.order_id:                                   # order của ACS / nguồn khác: chỉ giám sát
            key = (oid, state, idx, detail)
            if key != self._foreign_key:
                self._foreign_key = key
                ev.append(("foreign", oid, str(ms.get("source", "")), NAMES.get(state, str(state)), idx, total, detail))
            return ev

        if self._ended:
            return ev

        if self.order is None:
            return ev
        wp = self.current_wp(idx)
        kind = str(self.step_meta(idx).get("kind", ""))
        if detail.startswith("confirm:"):
            state = CONFIRM if state in (PAUSED, CONFIRM) else state

        key = (state, idx, detail if state in (CONFIRM, FAILED) else "")
        if key != self._last_key:
            self._last_key = key
            pct = 100.0 * idx / max(1, len(self.order["steps"]))
            ev.append(("progress", pct, idx, len(self.order["steps"]), detail))

        # các waypoint đứng trước waypoint hiện tại đã xong
        for w in range(0, max(wp, 0)):
            self._set(ev, w, "done")

        if state == EXECUTING:
            if self._paused:
                self._paused = False
                ev.append(("resumed",))
            self._stuck_key = None
            self._set(ev, wp, "moving" if kind == "move" else "task")
        elif state in (WAITING_TRANSFER, CHARGING):
            self._set(ev, wp, "task")
        elif state == CONFIRM:
            self._set(ev, wp, "task")
            ck = (idx, detail)
            if ck != self._confirm_key:
                self._confirm_key = ck
                prompt = detail.split(":", 1)[1].strip() if ":" in detail else detail
                ev.append(("confirm", wp, kind, prompt))
        elif state == PAUSED:
            if detail.startswith("restored") and not self._restored:
                self._restored = True
                ev.append(("restored",))
            if not self._paused:
                self._paused = True
                ev.append(("paused",))
        elif state == FAILED:
            if self._stuck_key != idx:
                self._stuck_key = idx
                self._set(ev, wp, "stuck")
                ev.append(("stuck", wp))
        elif state == COMPLETED:
            for w in range(self.n_wps):
                self._set(ev, w, "done")
            self._ended = True
            ev.append(("done",))
        elif state == CANCELLED:
            self._ended = True
            ev.append(("cancelled", detail))
        if state != CONFIRM:
            self._confirm_key = None
        return ev
