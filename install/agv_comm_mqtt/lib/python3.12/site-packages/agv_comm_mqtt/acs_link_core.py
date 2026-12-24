"""Theo dõi sức khỏe liên lạc ACS — thuần Python.

Broker MQTT còn sống chưa chắc ACS còn sống (máy chủ ACS mất điện / bị cô lập mà broker chạy máy khác, hoặc broker
giữ phiên cũ). Vì vậy ACS server phải gửi heartbeat định kỳ (mặc định topic acs/v1/server/heartbeat, 2–5 s/lần).

Quy tắc (state = "online" | "lost"):
  broker mất                           -> lost  (reason broker_down)
  đã từng nhận heartbeat, quá timeout  -> lost  (reason hb_timeout)    — kể cả sau khi broker nối lại: phải có heartbeat mới
  chưa từng nhận heartbeat             -> online nếu không bắt buộc (tương thích ACS cũ chưa gửi heartbeat);
                                          nếu required=True: lost (hb_missing) sau `timeout` kể từ khi nối broker.
"""
from __future__ import annotations

from typing import Optional


class AcsLinkTracker:
    def __init__(self, timeout_s: float = 15.0, required: bool = False) -> None:
        self.timeout_s = float(timeout_s)
        self.required = bool(required)
        self._broker = False
        self._broker_since: Optional[float] = None
        self._last_hb: Optional[float] = None

    def on_broker(self, connected: bool, now: float) -> None:
        if connected and not self._broker:
            self._broker_since = now
        if not connected:
            self._broker_since = None
        self._broker = bool(connected)

    def on_heartbeat(self, now: float) -> None:
        self._last_hb = now

    def status(self, now: float) -> dict:
        hb_age = None if self._last_hb is None else max(0.0, now - self._last_hb)
        if not self._broker:
            state, reason = "lost", "broker_down"
        elif self._last_hb is not None:
            ok = hb_age <= self.timeout_s
            state, reason = ("online", "ok") if ok else ("lost", "hb_timeout")
        elif self.required:
            waited = now - (self._broker_since if self._broker_since is not None else now)
            ok = waited <= self.timeout_s
            state, reason = ("online", "waiting_first_hb") if ok else ("lost", "hb_missing")
        else:
            state, reason = "online", "ok_no_hb_expected"
        return {"state": state, "reason": reason, "broker": self._broker,
                "hb_age_s": None if hb_age is None else round(hb_age, 1)}
