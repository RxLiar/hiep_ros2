"""brake.py (5.2.0) — phanh từ tay cầm. Thuần Python.

/safety_brake (JSON): {"id": "gamepad", "active": true, "ttl": 0.4, "lease": 0.4}
  active  đang yêu cầu phanh; phải gửi lại liên tục, quá ttl là hết
  lease   người gửi đang cầm lái. Hết lease mà không có tin nào nữa (chương trình lái chết, mất mạng) thì tự phanh HOLD_S giây
Phanh chỉ kéo tốc độ về 0, không bao giờ làm xe chạy.
"""
import math

HOLD_S = 2.0


class BrakeRequest:
    def __init__(self):
        self._until, self._lease = {}, {}

    def update(self, now: float, d: dict) -> None:
        try:
            rid = str(d.get("id", "x"))[:40]
            ttl, lease = float(d.get("ttl", 0.4)), float(d.get("lease", 0) or 0)
        except (AttributeError, TypeError, ValueError):
            return
        if not (math.isfinite(ttl) and math.isfinite(lease)):
            return
        if d.get("active"):
            self._until[rid] = now + max(0.1, min(2.0, ttl))
        else:
            self._until.pop(rid, None)
        if lease > 0:
            self._lease[rid] = now + max(0.1, min(2.0, lease))
        else:
            self._lease.pop(rid, None)

    def is_on(self, now: float) -> bool:
        self._until = {k: t for k, t in self._until.items() if t > now}
        self._lease = {k: t for k, t in self._lease.items() if t + HOLD_S > now}
        return bool(self._until) or any(t <= now for t in self._lease.values())


def brake_step(lin: float, ang: float, dt: float, decel: float, ang_decel: float = 3.0):
    dt = max(0.0, min(0.2, dt))
    f = lambda v, a: math.copysign(max(0.0, abs(v) - a * dt), v)
    return f(lin, decel), f(ang, ang_decel)
