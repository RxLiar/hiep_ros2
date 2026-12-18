"""teleop.py - turns the frames of a tablet into ONE safe velocity command (pure Python).

A frame is {"seq": int, "vx": m/s, "wz": rad/s, "override": bool}. The client must send frames at 10-20 Hz even when
the stick is centred: the frames ARE the heartbeat. Silence for `timeout_s` (0.3 s) = the command is zero and the
loss is reported once, so the gateway can publish an explicit zero at once (the mode manager would do it 0.3 s later anyway).
"""
from __future__ import annotations

import math
from dataclasses import dataclass


@dataclass
class TeleopLimits:
    max_linear: float = 1.0
    max_reverse: float = 0.5
    max_angular: float = 0.8
    timeout_s: float = 0.3


@dataclass
class TeleopCmd:
    vx: float = 0.0
    wz: float = 0.0
    alive: bool = False
    override: bool = False


class TeleopFilter:
    def __init__(self, limits: TeleopLimits):
        self.limits = limits
        self.reset()

    def reset(self) -> None:
        self._session: str | None = None
        self._last_seq = -1
        self._last: tuple[float, float, bool, float] | None = None
        self._armed = False                    # a command was accepted and its loss has not been reported yet

    def feed(self, session: str, frame: dict, now: float) -> tuple[bool, str]:
        """(accepted, error code). Wrong frames are refused and never change the current command."""
        if not isinstance(frame, dict):
            return False, "bad_frame"
        seq, vx, wz = frame.get("seq"), frame.get("vx"), frame.get("wz")
        if isinstance(seq, bool) or not isinstance(seq, int) or seq < 0:
            return False, "bad_seq"
        for v in (vx, wz):
            if isinstance(v, bool) or not isinstance(v, (int, float)) or not math.isfinite(v):
                return False, "bad_value"
        if session != self._session:                      # a new connection starts a new sequence
            self._session, self._last_seq = session, -1
        if seq <= self._last_seq:
            return False, "stale_seq"
        self._last_seq = seq
        lim = self.limits
        self._last = (max(-lim.max_reverse, min(lim.max_linear, float(vx))),
                      max(-lim.max_angular, min(lim.max_angular, float(wz))), bool(frame.get("override")), now)
        self._armed = True                        # set here, so the loss is seen however rarely take_lost() is called
        return True, ""

    def command(self, now: float) -> TeleopCmd:
        if self._last is None or now - self._last[3] > self.limits.timeout_s:
            return TeleopCmd()
        vx, wz, override, _ = self._last
        return TeleopCmd(vx, wz, True, override)

    def take_lost(self, now: float) -> bool:
        """True ONCE when a command that was alive has timed out."""
        if self._armed and not self.command(now).alive:
            self._armed = False
            return True
        return False

    def clear(self) -> None:
        self._last = None
        self._armed = False
