"""mux_core.py - bộ trộn vận tốc đa nguồn có ưu tiên (fork > nav trong AUTO)."""
from __future__ import annotations
import math
from dataclasses import dataclass
from agv_control.mode_core import AUTO, MAINTENANCE, MANUAL


@dataclass
class SourceCfg:
    name: str
    timeout_s: float
    lost_is_error: bool = False


@dataclass
class MuxOut:
    vx: float = 0.0
    wz: float = 0.0
    source: str = ""
    reason: str = ""
    source_lost: bool = False


class CmdVelMux:
    def __init__(self, sources: list[SourceCfg], mode_sources: dict[int, str | tuple[str, ...] | list[str]],
                 max_linear: float, max_reverse: float, max_angular: float):
        self.sources = {s.name: s for s in sources}
        self.mode_sources: dict[int, tuple[str, ...]] = {}
        for mode, names in mode_sources.items():
            ordered = (names,) if isinstance(names, str) else tuple(names)
            for name in ordered:
                if name not in self.sources:
                    raise ValueError(f"mode {mode} uses unknown source '{name}'")
            self.mode_sources[mode] = ordered
        self.max_linear, self.max_reverse, self.max_angular = max_linear, max_reverse, max_angular
        self._last: dict[str, tuple[float, float, float]] = {}
        self._alive_in_mode: dict[str, bool] = {}
        self._mode: int | None = None

    def feed(self, name: str, vx: float, wz: float, now: float) -> None:
        if name in self.sources:
            self._last[name] = (vx, wz, now)

    def _clamp(self, vx: float, wz: float) -> tuple[float, float]:
        if not (math.isfinite(vx) and math.isfinite(wz)):
            return 0.0, 0.0
        return max(-self.max_reverse, min(self.max_linear, vx)), max(-self.max_angular, min(self.max_angular, wz))

    def select(self, mode: int, now: float) -> MuxOut:
        if mode != self._mode:
            self._mode = mode
            self._alive_in_mode = {}
        names = self.mode_sources.get(mode)
        if not names:
            return MuxOut(reason="chế độ không cho phép chuyển động")

        last_name = names[-1]
        last_reason = "chưa nhận lệnh nào"
        any_lost = False
        for name in names:
            src, last = self.sources[name], self._last.get(name)
            if last is None:
                continue
            vx, wz, t = last
            if now - t > src.timeout_s:
                lost = src.lost_is_error and self._alive_in_mode.get(name, False)
                if lost:
                    any_lost = True
                    last_name = name
                    last_reason = f"{name} im lặng quá {src.timeout_s:g} s"
                elif not any_lost:
                    last_name = name
                    last_reason = f"{name} im lặng quá {src.timeout_s:g} s"
                continue
            self._alive_in_mode[name] = True
            vx, wz = self._clamp(vx, wz)
            return MuxOut(vx=vx, wz=wz, source=name)

        return MuxOut(source=last_name, reason=last_reason, source_lost=any_lost)


def default_mux(max_linear: float, max_reverse: float, max_angular: float, nav_timeout_s: float = 0.5,
                teleop_timeout_s: float = 0.3, teleop_heartbeat_required: bool = False,
                fork_timeout_s: float = 0.4) -> CmdVelMux:
    return CmdVelMux(
        [
            SourceCfg("fork", fork_timeout_s),
            SourceCfg("nav", nav_timeout_s),
            SourceCfg("teleop", teleop_timeout_s, lost_is_error=teleop_heartbeat_required),
        ],
        {AUTO: ("fork", "nav"), MANUAL: ("teleop",), MAINTENANCE: ("teleop",)},
        max_linear, max_reverse, max_angular,
    )
