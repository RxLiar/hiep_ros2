"""Lõi "tự chủ khi mất ACS" — thuần Python, nhận thời gian từ bên ngoài nên test được.

FailoverController   máy trạng thái: ONLINE -> SUSPECT -> AUTONOMOUS -> RESTORING -> ONLINE (+ ISOLATED)
StandaloneProgram    chạy lặp "chương trình tự chủ" (một order mẫu) khi robot đang ở chế độ tự chủ

Nguyên tắc an toàn:
  * Mất liên lạc ACS KHÔNG bao giờ tự phanh xe giữa đường; chỉ đổi quyền điều phối khi đã mất đủ lâu (lost_after_s).
  * Không tự bật chế độ AUTO: chương trình tự chủ chỉ chạy khi robot đã ở AUTO + quyền LOCAL_HMI.
  * Khi ACS trở lại phải ổn định restore_hold_s mới tính, và chỉ trả quyền lúc robot rảnh (không giật giữa chừng).
  * Cô lập (isolated): bỏ qua ACS hoàn toàn và không bao giờ tự trả quyền.
"""
from __future__ import annotations

import uuid
from dataclasses import dataclass
from typing import Optional

# trạng thái controller
ONLINE = "ONLINE"            # ACS ổn định
SUSPECT = "SUSPECT"          # vừa mất ACS, chờ lost_after_s trước khi kết luận
AUTONOMOUS = "AUTONOMOUS"    # đã chuyển sang tự chủ
RESTORING = "RESTORING"      # ACS trở lại, đang chờ ổn định + chờ robot rảnh để trả quyền
ISOLATED = "ISOLATED"        # người vận hành cô lập ACS
DISABLED = "DISABLED"        # tắt tính năng
UNKNOWN = "UNKNOWN"          # chưa từng nhận được trạng thái đường truyền (cầu nối MQTT chưa chạy)

# lệnh controller yêu cầu node thực hiện
REQUEST_LOCAL_AUTHORITY = "REQUEST_LOCAL_AUTHORITY"
REQUEST_ACS_AUTHORITY = "REQUEST_ACS_AUTHORITY"
START_STANDALONE = "START_STANDALONE"
STOP_STANDALONE_AFTER_CYCLE = "STOP_STANDALONE_AFTER_CYCLE"
HANDBACK_READY = "HANDBACK_READY"            # chế độ operator: báo HMI hiện nút "Trả quyền cho ACS"


@dataclass
class FailoverConfig:
    enabled: bool = True
    lost_after_s: float = 10.0
    restore_hold_s: float = 10.0
    handback_mode: str = "auto_idle"          # auto_idle | operator
    retry_cmd_s: float = 5.0                  # chống spam khi service bị từ chối


class FailoverController:
    def __init__(self, cfg: Optional[FailoverConfig] = None) -> None:
        self.cfg = cfg or FailoverConfig()
        self.state = UNKNOWN if self.cfg.enabled else DISABLED
        self._seen = False
        self._lost_since: Optional[float] = None
        self._back_since: Optional[float] = None
        self._last_cmd: dict[str, float] = {}
        self._handback_announced = False
        self._operator_handback = False
        self._stop_requested = False
        self.reason = ""

    # ── API cho node ───────────────────────────────────────────
    def operator_handback(self) -> None:
        """Người vận hành bấm 'Trả quyền cho ACS' (chế độ operator)."""
        self._operator_handback = True

    def _due(self, cmd: str, now: float) -> bool:
        last = self._last_cmd.get(cmd)
        if last is not None and (now - last) < self.cfg.retry_cmd_s:
            return False
        self._last_cmd[cmd] = now
        return True

    def update(self, now: float, *, acs: Optional[str], authority: str, mode_auto: bool,
               mission_idle: bool, has_program: bool, standalone_running: bool,
               isolated: bool = False) -> list[str]:
        """acs: "online" | "lost" | None (chưa có thông tin).  authority: "LOCAL_HMI" | "ACS_AUTO" | khác."""
        cmds: list[str] = []
        if not self.cfg.enabled:
            self.state = DISABLED
            return cmds

        # ── cô lập: ưu tiên cao nhất ───────────────────────────
        if isolated:
            self.state = ISOLATED
            self.reason = "operator_isolated"
            self._lost_since = self._back_since = None
            if authority != "LOCAL_HMI" and self._due(REQUEST_LOCAL_AUTHORITY, now):
                cmds.append(REQUEST_LOCAL_AUTHORITY)
            if authority == "LOCAL_HMI" and mode_auto and mission_idle and has_program \
                    and not standalone_running and self._due(START_STANDALONE, now):
                cmds.append(START_STANDALONE)
            return cmds
        if self.state == ISOLATED:                 # vừa bỏ cô lập -> đánh giá lại từ đầu
            self.state = AUTONOMOUS if authority == "LOCAL_HMI" else ONLINE

        if acs is None:
            if not self._seen:
                self.state = UNKNOWN
            return cmds
        self._seen = True

        acs_ok = acs == "online"

        # ── ONLINE / UNKNOWN ───────────────────────────────────
        if self.state in (ONLINE, UNKNOWN, DISABLED):
            self.state = ONLINE
            if not acs_ok:
                self.state = SUSPECT
                self._lost_since = now
                self.reason = "acs_lost"
            return cmds

        # ── SUSPECT ────────────────────────────────────────────
        if self.state == SUSPECT:
            if acs_ok:
                self.state, self._lost_since, self.reason = ONLINE, None, ""
            elif now - (self._lost_since or now) >= self.cfg.lost_after_s:
                self.state = AUTONOMOUS
                self.reason = "acs_lost>%gs" % self.cfg.lost_after_s
            return cmds

        # ── AUTONOMOUS ─────────────────────────────────────────
        if self.state == AUTONOMOUS:
            if authority != "LOCAL_HMI" and self._due(REQUEST_LOCAL_AUTHORITY, now):
                cmds.append(REQUEST_LOCAL_AUTHORITY)
            if (authority == "LOCAL_HMI" and mode_auto and mission_idle and has_program
                    and not standalone_running and self._due(START_STANDALONE, now)):
                cmds.append(START_STANDALONE)
            if acs_ok:
                if self._back_since is None:
                    self._back_since = now
                elif now - self._back_since >= self.cfg.restore_hold_s:
                    self.state = RESTORING
                    self._handback_announced = False
                    self._operator_handback = False
                    self._stop_requested = False
            else:
                self._back_since = None
            return cmds

        # ── RESTORING ──────────────────────────────────────────
        if self.state == RESTORING:
            if not acs_ok:                         # lại mất -> quay về tự chủ
                self.state, self._back_since = AUTONOMOUS, None
                return cmds
            if standalone_running and not self._stop_requested:
                self._stop_requested = True
                cmds.append(STOP_STANDALONE_AFTER_CYCLE)
            if standalone_running or not mission_idle:
                return cmds                        # đợi robot rảnh, không giật quyền giữa chừng
            if self.cfg.handback_mode == "operator":
                if not self._handback_announced:
                    self._handback_announced = True
                    cmds.append(HANDBACK_READY)
                if self._operator_handback and self._due(REQUEST_ACS_AUTHORITY, now):
                    cmds.append(REQUEST_ACS_AUTHORITY)
            elif self._due(REQUEST_ACS_AUTHORITY, now):
                cmds.append(REQUEST_ACS_AUTHORITY)
            if authority == "ACS_AUTO":
                self.state, self._back_since, self._lost_since, self.reason = ONLINE, None, None, ""
            return cmds
        return cmds


class StandaloneProgram:
    """Chương trình tự chủ: một order mẫu chạy lặp. Không đụng ROS — node gọi next_order()/on_finished()."""

    def __init__(self) -> None:
        self.program: Optional[dict] = None
        self.running = False
        self.cycles = 0
        self.stop_after_cycle = False
        self._next_start_at = 0.0
        self._counter = 0

    @property
    def name(self) -> str:
        return str((self.program or {}).get("name", ""))

    @property
    def speed_pct(self) -> float:
        try:
            v = float((self.program or {}).get("speed_pct", 60.0))
        except (TypeError, ValueError):
            v = 60.0
        return max(10.0, min(100.0, v))

    def has_program(self) -> bool:
        return bool(self.program and isinstance(self.program.get("order"), dict)
                    and self.program["order"].get("steps"))

    def set_program(self, program: Optional[dict]) -> None:
        self.program = program if isinstance(program, dict) else None

    def build_order(self) -> Optional[dict]:
        if not self.has_program():
            return None
        self._counter += 1
        order = dict(self.program["order"])
        order["order_id"] = f"SA-{self.name or 'prog'}-{self._counter}-{uuid.uuid4().hex[:4]}".replace(" ", "_")
        order["order_type"] = "STANDALONE"
        order["steps"] = [dict(s, released=True) for s in order["steps"]]
        return order

    def start(self, now: float) -> Optional[dict]:
        order = self.build_order()
        if order is None:
            return None
        self.running = True
        self.stop_after_cycle = False
        self._next_start_at = now
        return order

    def request_stop_after_cycle(self) -> None:
        self.stop_after_cycle = True

    def stop(self) -> None:
        self.running = False
        self.stop_after_cycle = False

    def on_order_finished(self, now: float, ok: bool) -> None:
        """Gọi khi order STANDALONE kết thúc. ok=True: COMPLETED."""
        if ok:
            self.cycles += 1
        repeat = bool((self.program or {}).get("repeat", True))
        if not ok or not repeat or self.stop_after_cycle:
            self.stop()
            return
        try:
            gap = float((self.program or {}).get("interval_s", 5.0))
        except (TypeError, ValueError):
            gap = 5.0
        self._next_start_at = now + max(0.0, gap)

    def due(self, now: float) -> bool:
        return self.running and now >= self._next_start_at
