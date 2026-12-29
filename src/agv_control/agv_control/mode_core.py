"""mode_core.py - chế độ vận hành & phân xử quyền điều phối ACS_AUTO / LOCAL_HMI (pure Python)."""
from __future__ import annotations
from dataclasses import dataclass, field

AUTO, MANUAL, MAINTENANCE, FAULT, ESTOP = 0, 1, 2, 3, 4
NAME = {AUTO: "AUTO", MANUAL: "MANUAL", MAINTENANCE: "MAINTENANCE", FAULT: "FAULT", ESTOP: "ESTOP"}
REQUESTABLE = (AUTO, MANUAL, MAINTENANCE)

AUTH_NONE, AUTH_LOCAL_HMI, AUTH_ACS_AUTO = 0, 1, 2
AUTH_NAME = {AUTH_NONE: "NONE", AUTH_LOCAL_HMI: "LOCAL_HMI", AUTH_ACS_AUTO: "ACS_AUTO"}
REQUESTABLE_AUTHORITIES = (AUTH_LOCAL_HMI, AUTH_ACS_AUTO)


@dataclass
class Snapshot:
    mode: int
    requested: int
    transition_allowed: bool
    reason: str
    blocking_errors: list = field(default_factory=list)
    dispatch_authority: int = AUTH_LOCAL_HMI
    authority_owner: str = ""


class ModeManager:
    def __init__(self, require_stationary: bool = True, v_eps: float = 0.05, w_eps: float = 0.05,
                 maintenance_prefix: str = "engineer:", initial: int = MANUAL,
                 initial_authority: int = AUTH_LOCAL_HMI):
        if initial not in (MANUAL, MAINTENANCE):
            raise ValueError("the robot must not start in AUTO")
        if initial_authority not in REQUESTABLE_AUTHORITIES:
            raise ValueError("initial_authority must be LOCAL_HMI or ACS_AUTO")
        self.require_stationary, self.v_eps, self.w_eps = require_stationary, v_eps, w_eps
        self.maintenance_prefix = maintenance_prefix
        self._requested = initial
        self._authority = initial_authority
        self._authority_owner = "boot"
        self._mission_active = False
        self._soft_estop = False
        self._soft_local = False              # 5.5.6: người ở xe bấm dừng thì chỉ người ở xe nhả được
        self._hw_estop = False
        self._resume_pending = False
        self._blocking = {"auto": [], "manual": []}
        self._safety: list[str] = []
        self._speed: tuple[float, float] | None = None
        self._reason = ""
        self._prev = self._raw_effective()

    def set_errors(self, blocking_auto: list[str], blocking_manual: list[str], safety_codes: list[str]) -> None:
        self._blocking = {"auto": list(blocking_auto), "manual": list(blocking_manual)}
        self._safety = list(safety_codes)
        self._refresh()

    def set_hw_estop(self, pressed: bool) -> None:
        self._hw_estop = bool(pressed)
        self._refresh()

    def set_speed(self, v: float, w: float) -> None:
        self._speed = (abs(float(v)), abs(float(w)))

    def set_mission_active(self, active: bool) -> None:
        self._mission_active = bool(active)

    def _raw_effective(self) -> int:
        if self._soft_estop or self._hw_estop or self._safety:
            return ESTOP
        if self._requested == MAINTENANCE:
            return MAINTENANCE
        if self._requested == AUTO and (self._blocking["auto"] or self._resume_pending):
            return FAULT
        if self._requested == MANUAL and self._blocking["manual"]:
            return FAULT
        return self._requested

    def _refresh(self) -> None:
        eff = self._raw_effective()
        if eff == ESTOP and self._prev != ESTOP:
            self._requested, self._resume_pending = MANUAL, False
        elif self._requested == AUTO and self._blocking["auto"]:
            self._resume_pending = True
        self._prev = self._raw_effective()

    def effective(self) -> int:
        self._refresh()
        return self._raw_effective()

    def request(self, mode: int, who: str) -> tuple[bool, str]:
        self._refresh()
        if mode not in REQUESTABLE:
            return self._refuse("chỉ được yêu cầu AUTO, MANUAL hoặc MAINTENANCE")
        if self._raw_effective() == ESTOP:
            return self._refuse("đang E-STOP: nhả E-stop và xóa lỗi an toàn trước")
        if mode == self._requested and not (mode == AUTO and self._resume_pending):
            self._reason = ""
            return True, ""
        if mode == MAINTENANCE and not (who or "").startswith(self.maintenance_prefix):
            return self._refuse("MAINTENANCE chỉ dành cho Engineer")
        if mode in (AUTO, MAINTENANCE) and self.require_stationary:
            if self._speed is None:
                return self._refuse("chưa có dữ liệu odom nên không biết robot có đứng yên không")
            if self._speed[0] > self.v_eps or self._speed[1] > self.w_eps:
                return self._refuse("robot đang chuyển động: dừng hẳn trước khi đổi chế độ")
        if mode == AUTO and self._blocking["auto"]:
            return self._refuse("lỗi đang chặn AUTO: " + ", ".join(self._blocking["auto"]))
        if mode == MANUAL and self._blocking["manual"]:
            return self._refuse("lỗi đang chặn MANUAL: " + ", ".join(self._blocking["manual"]))
        self._requested, self._resume_pending, self._reason = mode, False, ""
        self._refresh()
        return True, ""

    def request_authority(self, authority: int, who: str) -> tuple[bool, str]:
        self._refresh()
        if authority not in REQUESTABLE_AUTHORITIES:
            return self._refuse("chỉ được chọn quyền LOCAL_HMI hoặc ACS_AUTO")
        if authority == self._authority:
            self._reason = ""
            return True, ""
        if self._mission_active:
            return self._refuse("đang có nhiệm vụ chạy: hủy hoặc hoàn thành nhiệm vụ trước khi chuyển quyền")
        if authority == AUTH_ACS_AUTO and self._raw_effective() == ESTOP:
            return self._refuse("đang E-STOP: không thể chuyển sang ACS_AUTO")
        if self._raw_effective() == AUTO and self.require_stationary:
            if self._speed is not None and (self._speed[0] > self.v_eps or self._speed[1] > self.w_eps):
                return self._refuse("robot đang chuyển động: dừng hẳn trước khi chuyển quyền điều phối")
        self._authority = authority
        self._authority_owner = str(who or "")
        self._reason = ""
        return True, ""

    def soft_estop(self, engage: bool, who: str) -> tuple[bool, str]:
        if engage:
            self._soft_estop = True
            self._soft_local = self._soft_local or not str(who or "").startswith("acs:")
            self._refresh()
            return True, ""
        if self._hw_estop:
            return self._refuse("E-stop cứng vẫn đang nhấn")
        if self._soft_estop and self._soft_local and str(who or "").startswith("acs:"):
            return self._refuse("stop_local")
        self._soft_estop = self._soft_local = False
        self._refresh()
        return True, ("" if self._raw_effective() != ESTOP else "đã nhả E-stop mềm nhưng còn lỗi an toàn: " + ", ".join(self._safety))

    def _refuse(self, reason: str) -> tuple[bool, str]:
        self._reason = reason
        return False, reason

    def snapshot(self) -> Snapshot:
        eff = self.effective()
        if eff == ESTOP:
            blocking = list(self._safety)
        elif self._requested == AUTO:
            blocking = list(self._blocking["auto"])
        elif self._requested == MANUAL:
            blocking = list(self._blocking["manual"])
        else:
            blocking = []
        return Snapshot(
            mode=eff,
            requested=self._requested,
            transition_allowed=eff != ESTOP,
            reason=self._reason,
            blocking_errors=blocking,
            dispatch_authority=self._authority,
            authority_owner=self._authority_owner,
        )

    @property
    def dispatch_authority(self) -> int:
        return self._authority

    @property
    def soft_estop_engaged(self) -> bool:
        return self._soft_estop

    @property
    def hw_estop_pressed(self) -> bool:
        return self._hw_estop
