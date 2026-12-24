"""Máy trạng thái "robot tự xử lý thang khi mất mạng trong cabin" (4.22, KHUNG — logic chạy được, chưa nối vào executive).

Quy tắc đã chốt:
  1. Robot đã vào cabin thì làm tiếp các bước trong thang dù mất mạng ACS.
  2. Chỉ RA khi thang báo đúng tầng đích + cửa mở (+ không lỗi, không chạy).
  3. Quá ``wait_s`` (120 s) không có tín hiệu đó -> hỏi thang:
       - thang lỗi / mất liên lạc -> HOLD_FAULT: đứng yên, ghi lỗi, báo ACS khi có mạng lại.
       - thang không lỗi        -> RETURN: tự gọi về tầng dự phòng, ra cửa ở tầng đó, đứng chờ ACS.
  Tầng dự phòng + map + pose cabin/cửa của tầng đó do ACS gửi sẵn trong params.elevator.fallback của bước RIDE.

Executive gọi ``tick(now, status, acs_online)`` mỗi chu kỳ và thực hiện các ``actions`` trả về:
  ("call", level) ("hold_door", bool) ("entered", bool) ("exited", bool) ("agv_mode", bool)
  ("switch_map", fallback_dict)  ("exit_to_door", fallback_dict)  ("report", code, text)

TODO(nối vào executive): khi bước RIDE đang chờ ACS mở khoá mà ACS mất > acs_lost_s -> chuyển quyền cho máy này
thay vì huỷ order (E015). Khi ACS online lại -> gửi lại toàn bộ sự kiện đã ghi.
"""
from __future__ import annotations

from typing import Optional

from agv_executive.elevator.link import ElevatorStatus

RIDING, EXIT_OK, CHECK, HOLD_FAULT, RETURN_CALL, RETURN_EXIT, DONE = (
    "RIDING", "EXIT_OK", "CHECK", "HOLD_FAULT", "RETURN_CALL", "RETURN_EXIT", "DONE")


class CabinFallback:
    def __init__(self, target_level: int, fallback: Optional[dict] = None, wait_s: float = 120.0) -> None:
        self.target_level = int(target_level)
        self.fallback = dict(fallback or {})      # {"level", "map_id", "cabin_pose", "door_pose", "floor_id"}
        self.wait_s = float(wait_s)
        self.state = RIDING
        self._t0: Optional[float] = None
        self.events: list[tuple] = []             # để báo ACS khi có mạng lại

    @staticmethod
    def _at(st: ElevatorStatus, level: int) -> bool:
        return st.online and st.floor == level and st.door_open and not st.moving and not st.fault

    def tick(self, now: float, st: ElevatorStatus, acs_online: bool) -> list[tuple]:
        if self._t0 is None:
            self._t0 = now
        out: list[tuple] = []
        if self.state == RIDING:
            if self._at(st, self.target_level):
                self.state = EXIT_OK
                out += [("hold_door", True), ("exit_to_door", {"level": self.target_level})]
            elif now - self._t0 > self.wait_s:
                self.state = CHECK
        if self.state == CHECK:
            if not st.online or st.fault:
                self.state = HOLD_FAULT
                ev = ("report", "E603", f"thang lỗi/mất liên lạc khi robot trong cabin ({st.detail})")
                self.events.append(ev)
                out.append(ev)
            elif self.fallback.get("level") is None:
                self.state = HOLD_FAULT
                ev = ("report", "E604", "không có tầng dự phòng trong order")
                self.events.append(ev)
                out.append(ev)
            else:
                self.state = RETURN_CALL
                self._t0 = now
                out += [("agv_mode", True), ("call", int(self.fallback["level"]))]
                self.events.append(("report", "W605", f"tự về tầng dự phòng {self.fallback['level']}"))
        elif self.state == RETURN_CALL:
            if self._at(st, int(self.fallback["level"])):
                self.state = RETURN_EXIT
                out += [("hold_door", True), ("switch_map", self.fallback), ("exit_to_door", self.fallback)]
            elif now - self._t0 > self.wait_s:
                self.state = HOLD_FAULT
                ev = ("report", "E603", "thang không về tầng dự phòng")
                self.events.append(ev)
                out.append(ev)
        return out

    def exited(self) -> list[tuple]:
        """Executive gọi khi robot đã ra khỏi cabin (bước lùi ra xong)."""
        self.state = DONE
        return [("exited", True), ("hold_door", False), ("agv_mode", False)]
