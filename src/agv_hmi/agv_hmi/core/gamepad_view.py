"""gamepad_view.py (5.2.0) — đọc /agv/gamepad/state (agv_control/gamepad_teleop_node) thành chữ cho người dùng."""
from __future__ import annotations

import json
import math
import time

from agv_hmi.ui.i18n import T

FRESH_S = 2.5
DEFAULT_CFG = {"enabled": True, "v_normal": 0.5, "v_fast": 1.0, "w_normal": 0.5, "w_fast": 0.8, "steer": "right", "wired": False, "swap": False}


class GamepadView:
    def __init__(self, clock=time.monotonic):
        self._clock, self.d, self._t, self.program = clock, {}, -1e9, ""      # program: xem gamepad_proc.problem

    def feed(self, raw: str) -> bool:
        try:
            d = json.loads(raw)
        except (TypeError, ValueError):
            return False
        if not isinstance(d, dict):
            return False
        if self.connected() and not d.get("connected") and d.get("host") != self.d.get("host"):
            return False                                       # máy khác cũng mở chương trình tay cầm nhưng không cắm gì
        self.d, self._t = d, self._clock()
        return True

    def age(self) -> float: return self._clock() - self._t
    def alive(self) -> bool: return self.age() < FRESH_S
    def connected(self) -> bool: return self.alive() and bool(self.d.get("connected"))
    def driving(self) -> bool: return self.connected() and bool(self.d.get("driving"))
    def braking(self) -> bool: return self.connected() and bool(self.d.get("brake"))

    def battery(self):
        b = self.d.get("battery")
        return int(b) if self.connected() and isinstance(b, (int, float)) and not isinstance(b, bool) and 0 <= b <= 100 else None

    def cfg(self) -> dict:
        c, out = self.d.get("cfg"), dict(DEFAULT_CFG)
        if isinstance(c, dict):
            for k, v in out.items():
                n = c.get(k)
                if type(n) is type(v) or (isinstance(v, float) and isinstance(n, int) and not isinstance(n, bool)):
                    out[k] = float(n) if isinstance(v, float) and math.isfinite(n) else n
        return out

    def status(self) -> tuple[str, str]:
        """(chữ, tông màu) cho trang Cài đặt."""
        why = self.d.get("why")
        if not self.alive():
            return {"missing": T("Chưa build agv_control bản mới"), "busy": T("Đang chạy ở cửa sổ khác, khác ROS_DOMAIN_ID"),
                    "crash": T("Chương trình tay cầm lỗi, xem ~/.agv_hmi/logs/gamepad.log")}.get(self.program, T("Chương trình tay cầm chưa chạy trên xe")), "warn" if self.program else "off"
        if not self.connected():
            return {"permission": T("Thấy tay cầm nhưng không có quyền đọc"), "driver": T("Thấy tay cầm nhưng máy chưa nhận đúng driver")}.get(why, T("Chưa cắm")), "warn" if why in ("permission", "driver") else "off"
        if why == "lost":
            return T("Mất sóng"), "stop"
        b = self.battery()
        bus = {"usb": "USB", "bluetooth": "Bluetooth"}.get(self.d.get("bus"), "")
        return T("Đã nối") + (f", {bus}" if bus else "") + (", " + T("Pin {}%", b) if b is not None else ""), "ok"

    def fix_hint(self) -> str:
        """Đã cắm tay cầm mà máy chưa đọc được: chỉ cách sửa."""
        if not self.alive() or self.d.get("connected"):
            return ""
        return {"permission": T("Thấy tay cầm nhưng không có quyền đọc. Cài 99-tbd-gamepad.rules rồi rút ra cắm lại."),
                "driver": T("Thấy tay cầm nhưng máy chưa nhận đúng driver. Chạy sudo modprobe hid-playstation rồi cắm lại.")}.get(self.d.get("why"), "")

    def why_not(self) -> str:
        """Người đang giữ L1 mà xe không chạy: nói vì sao. "" = không có gì để nói."""
        w = self.d.get("why")
        return {"silent": T("Cần giữ yên quá lâu nên xe tạm dừng. Nhích cần để đi tiếp. Tay cầm có dây thì bật Có dây trong Cài đặt."), "rearm": T("Thả L1 rồi bấm lại để lái"), "lost": T("Mất sóng tay cầm, xe đã dừng"), "charging": T("Xe đang sạc. Huỷ sạc trước khi lái tay."),
                "transfer": T("Xe đang chuyển hàng. Đợi xong hoặc huỷ chuyến rồi mới lái tay."), "off": T("Tay cầm đang tắt trong Cài đặt") if self.d.get("l1") else ""}.get(w, "")
