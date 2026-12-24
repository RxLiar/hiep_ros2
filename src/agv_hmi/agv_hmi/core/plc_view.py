"""4.29.0 — dữ liệu cho trang PLC I/O: tên đầu nối, trạng thái, nhật ký đổi trạng thái, điều kiện thử đầu ra.
Không phụ thuộc Qt / ROS để kiểm thử được. Bảng chân khớp firmware mega2560_plc.ino >= 0.7.0."""
from __future__ import annotations

import re
import time
from collections import deque
from dataclasses import dataclass, field

from agv_hmi.ui.i18n import T

STALE_S = 1.5            # quá lâu không có /agv/plc/state -> coi như node cầu PLC đã dừng
SPEED_EPS = 0.02         # m/s, rad/s: dưới mức này coi là xe đứng yên
SPEED_FRESH_S = 1.0

FIELDS = ("online", "port", "firmware", "uptime_ms", "age_s", "rtt_ms", "rx_count", "tx_count", "crc_errors_host",
          "crc_errors_plc", "nack_count", "retry_count", "dropped_count", "estop", "stop_button", "start_button",
          "bumper_left", "bumper_right", "charge_contact", "relay_fault", "horn", "sensor_mask", "cargo_mask",
          "running_mask", "fault_mask", "tower_light_mask", "raw_valid", "x_mask", "y_mask")


def from_msg(m) -> dict:
    """PlcState -> dict thường (gọi trong luồng ROS)."""
    d = {f: getattr(m, f) for f in FIELDS}
    d["conveyor_mode"] = [int(v) for v in m.conveyor_mode]
    return d


@dataclass(frozen=True)
class Pin:
    term: str            # X8, Y11...
    kind: str = ""       # "" thường | "safety" (tiếp điểm thường đóng: MẤT tín hiệu = tác động) | "spare"


def x_pins() -> list[Pin]:
    return [Pin(f"X{i}", "safety" if i in (8, 9, 10, 12) else ("" if i < 12 or i == 20 else "spare")) for i in range(24)]


def y_pins() -> list[Pin]:
    return [Pin(f"Y{i}", "spare" if i in (8, 9, 10, 12, 13) else "") for i in range(20)]


_BELT_PINS: dict[str, tuple[int, int]] = {}


def set_belts(devices: list[dict]) -> None:
    """5.0: tên đầu vào theo cấu hình băng tải (Cài đặt -> Loại xe), không còn cố định 4 băng x 2 cảm biến."""
    _BELT_PINS.clear()
    for d in devices:
        for i, p in enumerate(d.get("pins") or []):
            if p:
                _BELT_PINS[p] = (d["id"], i + 1)


def pin_name(term: str) -> str:
    """Tên chức năng của đầu nối theo ngôn ngữ đang chọn."""
    bank, n = term[0], int(term[1:])
    if term in _BELT_PINS:
        return T("Băng tải {} cảm biến {}", *_BELT_PINS[term])
    if _BELT_PINS and bank == "X" and n < 8:
        return T("Dự phòng")
    if bank == "X":
        if n < 8:
            return T("Băng tải {} cảm biến {}", n // 2 + 1, "AB"[n % 2])
        return {8: T("Bumper trái"), 9: T("Bumper phải"), 10: T("Nút dừng khẩn"), 11: T("Nút START"), 12: T("Nút STOP"),
                13: T("Phản hồi rơ-le E-stop"), 15: "PIO", 20: T("Tiếp xúc trạm sạc"), 21: "PIO", 22: "PIO", 23: "PIO",
                }.get(n, T("Dự phòng"))
    if n < 8:
        return T("Băng tải {} chạy thuận", n // 2 + 1) if n % 2 == 0 else T("Băng tải {} chạy ngược", n // 2 + 1)
    return {8: "PIO TR_REQ", 9: "PIO BUSY", 10: "PIO COMPT", 11: T("Còi"), 12: T("Càng nâng lên"), 13: T("Càng nâng xuống"),
            14: T("Đèn mất kết nối"), 15: T("Đèn an toàn"), 16: T("Đèn trái {}", 1), 17: T("Đèn trái {}", 2),
            18: T("Đèn phải {}", 1), 19: T("Đèn phải {}", 2)}[n]


def reason_text(code: str) -> str:
    """Lý do PLC không thực hiện lệnh, bằng câu người vận hành hiểu được."""
    return {
        "SAFETY_ACTIVE": T("đang có nút dừng khẩn, STOP hoặc bumper tác động"),
        "DESTINATION_OCCUPIED": T("băng tải đang có hàng ở cảm biến đích"),
        "START_INTERLOCKED": T("băng tải đang bị khoá, chưa chạy được"),
        "LINK_DOWN": T("PLC báo vừa mất kết nối với máy tính"),
        "LINK_LOST": T("mất kết nối PLC"),
        "EXPIRED": T("lệnh chờ quá lâu nên đã bị bỏ"),
        "NO_REPLY": T("PLC không trả lời"),
        "QUEUE_FULL": T("quá nhiều lệnh đang chờ"),
        "REPLACED_BY_STOP": T("đã bị lệnh dừng thay thế"),
        "AUX_DISABLED": T("đầu ra PIO đang tắt trong firmware"),
        "FORK_DISABLED": T("càng nâng đang tắt trong firmware"),
        "UNKNOWN_COMMAND": T("firmware PLC quá cũ, không hiểu lệnh này"),
    }.get(code, code or "?")


def command_name(r: dict) -> str:
    """Tên lệnh theo ngôn ngữ HMI (mô tả trong bản tin chỉ dành cho log)."""
    cmd = r.get("command", "")
    if cmd == "CV":
        m = re.search(r"\d+", r.get("description", ""))
        name = T("Băng tải {}", m.group() if m else "?")
        for key, txt in (("mode=receive", T("chạy nhận")), ("mode=send", T("chạy trả")), ("mode=stop", T("dừng"))):
            if key in r.get("description", ""):
                name += " " + txt
        return name
    return {"HORN": T("Còi"), "LED": T("Đèn"), "AUX": "PIO", "FORK": T("Càng nâng"), "STOPALL": T("Dừng tất cả")}.get(cmd, cmd or "?")


def result_text(r: dict) -> str:
    return T("PLC không thực hiện lệnh {}: {}", command_name(r), reason_text(r.get("reason", "")))


# Lệnh bị lệnh dừng thay thế là đúng ý; AUX (PIO) do executive gửi, chỉ ghi nhật ký.
_TOAST_CMDS = {"CV", "LED", "HORN", "FORK", "STOPALL"}


@dataclass
class PlcView:
    state: dict | None = None
    t_state: float = 0.0
    log: deque = field(default_factory=lambda: deque(maxlen=200))   # (giờ thực, chữ, mức)
    log_seq: int = 0
    _toast_last: tuple = ("", 0.0)

    def _add(self, text: str, level: str = "info", wall: float | None = None):
        self.log.append((time.time() if wall is None else wall, text, level))
        self.log_seq += 1

    def feed(self, d: dict, now: float | None = None, wall: float | None = None):
        old, self.state = self.state, d
        self.t_state = time.monotonic() if now is None else now
        if old is None or bool(old["online"]) != bool(d["online"]):
            self._add(T("PLC đã kết nối (firmware {})", d["firmware"] or "?") if d["online"] else T("Mất kết nối PLC"),
                      "ok" if d["online"] else "error", wall)
        if old is None or not (old["raw_valid"] and d["raw_valid"]):
            return
        for bank, key, n in (("X", "x_mask", 24), ("Y", "y_mask", 20)):
            diff = old[key] ^ d[key]
            for i in range(n):
                if not diff >> i & 1 or (bank == "Y" and i in (14, 15)):       # đèn nháy: không ghi, sẽ trôi hết nhật ký
                    continue
                on = bool(d[key] >> i & 1)
                safety = bank == "X" and i in (8, 9, 10, 12)
                self._add(f"{bank}{i} {'0→1' if on else '1→0'}  {pin_name(f'{bank}{i}')}",
                          ("ok" if on else "error") if safety else "info", wall)
        new_fault = d["fault_mask"] & ~old["fault_mask"]
        for i in range(4):
            if new_fault >> i & 1:
                self._add(T("Băng tải {} báo lỗi: hàng kẹt hoặc chạy quá giờ", i + 1), "error", wall)

    def feed_result(self, r: dict, now: float | None = None, wall: float | None = None) -> str | None:
        """Ghi nhật ký; trả về câu cần hiện lên màn hình (None = không cần)."""
        if r.get("ok"):
            self._add(f"✓ {command_name(r)}  {r.get('latency_ms', -1):.0f} ms", "ok", wall)
            return None
        text = result_text(r)
        self._add("✕ " + text, "warn", wall)
        now = time.monotonic() if now is None else now
        if r.get("command") not in _TOAST_CMDS or r.get("reason") == "REPLACED_BY_STOP":
            return None
        if self._toast_last[0] == text and now - self._toast_last[1] < 3.0:
            return None
        self._toast_last = (text, now)
        return text

    def stale(self, now: float | None = None) -> bool:
        """Đã từng có dữ liệu mà nay im lặng."""
        return self.state is not None and (time.monotonic() if now is None else now) - self.t_state > STALE_S

    def level(self, now: float | None = None) -> str:
        """off (chưa có dữ liệu) | bad (mất kết nối) | warn (có lỗi / an toàn tác động) | ok"""
        s = self.state
        if s is None:
            return "off"
        if self.stale(now) or not s["online"]:
            return "bad"
        if s["fault_mask"] or s["relay_fault"] or s["estop"] or s["stop_button"] or s["bumper_left"] or s["bumper_right"]:
            return "warn"
        return "ok"

    def test_blocker(self, engineer: bool, mission: bool, mode: str, speed: tuple | None, belt: bool = False,
                     now: float | None = None) -> str | None:
        """Lý do KHÔNG được thử đầu ra; None = được. ``speed`` = (dài, góc, tuổi giây)."""
        if not engineer:
            return T("Chỉ kỹ sư được thử đầu ra")
        if self.level(now) in ("off", "bad"):
            return T("Chưa có kết nối PLC")
        if mission:
            return T("Xe đang chạy nhiệm vụ")
        if str(mode).upper() == "AUTO":
            return T("Xe đang ở chế độ tự động, hãy chuyển sang chế độ tay")
        if speed is None or speed[2] > SPEED_FRESH_S:
            return T("Không có dữ liệu vận tốc nên chưa chắc xe đứng yên")
        if abs(speed[0]) > SPEED_EPS or abs(speed[1]) > SPEED_EPS:
            return T("Xe đang di chuyển")
        s = self.state
        if belt and (s["estop"] or s["stop_button"] or s["bumper_left"] or s["bumper_right"]):
            return T("Băng tải bị khoá: đang có nút dừng khẩn, STOP hoặc bumper tác động")
        return None
