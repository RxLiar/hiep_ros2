"""Lõi "tự về sạc" — thuần Python (không ROS), nhận thời gian/đầu vào từ bên ngoài nên test được. (4.17.0)

ChargeConfig       cấu hình (HMI Cài đặt gửi xuống, executive lưu đĩa nên chạy được cả khi không có HMI)
ChargeController   máy trạng thái: NORMAL -> PENDING -> GOING -> CHARGING -> (xong) NORMAL
pick_station       chọn trạm sạc gần nhất

Nguyên tắc:
  * Ba ngưỡng: low (bắt đầu về sạc) > emergency (khẩn cấp) và full (sạc đầy, quay lại làm việc).
    Khẩn cấp phải cao hơn ngưỡng nguy kịch E302 của agv_diagnostics (10%), vì E302 chặn chế độ AUTO.
  * Pin thấp (low): xử lý nhiệm vụ đang dở theo `mission_policy`:
        finish_waypoint  hoàn tất điểm hiện tại (kể cả task tại điểm) rồi bỏ phần còn lại
        finish_route     chạy hết cả lộ trình rồi mới về sạc
  * Khẩn cấp: bỏ nhiệm vụ ngay, đi thẳng về sạc.
  * Đang sạc: xác nhận bằng tín hiệu tiếp xúc (PLC) HOẶC dòng sạc BMS; không xác nhận được thì thử lại, quá số lần thì báo lỗi.
  * Sạc đầy: theo `resume_policy` — resume (chạy lại phần bị bỏ) hoặc idle (rảnh chờ lệnh).
  * Người vận hành bấm Huỷ: ngừng tự về sạc cho tới khi pin hồi lên trên low + hysteresis hoặc có sạc thật.
Điều phối nhiều robot / nhiều trạm sạc (xếp hàng, giữ trạm) KHÔNG nằm ở đây — dành cho ACS.
"""
from __future__ import annotations

import math
from dataclasses import asdict, dataclass, field
from typing import Any, Optional

# ── trạng thái ────────────────────────────────────────────────────────────────
NORMAL = "NORMAL"          # bình thường, theo dõi pin
PENDING = "PENDING"        # pin thấp, đang chờ tới điểm an toàn để bỏ nhiệm vụ
GOING = "GOING"            # đang đi về trạm sạc
CHARGING = "CHARGING"      # đang sạc (đã vào trạm)
SUPPRESSED = "SUPPRESSED"  # người vận hành đã huỷ — không tự về sạc nữa tới khi pin hồi / có sạc
FAULT = "FAULT"            # không vào sạc được sau nhiều lần thử

# ── lệnh controller yêu cầu node thực hiện ───────────────────────────────────
ABANDON = "ABANDON"                    # bỏ nhiệm vụ đang chạy ở ranh giới waypoint; node lưu phần dở để chạy lại
ABANDON_EMERGENCY = "ABANDON_EMERGENCY"  # bỏ ngay (khẩn cấp); phần dở chạy lại từ đầu waypoint hiện tại
GO_CHARGE = "GO_CHARGE"                # tạo order về trạm sạc
CHARGE_DONE = "CHARGE_DONE"            # sạc đầy: kết thúc phiên sạc (order COMPLETED)
REDOCK = "REDOCK"                      # mất tiếp xúc/không thấy sạc: kết thúc order sạc cũ để đậu lại (đi kèm GO_CHARGE)
CHARGE_FAULT = "CHARGE_FAULT"          # hết số lần thử: kết thúc order sạc, báo lỗi
RESUME_MISSION = "RESUME_MISSION"      # chạy lại phần nhiệm vụ đã bỏ
DROP_MISSION = "DROP_MISSION"          # bỏ phần dở đã lưu (huỷ / lỗi)

MISSION_POLICIES = ("finish_waypoint", "finish_route")
RESUME_POLICIES = ("resume", "idle")
CONTACT_SOURCES = ("none", "sensor_mask", "pio_in")

# Hệ số dự phòng: ngưỡng khẩn cấp thấp hơn mức này sẽ chạm E302 (chặn AUTO) trước khi kịp về sạc
E302_CRITICAL_PCT = 10.0


@dataclass
class ChargeConfig:
    enabled: bool = True
    low_pct: float = 25.0              # bắt đầu về sạc
    emergency_pct: float = 12.0        # khẩn cấp: bỏ nhiệm vụ ngay
    full_pct: float = 90.0             # đủ pin để quay lại làm việc
    mission_policy: str = "finish_waypoint"
    resume_policy: str = "resume"
    # tín hiệu tiếp xúc trạm sạc (từ PLC IO Mega2560, qua /agv/plc/io_state)
    contact_source: str = "none"       # none | sensor_mask | pio_in
    contact_bit: int = 8               # bit trong sensor_mask (0..15) hoặc pio_in_mask (0..7)
    contact_active_high: bool = True
    # nhận biết đang sạc bằng dòng BMS (dương = sạc, theo agv_bms_can current_sign)
    charge_current_a: float = 0.5
    verify_timeout_s: float = 30.0     # vào trạm xong, tối đa chừng này giây phải thấy tín hiệu sạc
    lost_timeout_s: float = 10.0       # đang sạc mà mất tín hiệu quá chừng này giây => thử đậu lại
    max_attempts: int = 3
    retry_s: float = 10.0
    hysteresis_pct: float = 3.0
    emergency_speed_pct: float = 50.0  # giảm tốc khi chạy về sạc khẩn cấp (/speed_limit)

    def to_dict(self) -> dict:
        return asdict(self)


def _num(v: Any, default: float, lo: float, hi: float) -> float:
    try:
        f = float(v)
    except (TypeError, ValueError):
        return default
    if math.isnan(f):
        return default
    return max(lo, min(hi, f))


def _bool(v: Any, default: bool) -> bool:
    if isinstance(v, bool):
        return v
    if isinstance(v, (int, float)):
        return bool(v)
    if isinstance(v, str):
        s = v.strip().lower()
        if s in ("1", "true", "yes", "on"):
            return True
        if s in ("0", "false", "no", "off"):
            return False
    return default


def config_from_dict(d: Any, base: Optional[ChargeConfig] = None) -> tuple[ChargeConfig, list[str]]:
    """Kiểm tra + chuẩn hoá cấu hình. Trả (cfg, cảnh_báo). Giá trị sai kiểu/ngoài khoảng được kẹp, không ném lỗi."""
    c = ChargeConfig(**asdict(base)) if base else ChargeConfig()
    warns: list[str] = []
    if not isinstance(d, dict):
        return c, ["config_not_dict"]
    c.enabled = _bool(d.get("enabled", c.enabled), c.enabled)
    c.low_pct = _num(d.get("low_pct"), c.low_pct, 5.0, 95.0)
    c.emergency_pct = _num(d.get("emergency_pct"), c.emergency_pct, 3.0, 90.0)
    c.full_pct = _num(d.get("full_pct"), c.full_pct, 20.0, 100.0)
    mp = str(d.get("mission_policy", c.mission_policy))
    c.mission_policy = mp if mp in MISSION_POLICIES else c.mission_policy
    rp = str(d.get("resume_policy", c.resume_policy))
    c.resume_policy = rp if rp in RESUME_POLICIES else c.resume_policy
    cs = str(d.get("contact_source", c.contact_source))
    c.contact_source = cs if cs in CONTACT_SOURCES else c.contact_source
    maxbit = 7 if c.contact_source == "pio_in" else 15
    try:
        c.contact_bit = max(0, min(maxbit, int(d.get("contact_bit", c.contact_bit))))
    except (TypeError, ValueError):
        pass
    c.contact_active_high = _bool(d.get("contact_active_high", c.contact_active_high), c.contact_active_high)
    c.charge_current_a = _num(d.get("charge_current_a"), c.charge_current_a, 0.05, 50.0)
    c.verify_timeout_s = _num(d.get("verify_timeout_s"), c.verify_timeout_s, 3.0, 300.0)
    c.lost_timeout_s = _num(d.get("lost_timeout_s"), c.lost_timeout_s, 1.0, 300.0)
    c.retry_s = _num(d.get("retry_s"), c.retry_s, 1.0, 300.0)
    c.hysteresis_pct = _num(d.get("hysteresis_pct"), c.hysteresis_pct, 0.0, 20.0)
    c.emergency_speed_pct = _num(d.get("emergency_speed_pct"), c.emergency_speed_pct, 10.0, 100.0)
    try:
        c.max_attempts = max(1, min(10, int(d.get("max_attempts", c.max_attempts))))
    except (TypeError, ValueError):
        pass

    # quan hệ giữa các ngưỡng: emergency < low < full
    if c.emergency_pct >= c.low_pct:
        c.emergency_pct = max(3.0, c.low_pct - 5.0)
        warns.append("emergency_adjusted: ngưỡng khẩn cấp phải nhỏ hơn ngưỡng bắt đầu về sạc")
    if c.full_pct <= c.low_pct + 5.0:
        c.full_pct = min(100.0, c.low_pct + 15.0)
        warns.append("full_adjusted: ngưỡng sạc đầy phải lớn hơn ngưỡng bắt đầu về sạc ít nhất 5%")
    if c.emergency_pct < E302_CRITICAL_PCT:
        warns.append(f"emergency_below_e302: ngưỡng khẩn cấp {c.emergency_pct:g}% thấp hơn mức nguy kịch E302 "
                     f"({E302_CRITICAL_PCT:g}%) — robot có thể bị chặn chế độ AUTO trước khi kịp về sạc")
    return c, warns


# ── chọn trạm sạc ─────────────────────────────────────────────────────────────
def pick_station(stations: list[dict], pose: Optional[tuple[float, float]],
                 exclude: Optional[set[str]] = None) -> Optional[dict]:
    """Trạm sạc gần nhất theo đường chim bay. Không biết vị trí => trạm đầu danh sách. Danh sách rỗng => None."""
    exclude = exclude or set()
    cands = []
    for s in stations or []:
        try:
            x, y = float(s["x"]), float(s["y"])
        except (KeyError, TypeError, ValueError):
            continue
        if str(s.get("id", "")) in exclude:
            continue
        cands.append((x, y, s))
    if not cands:
        return None
    if pose is None:
        return cands[0][2]
    px, py = pose
    return min(cands, key=lambda c: math.hypot(c[0] - px, c[1] - py))[2]


# ── đọc tín hiệu tiếp xúc ─────────────────────────────────────────────────────
def read_contact(cfg: ChargeConfig, sensor_mask: Optional[int], pio_in_mask: Optional[int]) -> Optional[bool]:
    """True = đã tiếp xúc trạm sạc. None = không cấu hình hoặc chưa có dữ liệu PLC."""
    if cfg.contact_source == "sensor_mask":
        mask = sensor_mask
    elif cfg.contact_source == "pio_in":
        mask = pio_in_mask
    else:
        return None
    if mask is None:
        return None
    bit = bool((int(mask) >> int(cfg.contact_bit)) & 1)
    return bit if cfg.contact_active_high else (not bit)


@dataclass
class ChargeInputs:
    now: float
    pct: Optional[float] = None              # 0..100; None = chưa biết
    current_a: Optional[float] = None        # dòng BMS (dương = sạc)
    contact: Optional[bool] = None           # tín hiệu tiếp xúc; None = không có
    can_act: bool = True                     # robot ở AUTO, không ESTOP/FAULT
    has_order: bool = False                  # đang có order (kể cả PAUSED/FAILED)
    order_is_charge: bool = False            # order hiện tại là order về sạc
    in_charge_step: bool = False             # MissionState == CHARGING (đã tới trạm, đang ở bước CHARGE_START)
    at_boundary: bool = False                # đang ở ranh giới waypoint, chưa bắt đầu bước kế (an toàn để bỏ)
    stations_available: bool = True
    acs_manages: bool = False                # 5.1: ACS đang nối và giữ quyền điều phối -> ACS gọi xe đi sạc theo khoá đường của cả đội


@dataclass
class ChargeStatus:
    state: str = NORMAL
    level: str = "ok"                        # ok | low | emergency
    reason: str = ""
    attempts: int = 0
    charging: bool = False                   # đang nhận được điện (tiếp xúc hoặc dòng)
    contact: Optional[bool] = None
    blocked: str = ""                        # lý do cần về sạc mà chưa làm được (not_auto, no_station...)
    warnings: list[str] = field(default_factory=list)


class ChargeController:
    def __init__(self, cfg: Optional[ChargeConfig] = None) -> None:
        self.cfg = cfg or ChargeConfig()
        self.state = NORMAL
        self.level = "ok"
        self.reason = ""
        self.attempts = 0
        self.blocked = ""
        self.charging = False
        self.contact: Optional[bool] = None
        self.emergency = False               # phiên về sạc hiện tại là khẩn cấp
        self.has_saved = False               # node đã lưu phần nhiệm vụ dở
        self._since = 0.0                    # mốc vào trạng thái hiện tại
        self._seen_sig = False               # từ lúc vào CHARGING đã từng thấy tín hiệu sạc
        self._sig_off_since: Optional[float] = None
        self._last_goto = -1e9

    # ── API cho node ───────────────────────────────────────────
    def set_config(self, cfg: ChargeConfig) -> None:
        self.cfg = cfg

    def user_cancel(self, now: float) -> list[str]:
        """Người vận hành huỷ phiên về sạc / sạc. Trả lệnh cần làm (bỏ phần dở đã lưu)."""
        cmds: list[str] = []
        if self.state in (PENDING, GOING, CHARGING, FAULT):
            self._enter(SUPPRESSED, now, "operator_cancel")
            self.emergency = False
            if self.has_saved:
                cmds.append(DROP_MISSION)
                self.has_saved = False
        return cmds

    def reset(self, now: float) -> None:
        """Người vận hành xác nhận đã xử lý (vd sau FAULT): về NORMAL, cho phép tự về sạc lại."""
        self._enter(NORMAL, now, "operator_reset")
        self.emergency = False
        self.has_saved = False

    def blocks_new_work(self) -> bool:
        """Đang trong quy trình sạc: không tự bắt đầu chu kỳ mới của chương trình tự chủ."""
        return self.cfg.enabled and self.state in (PENDING, GOING, CHARGING)

    def status(self) -> ChargeStatus:
        return ChargeStatus(self.state, self.level, self.reason, self.attempts, self.charging, self.contact,
                            self.blocked)

    # ── nội bộ ─────────────────────────────────────────────────
    def _enter(self, st: str, now: float, reason: str = "") -> None:
        self.state, self.reason, self._since = st, reason, now
        self._seen_sig = False
        self._sig_off_since = None
        if st in (NORMAL, SUPPRESSED):
            self.attempts = 0
            self.blocked = ""

    def _signal(self, i: ChargeInputs) -> bool:
        """Có tín hiệu đang sạc? Tiếp xúc (nếu cấu hình) HOẶC dòng BMS vượt ngưỡng."""
        by_contact = bool(i.contact) if i.contact is not None else False
        by_current = (i.current_a is not None and i.current_a >= self.cfg.charge_current_a)
        return by_contact or by_current

    def _can_verify(self, i: ChargeInputs) -> bool:
        """Có nguồn nào để biết đang sạc không? Không có (không tiếp xúc, BMS không báo dòng) => không thể xác nhận."""
        return i.contact is not None or i.current_a is not None

    def _go(self, now: float, cmds: list, emergency: bool) -> None:
        self.emergency = emergency
        self.attempts += 1
        self._last_goto = now
        cmds.append(GO_CHARGE)
        if self.state != GOING:
            self._enter(GOING, now, "emergency" if emergency else "low_battery")
        else:
            self._since = now
        self.blocked = ""

    def update(self, i: ChargeInputs) -> list[str]:
        cfg, now = self.cfg, i.now
        cmds: list[str] = []
        self.contact = i.contact
        sig = self._signal(i)
        self.charging = sig

        if not cfg.enabled:
            if self.state != NORMAL:
                self._enter(NORMAL, now, "disabled")
                self.level = "ok"
            return cmds

        pct = i.pct
        # mức pin (có hysteresis để không chớp khi quanh ngưỡng)
        if pct is None:
            self.level = "ok"
        elif pct <= cfg.emergency_pct:
            self.level = "emergency"
        elif pct <= cfg.low_pct:
            self.level = "low"
        elif self.level != "ok" and pct >= cfg.low_pct + cfg.hysteresis_pct:
            self.level = "ok"
        elif self.level == "emergency":                       # tụt khỏi emergency nhưng vẫn dưới low
            self.level = "low"

        # ── SUPPRESSED: chờ pin hồi hoặc có sạc thật ────────────
        if self.state == SUPPRESSED:
            if sig or (pct is not None and pct >= cfg.low_pct + cfg.hysteresis_pct):
                self._enter(NORMAL, now, "recovered")
            return cmds

        # ── FAULT: chờ người xử lý; thoát khi sạc được hoặc pin hồi ──
        if self.state == FAULT:
            if sig and pct is not None and pct >= cfg.low_pct + cfg.hysteresis_pct:
                self._enter(NORMAL, now, "recovered")
            return cmds

        # ── NORMAL ─────────────────────────────────────────────
        if self.state == NORMAL:
            if i.order_is_charge:                                # người dùng tự bấm "về sạc"
                self.emergency = self.level == "emergency"
                self._enter(GOING, now, "manual")
                return cmds
            if pct is None or sig:
                self.blocked = ""
                return cmds                                      # đang cắm sạc bằng tay cũng không can thiệp
            if self.level == "ok":
                self.blocked = ""
                return cmds
            if not self._can_act(i):
                return cmds
            if self.level == "emergency":
                self._begin_abandon_and_go(i, cmds, emergency=True)
                return cmds
            # low
            if i.acs_manages:                                    # 5.1: xe tự đi thì không theo khoá đường của ACS; chỉ tự đi khi khẩn cấp
                self.blocked = "acs"
                return cmds
            if not i.has_order:
                self._go(now, cmds, emergency=False)
            else:
                self._enter(PENDING, now, "low_battery")
                self._pending_step(i, cmds)
            return cmds

        # ── PENDING ────────────────────────────────────────────
        if self.state == PENDING:
            if pct is None or self.level == "ok":                # pin hồi (vd cắm sạc tay)
                self._enter(NORMAL, now, "recovered")
                return cmds
            if not self._can_act(i):
                return cmds
            if self.level == "emergency":
                self._begin_abandon_and_go(i, cmds, emergency=True)
                return cmds
            self._pending_step(i, cmds)
            return cmds

        # ── GOING ──────────────────────────────────────────────
        if self.state == GOING:
            if i.in_charge_step:
                self._enter(CHARGING, now, "docked")
                return cmds
            if i.order_is_charge:
                return cmds                                      # đang chạy tới trạm
            if not self._can_act(i):
                return cmds
            # order về sạc đã mất (bị thay thế, lỗi, khởi động lại) -> thử lại có giới hạn
            if now - self._last_goto >= cfg.retry_s:
                if self.attempts >= cfg.max_attempts:
                    self._fault(now, cmds, "go_charge_failed")
                else:
                    if i.has_order:                              # có order khác đang chiếm: nhường nếu emergency
                        if self.level == "emergency":
                            self._begin_abandon_and_go(i, cmds, emergency=True)
                        return cmds
                    self._go(now, cmds, self.emergency)
            return cmds

        # ── CHARGING ───────────────────────────────────────────
        if self.state == CHARGING:
            if not i.in_charge_step:                             # bước sạc bị thay (huỷ do lệnh khác)
                if not i.order_is_charge:
                    self._enter(NORMAL if (pct is not None and pct >= cfg.full_pct) else SUPPRESSED, now, "left_charging")
                    if self.has_saved:
                        cmds.append(DROP_MISSION)
                        self.has_saved = False
                return cmds
            if sig:
                self._seen_sig = True
                self._sig_off_since = None
            elif self._sig_off_since is None:
                self._sig_off_since = now
            # đầy pin
            if pct is not None and pct >= cfg.full_pct:
                self.emergency = False
                cmds.append(CHARGE_DONE)
                if cfg.resume_policy == "resume" and self.has_saved:
                    cmds.append(RESUME_MISSION)
                elif self.has_saved:
                    cmds.append(DROP_MISSION)
                self.has_saved = False
                self._enter(NORMAL, now, "full")
                self.level = "ok"
                return cmds
            # xác nhận đang sạc / phát hiện mất tiếp xúc (chỉ khi có nguồn tín hiệu để kiểm tra)
            if self._can_verify(i) and not sig:
                limit = cfg.lost_timeout_s if self._seen_sig else cfg.verify_timeout_s
                since = (self._sig_off_since if self._seen_sig else self._since) or now
                if now - since >= limit:
                    if self.attempts >= cfg.max_attempts:
                        self._fault(now, cmds, "no_charging_detected")
                    else:
                        self._redock(now, cmds, "contact_lost" if self._seen_sig else "no_charging_detected")
            return cmds

        return cmds

    # ── tiện ích ──────────────────────────────────────────────
    def _can_act(self, i: ChargeInputs) -> bool:
        if not i.can_act:
            self.blocked = "not_auto"
            return False
        if not i.stations_available:
            self.blocked = "no_station"
            return False
        self.blocked = ""
        return True

    def _pending_step(self, i: ChargeInputs, cmds: list) -> None:
        cfg = self.cfg
        if not i.has_order:
            self._go(i.now, cmds, emergency=False)
        elif cfg.mission_policy == "finish_waypoint" and i.at_boundary:
            cmds.append(ABANDON)
            self.has_saved = True
            self._go(i.now, cmds, emergency=False)
        # finish_route: chờ order kết thúc (has_order False)

    def _begin_abandon_and_go(self, i: ChargeInputs, cmds: list, emergency: bool) -> None:
        if i.has_order and not i.order_is_charge:
            cmds.append(ABANDON_EMERGENCY)
            self.has_saved = True
        self._go(i.now, cmds, emergency)

    def _redock(self, now: float, cmds: list, why: str) -> None:
        cmds.append(REDOCK)
        self._go(now, cmds, self.emergency)
        self.reason = why

    def _fault(self, now: float, cmds: list, why: str) -> None:
        cmds.append(CHARGE_FAULT)
        self._enter(FAULT, now, why)
