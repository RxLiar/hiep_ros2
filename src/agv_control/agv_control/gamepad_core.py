"""gamepad_core.py (5.2.0) — luật lái xe bằng tay cầm kiểu PS5. Thuần Python, không cần ROS, không cần tay cầm.

    Giữ L1            xe mới được chạy (thả ra là dừng), tốc độ thường
    Giữ L1 + R1       tốc độ nhanh
    R2                phanh. Bóp nhẹ giảm tốc, bóp nửa cò trở lên là dừng hẳn. Phanh luôn thắng L1 và R1
    Cần trái          tiến / lùi
    Cần phải          quay trái / phải  (đổi được: steer = "left" dồn hết vào cần trái)

An toàn:
  * Mất tín hiệu tay cầm, rút dây, vừa cắm lại, dừng khẩn: lệnh về 0 và phải THẢ L1 rồi bấm lại mới chạy tiếp.
  * Bluetooth đứt thì Linux giữ nguyên trạng thái nút cuối cùng trong vài giây. Vì vậy không tin vào nút: phải có nhịp đều từ
    tay cầm (link_age). Tay cầm USB thường không có nhịp: giữ cần yên quá SILENT_S thì tạm dừng.
"""
from __future__ import annotations

import math
from dataclasses import dataclass

AUTO, MANUAL, MAINTENANCE, FAULT, ESTOP = 0, 1, 2, 3, 4
MS_WAITING_TRANSFER, MS_CHARGING, MS_WAITING_CONFIRM = 3, 4, 8

DEFAULT = {"enabled": True, "v_normal": 0.5, "v_fast": 1.0, "w_normal": 0.5, "w_fast": 0.8, "steer": "right",
           "wired": False, "swap": False}
RANGES = {"v_normal": (0.05, 1.0), "v_fast": (0.05, 1.5), "w_normal": (0.1, 1.0), "w_fast": (0.1, 1.5)}

DEADZONE = 0.12          # cần nhả tay vẫn lệch vài %
BRAKE_FULL = 0.5         # bóp cò từ đây trở lên = dừng hẳn
BRAKE_MIN = 0.04
LINK_S = 0.25            # nhịp của tay cầm im quá lâu này = mất sóng
STOP_TAIL_S = 2.0        # thả L1 hoặc mất sóng khi xe đang lăn: giữ yêu cầu hãm ở safety_monitor tối đa ngần này
SILENT_S = 3.0           # tay cầm USB thường, không có nhịp: giữ cần yên lâu quá thì tạm dừng, nhích cần là đi tiếp (wired = True: bỏ giới hạn)
SILENT_BT_S = 1.0
ACC, DEC, BRAKE = 0.6, 1.5, 2.5          # m/s²
ANG_ACC, ANG_DEC = 1.5, 3.0              # rad/s²


def clean_config(d, base: dict | None = None) -> dict:
    out = dict(DEFAULT if base is None else base)
    if not isinstance(d, dict):
        return out
    for k in ("enabled", "wired", "swap"):
        if isinstance(d.get(k), bool):
            out[k] = d[k]
    if d.get("steer") in ("right", "left"):
        out["steer"] = d["steer"]
    for k, (lo, hi) in RANGES.items():
        v = d.get(k)
        if isinstance(v, (int, float)) and not isinstance(v, bool) and math.isfinite(v):
            out[k] = round(max(lo, min(hi, float(v))), 3)
    out["v_fast"], out["w_fast"] = max(out["v_fast"], out["v_normal"]), max(out["w_fast"], out["w_normal"])
    return out


@dataclass
class Pad:
    """Trạng thái tay cầm. Cần: -1..1, dương = lên / sang phải. Cò: 0..1."""
    present: bool = False
    l1: bool = False
    r1: bool = False
    r2: float = 0.0
    lx: float = 0.0
    ly: float = 0.0
    rx: float = 0.0
    beat: bool = False           # tay cầm có nhịp đều (cảm biến chuyển động) hay không
    age: float = 1e9             # giây từ tin gần nhất (nhịp, hoặc thay đổi bất kỳ nếu không có nhịp)
    bt: bool = False             # nối bằng Bluetooth
    epoch: int = 0               # tăng mỗi lần mở lại tay cầm


@dataclass
class Robot:
    mode: int | None = None      # None = không có mode_manager
    mission: int = 0
    hold: str = ""               # HMI báo xe đang bận chuyển hàng theo chuyến của HMI
    still: bool = False          # lệnh ra bánh đã về 0


@dataclass
class Out:
    lin: float = 0.0
    ang: float = 0.0
    driving: bool = False        # người đang cầm lái (L1 đúng luật và có đẩy cần)
    brake: bool = False          # R2 đang phanh
    stop: bool = False           # yêu cầu safety_monitor hãm (R2, hoặc vừa thả L1 / mất sóng khi đang lái)
    fast: bool = False
    publish: bool = False        # có gửi lệnh tốc độ nhịp này không
    want_manual: bool = False
    why: str = ""                # mã lý do không chạy, "" = bình thường


def shape(v: float) -> float:
    """Vùng chết + nửa đầu cần mịn hơn."""
    a = abs(v)
    if not math.isfinite(a) or a <= DEADZONE:
        return 0.0
    a = min(1.0, (a - DEADZONE) / (0.95 - DEADZONE))         # 95 % hành trình đã là hết ga
    return math.copysign(0.6 * a + 0.4 * a ** 3, v)


def _toward(cur: float, goal: float, up: float, down: float) -> float:
    if cur * goal < 0:
        goal = 0.0                                             # đổi chiều: về 0 trước
    step = up if abs(goal) > abs(cur) else down
    return cur + max(-step, min(step, goal - cur))


class Teleop:
    def __init__(self, cfg: dict | None = None):
        self.cfg = clean_config(cfg)
        self.v = self.w = 0.0
        self.armed = False           # đã thấy L1 ở trạng thái thả kể từ lần khoá gần nhất
        self._epoch = None
        self._tail = 0.0             # còn gửi số 0 thêm bao lâu sau khi thả
        self._halt = 0.0
        self._was = False            # nhịp trước đang lái

    def _lock(self) -> None:
        self.armed = False

    def step(self, p: Pad, r: Robot, dt: float) -> Out:
        dt = max(0.0, min(0.1, dt))
        c, o = self.cfg, Out()
        if p.epoch != self._epoch:
            self._epoch = p.epoch; self._lock()
        link = p.present and (p.age <= LINK_S if p.beat else True)
        if not link or not c["enabled"]:
            self._lock()
            o.why = "off" if p.present and not c["enabled"] else "lost" if p.present else "none"
            if self._was or self.v or self.w:
                self._tail, self._halt = 0.5, STOP_TAIL_S
            self.v = self.w = 0.0; self._was = False
            return self._finish(o, r, dt)

        o.brake = p.r2 >= BRAKE_FULL
        if r.mode == ESTOP:
            self._lock()
        elif not p.l1:
            self.armed = True
        hold = p.l1 and self.armed
        steer = shape(p.lx if c["steer"] == "left" else p.rx)
        push = shape(p.ly) != 0.0 or steer != 0.0
        busy = bool(r.hold) or r.mission in (MS_WAITING_TRANSFER, MS_WAITING_CONFIRM, MS_CHARGING)

        if r.mode == ESTOP:
            o.why = "estop"
        elif p.l1 and not self.armed:
            o.why = "rearm"
        elif hold and push and busy:
            o.why = "charging" if r.mission == MS_CHARGING else "transfer"
        elif hold and push and not p.beat and (p.bt or not c["wired"]) and p.age > (SILENT_BT_S if p.bt else SILENT_S):
            # Không biết sóng còn hay mất. Bộ thu không dây có thể giữ nguyên nút cuối cùng khi tay cầm ra khỏi tầm.
            o.why = "silent"
        go = hold and push and not o.why

        # đang tự chạy mà bóp phanh: chuyển lái tay luôn, để thả phanh ra xe không tự chạy tiếp
        o.want_manual = not busy and (go and r.mode in (AUTO, FAULT) or o.brake and r.mode == AUTO)
        o.fast = bool(go and p.r1)
        vmax, wmax = (c["v_fast"], c["w_fast"]) if o.fast else (c["v_normal"], c["w_normal"])
        ease = 0.0 if o.brake else 1.0 - (p.r2 / BRAKE_FULL if p.r2 > BRAKE_MIN else 0.0)
        tv, tw = (shape(p.ly) * vmax * ease, -steer * wmax * ease) if go else (0.0, 0.0)
        dec = BRAKE if p.r2 > BRAKE_MIN else DEC
        self.v = _toward(self.v, tv, ACC * dt, dec * dt)
        self.w = _toward(self.w, tw, ANG_ACC * dt, ANG_DEC * dt)
        if go and r.mode not in (None, MANUAL, MAINTENANCE):
            o.why, self.v, self.w = "mode", 0.0, 0.0           # đang chờ mode_manager chuyển sang lái tay
        if go or self.v or self.w or o.brake:
            self._tail = 0.5
        if o.why == "silent":
            if self._was:
                self._halt = STOP_TAIL_S
        elif hold:
            self._halt = 0.0                                   # đang giữ L1: đưa cần về giữa là giảm tốc êm theo hồ sơ hàng
        elif self._was:
            self._halt = STOP_TAIL_S
        o.driving, self._was = go, hold and o.why != "silent" and (go or self._was)
        return self._finish(o, r, dt)

    def _finish(self, o: Out, r: Robot, dt: float) -> Out:
        o.lin, o.ang = self.v, self.w
        if r.still and not (self.v or self.w):
            self._halt = 0.0                                   # xe đã đứng: nhả phanh ngay, không chặn joystick HMI hay nút Tiếp tục
        o.stop = o.brake or self._halt > 0
        o.publish = self._tail > 0
        self._tail, self._halt = max(0.0, self._tail - dt), max(0.0, self._halt - dt)
        return o
