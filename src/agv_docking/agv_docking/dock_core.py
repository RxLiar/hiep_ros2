"""Bộ điều khiển docking băng tải (4.23) — thuần Python, không cần ROS; node chỉ nạp cảm biến và gửi (v, w).

Trình tự DOCK:
    WAIT_READY  (băng tải báo sẵn sàng qua PIO, nếu hồ sơ yêu cầu)
    APPROACH    lùi (hoặc tiến) thẳng song song mặt băng tải: sửa lệch ngang + góc theo lidar, giảm tốc theo quãng còn lại
    SETTLE      dừng, chờ ổn định, đo lại
    YAW_FIX     xoay tại chỗ thật chậm nếu chỉ lệch góc
    RETRY_OUT   lệch ngang quá sai số -> đi ra rồi vào lại (tối đa max_retries)
    DONE / FAILED
UNDOCK: đi ngược hướng vào đúng quãng ``approach_dist_m`` (giữ hướng theo odom), dừng.

Luật lái (xe vi sai, hai chiều): e = lệch ngang so với đích, φ = góc robot so với mặt băng tải.
    ḋ = -s·v·sin φ  (s = +1 băng tải bên trái, -1 bên phải)  =>  chọn sin φ_d = s·k_lat·e / v  (để ė = -k_lat·e)
    ω = k_yaw·(φ_d - φ)
Vì v mang dấu (âm khi lùi) nên cùng một luật dùng được cho lùi và tiến.

Mã lỗi: D01 băng tải không sẵn sàng, D02 không thấy mặt băng tải, D03 không đạt sai số sau khi thử lại,
        D04 vật cản quá lâu, D05 quá thời gian, D06 hồ sơ sai.
"""
from __future__ import annotations

import math
from dataclasses import dataclass
from typing import Optional

from agv_docking.detect import Measurement
from agv_docking.profile import DockProfile

IDLE, WAIT_READY, APPROACH, SETTLE, YAW_FIX, RETRY_OUT, UNDOCKING, DONE, FAILED = (
    "IDLE", "WAIT_READY", "APPROACH", "SETTLE", "YAW_FIX", "RETRY_OUT", "UNDOCKING", "DONE", "FAILED")


def _clamp(v: float, lo: float, hi: float) -> float:
    return lo if v < lo else hi if v > hi else v


def _ang(a: float) -> float:
    return math.atan2(math.sin(a), math.cos(a))


@dataclass
class Output:
    v: float = 0.0
    w: float = 0.0
    state: str = IDLE
    detail: str = ""


class DockController:
    def __init__(self, profile: DockProfile) -> None:
        self.p = profile
        self.state = IDLE
        self.error_code = ""
        self.detail = ""
        self.result: dict = {}
        self._acc: list = []                 # 4.32: các lần đo lúc xe đứng yên
        self._yaw_f: Optional[float] = None
        self.yaw_fixes = 0

    # ------------------------------------------------------------------ bắt đầu
    def start_dock(self, now: float, odom: tuple[float, float, float], extra_m: float = 0.0) -> None:
        """extra_m (4.32): xe dừng lệch điểm chờ bao nhiêu theo hướng vào -> đi thêm / bớt chừng đó để tới đúng chỗ."""
        errs = self.p.validate()
        self.__init__(self.p)
        if errs:
            self._fail("D06", "; ".join(errs))
            return
        self.mode = "dock"
        self.t0 = now
        self.retries = 0
        self._origin(odom, self.p.approach_dist_m + self.p.offset_long_m + extra_m)
        self.lat0: Optional[float] = None
        self.last_meas_t = now
        self.obst_since: Optional[float] = None
        self.state = WAIT_READY if self.p.require_ready else APPROACH
        self.t_state = now

    def start_undock(self, now: float, odom: tuple[float, float, float]) -> None:
        self.__init__(self.p)
        self.mode = "undock"
        self.t0 = now
        self._origin(odom, self.p.approach_dist_m + self.p.offset_long_m)   # 4.27.0: ra đúng điểm chờ
        self.obst_since = None
        self.state, self.t_state = UNDOCKING, now

    # 4.27.0: đích sau khi bù sai số (offset_*). Đích dạy (target_*) giữ nguyên trong hồ sơ.
    def _tgt_lat(self) -> Optional[float]:
        p = self.p
        base = (p.target_center_m if p.target_center_m is not None else self.lat0) if p.is_end else \
            (p.target_lateral_m if p.target_lateral_m is not None else self.lat0)
        return None if base is None else base - p.offset_lat_m     # đầu/đuôi: robot sang trái -> tâm băng tải (y) giảm

    def _tgt_angle(self) -> float:
        k = 1.0 if self.p.is_end else -1.0                         # bên hông: α giảm khi quay trái; đầu/đuôi: tăng
        return self.p.target_angle_rad + k * math.radians(self.p.offset_yaw_deg)

    def _origin(self, odom, dist: float) -> None:
        self.ox, self.oy, self.oyaw = odom
        self.goal_dist = float(dist)

    def _travelled(self, odom, direction: int) -> float:
        x, y, _ = odom
        return ((x - self.ox) * math.cos(self.oyaw) + (y - self.oy) * math.sin(self.oyaw)) * direction

    def _fail(self, code: str, msg: str) -> Output:
        self.state, self.error_code, self.detail = FAILED, code, msg
        return Output(0.0, 0.0, FAILED, msg)

    def teach(self, m: Measurement) -> dict:
        """Robot đang đứng ĐÚNG chỗ (người vận hành chỉnh tay) -> lấy số đo làm đích của hồ sơ."""
        if not m.ok:
            return {"ok": False, "detail": m.detail}
        out = {"ok": True, "target_lateral_m": round(m.lateral_m, 4), "target_angle_rad": round(m.angle_rad, 5),
               "target_reflector_x_m": None if m.reflector_x_m is None else round(m.reflector_x_m, 4)}
        if self.p.is_end:
            out["target_center_m"] = round(m.center_m, 4)
        return out

    # ------------------------------------------------------------------ vòng điều khiển (20–50 Hz)
    def step(self, now: float, odom: tuple[float, float, float], meas: Measurement,
             ready: Optional[bool] = None, obstacle: bool = False) -> Output:
        p = self.p
        if self.state in (IDLE, DONE, FAILED):
            return Output(0.0, 0.0, self.state, self.detail)
        if now - self.t0 > p.timeout_s:
            return self._fail("D05", f"quá {p.timeout_s:.0f} s")
        moving = self.state in (APPROACH, RETRY_OUT, UNDOCKING)
        if moving and obstacle:
            self.obst_since = self.obst_since or now
            if now - self.obst_since > p.obstacle_timeout_s:
                return self._fail("D04", "vật cản trên đường docking quá lâu")
            return Output(0.0, 0.0, self.state, "tạm dừng: vật cản")
        self.obst_since = None
        if meas.ok:
            self.last_meas_t = now

        if self.state == WAIT_READY:
            if ready:
                self.state, self.t_state = APPROACH, now
            elif now - self.t_state > p.ready_timeout_s:
                return self._fail("D01", "băng tải chưa báo sẵn sàng (PIO)")
            else:
                return Output(0.0, 0.0, WAIT_READY, "chờ băng tải sẵn sàng")

        if self.state == UNDOCKING:
            d = -p.dir_sign                                   # đi ngược hướng vào
            r = self.goal_dist - self._travelled(odom, d)
            if r <= 0.005:
                self.state, self.detail = DONE, "đã ra khỏi băng tải"
                return Output(0.0, 0.0, DONE, self.detail)
            v = d * _clamp(p.k_v * r, p.v_min, p.v_max)
            w = _clamp(p.k_yaw * _ang(self.oyaw - odom[2]), -p.w_max, p.w_max)
            return Output(v, w, UNDOCKING, f"còn {r:.2f} m")

        if self.state in (APPROACH, RETRY_OUT):
            d = p.dir_sign if self.state == APPROACH else -p.dir_sign
            # quãng còn lại: phản quang (nếu đã dạy + nhìn thấy) hoặc odom
            if self.state == APPROACH and p.is_end and p.target_lateral_m is not None and meas.ok:
                r = meas.lateral_m - p.target_lateral_m + p.offset_long_m   # đầu/đuôi: còn cách mặt băng tải
            elif (self.state == APPROACH and p.target_reflector_x_m is not None and meas.ok
                    and meas.reflector_x_m is not None):
                r = d * (meas.reflector_x_m - p.target_reflector_x_m) + p.offset_long_m
            else:
                r = self.goal_dist - self._travelled(odom, d)
            if r <= 0.003:
                if self.state == RETRY_OUT:
                    self.state = APPROACH
                    self._origin(odom, self.goal_dist + self._last_r)
                    return Output(0.0, 0.0, APPROACH, "vào lại")
                self.state, self.t_state = SETTLE, now
                return Output(0.0, 0.0, SETTLE, "dừng đo")
            v = d * _clamp(p.k_v * r, p.v_min, p.v_max)
            w = 0.0
            if meas.ok and self.state == APPROACH and p.is_end:
                # đầu/đuôi: lệch ngang = giữa mặt băng tải lệch so với đích; φ = góc mặt (robot quay trái -> a > 0)
                if self.lat0 is None:
                    self.lat0 = meas.center_m
                tgt = self._tgt_lat()
                e = meas.center_m - tgt
                phi = meas.angle_rad - self._tgt_angle()
                s = math.sin(p.max_heading_corr_rad)
                phi_d = math.asin(_clamp(p.k_lat * e / v, -s, s))
                w = p.k_yaw * (phi_d - phi)
            elif meas.ok and self.state == APPROACH:
                if self.lat0 is None:
                    self.lat0 = meas.lateral_m
                tgt = self._tgt_lat()
                e = meas.lateral_m - tgt
                phi = -(meas.angle_rad - self._tgt_angle())
                s = math.sin(p.max_heading_corr_rad)
                phi_d = math.asin(_clamp(p.side_sign * p.k_lat * e / v, -s, s))
                w = p.k_yaw * (phi_d - phi)
            elif now - self.last_meas_t > 1.0 and self.state == APPROACH and not p.allow_blind:
                return self._fail("D02", f"không thấy mặt băng tải: {meas.detail}")
            else:                                               # giữ hướng lúc bắt đầu (odom)
                w = p.k_yaw * _ang(self.oyaw - odom[2])
            return Output(v, _clamp(w, -p.w_max, p.w_max), self.state, f"còn {r:.3f} m")

        if self.state == SETTLE:
            if now - self.t_state < min(0.3, p.settle_s * 0.5):
                self._acc = []
            elif meas.ok:
                self._acc.append(meas)
            if now - self.t_state < p.settle_s:
                return Output(0.0, 0.0, SETTLE, "ổn định")
            return self._judge(now, odom, self._mean(meas))

        if self.state == YAW_FIX:
            if not meas.ok:
                return self._fail("D02", "mất mặt băng tải khi chỉnh góc")
            # 4.32: lọc nhiễu từng lần quét; đạt thì DỪNG HẲN rồi đo lại (SETTLE). Trước đây kết luận ngay khi xe còn đang xoay,
            # bằng một lần quét: laser nhiễu hoặc động cơ trễ là lệch 0,6-0,9° mà vẫn báo đạt 0,5°
            raw = meas.angle_rad - self._tgt_angle()
            self._yaw_f = raw if self._yaw_f is None else 0.7 * self._yaw_f + 0.3 * raw
            err = self._yaw_f
            if abs(err) <= p.tol_yaw_rad * 0.5:
                self.state, self.t_state, self._acc = SETTLE, now, []
                return Output(0.0, 0.0, SETTLE, "đo lại sau khi chỉnh góc")
            if now - self.t_state > 8.0:
                return self._fail("D03", f"không chỉnh được góc (còn {math.degrees(err):.2f}°)")
            w = _clamp((-1.5 if p.is_end else 1.5) * err, -0.06, 0.06)   # bên hông: α giảm khi quay trái; đầu/đuôi: ngược lại
            w = math.copysign(max(abs(w), 0.02), w)
            return Output(0.0, w, YAW_FIX, f"chỉnh góc {math.degrees(err):.2f}°")
        return Output(0.0, 0.0, self.state, self.detail)

    def _mean(self, last: Measurement) -> Measurement:
        """4.32: trung bình các lần đo lúc đứng yên (nhiễu giảm theo căn số lần đo)."""
        a = self._acc
        if len(a) < 3:
            return last
        avg = lambda f: sum(f(m) for m in a) / len(a)            # noqa: E731
        refl = [m.reflector_x_m for m in a if m.reflector_x_m is not None]
        return Measurement(True, lateral_m=avg(lambda m: m.lateral_m), angle_rad=avg(lambda m: m.angle_rad),
                           reflector_x_m=sum(refl) / len(refl) if len(refl) * 2 >= len(a) else None,
                           center_m=avg(lambda m: m.center_m), n_points=last.n_points, rms_m=last.rms_m, detail=f"{len(a)} lần đo")

    def _judge(self, now: float, odom, meas: Measurement) -> Output:
        p = self.p
        if p.is_end and p.target_lateral_m is not None and meas.ok:
            long_err = meas.lateral_m - p.target_lateral_m + p.offset_long_m
        elif p.target_reflector_x_m is not None and meas.ok and meas.reflector_x_m is not None:
            long_err = meas.reflector_x_m - p.target_reflector_x_m + p.dir_sign * p.offset_long_m
        else:
            long_err = self.goal_dist - self._travelled(odom, p.dir_sign)
        self._last_r = 0.0
        if not meas.ok:
            if p.allow_blind:
                return self._done(long_err, None, None, "đạt (chỉ theo odom — không đo được mặt băng tải)")
            return self._fail("D02", f"không đo được mặt băng tải khi kiểm tra: {meas.detail}")
        tgt = self._tgt_lat()
        if p.is_end:
            lat_err = meas.center_m - tgt if tgt is not None else 0.0
        else:
            lat_err = meas.lateral_m - tgt if tgt is not None else 0.0
        yaw_err = meas.angle_rad - self._tgt_angle()
        if abs(lat_err) > p.tol_lateral_m or abs(long_err) > p.tol_long_m:
            if self.retries >= p.max_retries:
                return self._fail("D03", f"lệch ngang {lat_err*100:.1f} cm / dọc {long_err*100:.1f} cm sau "
                                         f"{self.retries} lần thử lại")
            self.retries += 1
            self._last_r = long_err * (1 if p.target_reflector_x_m is None else 0)
            self.state, self.lat0 = RETRY_OUT, self.lat0
            self._origin(odom, min(0.8, p.approach_dist_m * 0.7))
            return Output(0.0, 0.0, RETRY_OUT, f"thử lại {self.retries}: lệch ngang {lat_err*100:.1f} cm")
        if abs(yaw_err) > p.tol_yaw_rad * 0.8:
            self.yaw_fixes += 1
            if self.yaw_fixes > 5 and abs(yaw_err) > p.tol_yaw_rad:
                return self._fail("D03", f"không chỉnh được góc (còn {math.degrees(yaw_err):.2f}° sau 5 lần)")
        if abs(yaw_err) > p.tol_yaw_rad * 0.8 and self.yaw_fixes <= 5:
            self.state, self.t_state, self._yaw_f = YAW_FIX, now, None
            return Output(0.0, 0.0, YAW_FIX, "chỉnh góc")
        return self._done(long_err, lat_err, yaw_err, "đạt sai số")

    def _done(self, long_err, lat_err, yaw_err, msg) -> Output:
        self.state, self.detail = DONE, msg
        self.result = {"long_err_m": round(long_err, 4),
                       "lateral_err_m": None if lat_err is None else round(lat_err, 4),
                       "yaw_err_deg": None if yaw_err is None else round(math.degrees(yaw_err), 3),
                       "retries": self.retries}
        return Output(0.0, 0.0, DONE, msg)


def corridor_blocked(pts, direction: int, p: DockProfile, half_len_m: float = 0.95, half_w_m: float = 0.40) -> bool:
    """Có điểm laser trong hành lang ``clear_path_m`` phía trước hướng đi (bỏ phía băng tải, vì băng tải ở sát hông)."""
    x0 = half_len_m if direction > 0 else -half_len_m - p.clear_path_m
    x1 = half_len_m + p.clear_path_m if direction > 0 else -half_len_m
    n = 0
    for x, y, *_ in pts:
        if x0 <= x <= x1 and -half_w_m <= y <= half_w_m:
            n += 1
            if n >= 3:
                return True
    return False


def bypass_rect(p: DockProfile, half_len_m: float = 0.95, half_w_m: float = 0.40, gap_max_m: float = 0.45):
    """(x0, x1, y0, y1) khung robot: vùng băng tải mà lớp an toàn (safety_monitor /safety_bypass) được bỏ qua khi docking.
    Chỉ đúng dải sát mặt băng tải; mọi hướng khác vẫn bảo vệ. Tốc độ bị giới hạn ở v_max docking khi bypass."""
    if p.side in ("left", "right"):
        y0, y1 = half_w_m - 0.03, half_w_m + gap_max_m
        if p.side == "right":
            y0, y1 = -y1, -y0
        return (-half_len_m - 0.15, half_len_m + 0.15, y0, y1)
    reach = p.approach_dist_m + 0.25
    x0, x1 = (half_len_m - 0.03, half_len_m + reach) if p.side == "front" else (-half_len_m - reach, -half_len_m + 0.03)
    return (x0, x1, -p.face_half_width_m, p.face_half_width_m)
