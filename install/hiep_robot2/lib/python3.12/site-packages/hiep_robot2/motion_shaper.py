"""motion_shaper.py (4.27.0) — tăng / giảm tốc êm theo hồ sơ hàng hoá. Thuần Python (test được, không cần ROS).

Đặt TRONG safety_monitor, TRƯỚC các cổng an toàn:

    /cmd_vel (Nav2, joystick HMI, executive...) -> [shaper] -> [vùng an toàn, speed_guard, PLC] -> /cmd_vel_safe

Vì vậy lớp an toàn vẫn cắt tốc độ NGAY (không bị làm êm). Sau khi an toàn cắt, ``sync()`` kéo trạng thái của shaper
về đúng tốc độ thực đã gửi ra, để khi hết vật cản xe tăng tốc lại từ tốc độ thực (êm), không nhảy lên tốc độ cũ.

Gia tốc (độ lớn) trong một pha tăng tốc hoặc giảm tốc, t = thời gian từ đầu pha:

    a(t) = a_max · min(1, (1 − c) + t / T)

  c = 0   -> dùng ngay a_max (như velocity_smoother của Nav2)
  c = 1   -> bắt đầu từ 0, tăng đều lên a_max sau T giây (êm nhất, trôi xa nhất)
  Giảm tốc giữ a_max tới khi dừng hẳn (không làm mềm đoạn cuối — theo yêu cầu, để giảm sai lệch điểm dừng).
Hệ số và thời gian tăng dần RIÊNG cho tăng tốc (accel_coef, accel_ramp_s) và giảm tốc (decel_coef, decel_ramp_s).
Quay: gia tốc góc cố định (angular_accel_rps2), không có hệ số.

Đổi chiều (tiến <-> lùi): hãm về 0 trước theo pha giảm tốc, rồi mới tăng tốc chiều mới.
``precise=True`` (docking / forklift đang xin bypass có giới hạn tốc độ): bỏ hệ số (c = 0) để bám đúng lệnh chậm.
"""
from __future__ import annotations

import math

DEFAULT = {"name": "", "accel_mps2": 0.0, "decel_mps2": 0.0, "angular_accel_rps2": 0.0,
           "accel_coef": 0.0, "decel_coef": 0.0, "accel_ramp_s": 1.0, "decel_ramp_s": 1.0}
RANGES = {"accel_mps2": (0.0, 3.0), "decel_mps2": (0.0, 3.0), "angular_accel_rps2": (0.0, 6.0),
          "accel_coef": (0.0, 1.0), "decel_coef": (0.0, 1.0), "accel_ramp_s": (0.1, 5.0), "decel_ramp_s": (0.1, 5.0)}
DEADBAND = 0.01     # m/s: lệch nhỏ hơn thì không đổi pha (tránh khởi động lại pha khi lệnh Nav2 dao động nhẹ)


def normalize(d) -> dict:
    """Hồ sơ hợp lệ. Thiếu / sai -> giá trị mặc định (0 = không định hình trục đó)."""
    out = dict(DEFAULT)
    if not isinstance(d, dict):
        return out
    out["name"] = str(d.get("name") or "")[:60]
    for k, (lo, hi) in RANGES.items():
        try:
            v = float(d.get(k, out[k]))
        except (TypeError, ValueError):
            continue
        if math.isfinite(v):
            out[k] = max(lo, min(hi, v))
    return out


def accel_at(a_max: float, coef: float, ramp_s: float, t: float) -> float:
    if a_max <= 0:
        return 0.0
    return a_max * min(1.0, (1.0 - coef) + (t / ramp_s if ramp_s > 0 else 1.0))


def stop_profile(v0: float, a_max: float, coef: float, ramp_s: float, dt: float = 0.002) -> tuple[float, float]:
    """(thời gian, quãng) để hãm từ v0 về 0 — dùng để xem trước trên HMI."""
    v, t, s = abs(v0), 0.0, 0.0
    if a_max <= 0 or v <= 0:
        return 0.0, 0.0
    while v > 0 and t < 120.0:
        a = accel_at(a_max, coef, ramp_s, t)
        nv = max(0.0, v - a * dt)
        s += (v + nv) / 2.0 * dt
        v, t = nv, t + dt
    return t, s


class MotionShaper:
    def __init__(self, profile: dict | None = None):
        self.p = normalize(profile)
        self.v = 0.0
        self.w = 0.0
        self.phase = None           # "acc" | "dec" | None (đang giữ tốc độ)
        self.t = 0.0

    @property
    def active(self) -> bool:
        return self.p["accel_mps2"] > 0 or self.p["decel_mps2"] > 0 or self.p["angular_accel_rps2"] > 0

    def set_profile(self, profile: dict) -> None:
        self.p = normalize(profile)

    def reset(self, lin: float = 0.0, ang: float = 0.0) -> None:
        self.v, self.w, self.phase, self.t = float(lin), float(ang), None, 0.0

    # ------------------------------------------------------------------
    def _lin(self, target: float, dt: float, precise: bool) -> float:
        p, v = self.p, self.v
        goal = 0.0 if v * target < 0.0 else target            # đổi chiều: về 0 trước
        need = goal - v
        if abs(need) < 1e-9:
            if goal == target:
                self.phase, self.t = None, 0.0
            return goal
        want = "acc" if abs(goal) > abs(v) else "dec"
        if want != self.phase and (self.phase is None or abs(need) > DEADBAND):
            self.phase, self.t = want, 0.0
        if self.phase == "acc":
            a_max, c, T = p["accel_mps2"], p["accel_coef"], p["accel_ramp_s"]
        else:
            a_max, c, T = p["decel_mps2"], p["decel_coef"], p["decel_ramp_s"]
        if a_max <= 0:                                         # trục này không định hình
            self.phase, self.t = None, 0.0
            return goal
        a = accel_at(a_max, 0.0 if precise else c, T, self.t)
        self.t += dt
        step = a * dt
        nv = v + max(-step, min(step, need))
        if abs(goal - nv) < 1e-9 and goal == target:
            self.phase, self.t = None, 0.0
        return nv

    def _ang(self, target: float, dt: float) -> float:
        al = self.p["angular_accel_rps2"]
        if al <= 0:
            return target
        goal = 0.0 if self.w * target < 0.0 else target
        step = al * dt
        return self.w + max(-step, min(step, goal - self.w))

    def step(self, target_lin: float, target_ang: float, dt: float, precise: bool = False) -> tuple[float, float]:
        dt = max(0.0, min(0.2, float(dt)))                    # chặn dt bất thường (timer trễ)
        self.v = self._lin(float(target_lin), dt, precise)
        self.w = self._ang(float(target_ang), dt)
        return self.v, self.w

    def sync(self, out_lin: float, out_ang: float) -> None:
        """Gọi sau các cổng an toàn với tốc độ ĐÃ GỬI. An toàn giảm tốc -> shaper đi theo, pha tăng tốc bắt đầu lại."""
        if abs(out_lin) < abs(self.v) - 1e-6 or out_lin * self.v < 0:
            self.v, self.phase, self.t = float(out_lin), None, 0.0
        if abs(out_ang) < abs(self.w) - 1e-6 or out_ang * self.w < 0:
            self.w = float(out_ang)

    def info(self) -> dict:
        return {"profile": self.p["name"], "active": self.active, "phase": self.phase,
                "v": round(self.v, 3), "w": round(self.w, 3)}


def load_active(path: str) -> dict | None:
    """Đọc ~/.agv_hmi/motion_profile.json do HMI ghi: {"active": id, "profiles": [{"id":..., ...}]} hoặc 1 hồ sơ.
    Không có / hỏng -> None (không định hình, giữ hành vi cũ)."""
    import json
    import os
    try:
        with open(os.path.expanduser(path), encoding="utf-8") as fh:
            d = json.load(fh)
    except (OSError, ValueError):
        return None
    if isinstance(d, dict) and isinstance(d.get("profiles"), list):
        for p in d["profiles"]:
            if isinstance(p, dict) and p.get("id") == d.get("active"):
                return normalize(p)
        return None
    return normalize(d) if isinstance(d, dict) else None
