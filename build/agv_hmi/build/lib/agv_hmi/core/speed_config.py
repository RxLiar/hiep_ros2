"""speed_config.py (4.24.2) — tốc độ chạy của robot chỉnh trên HMI: lưu, giới hạn, và kế hoạch đặt tham số Nav2.
Không phụ thuộc Qt/ROS (test được).

Lưu ở ``~/.agv_hmi/speed_config.json`` (file riêng, không nằm trong robot_profile.json để trang Robot & An toàn
không ghi đè khi lưu hồ sơ của nó):

  {"version": 1, "max_linear_mps": 0.6, "max_reverse_mps": 0.3, "max_angular_rps": 0.8, "rotate_angular_rps": 0.5,
   "saved_at": "...", "auto_apply": true}

Chưa có file = "chưa cấu hình": HMI KHÔNG đẩy gì vào Nav2, xe chạy theo yaml như trước 4.24.2.

Tham số Nav2 được đặt (bộ điều khiển hiện dùng: Regulated Pure Pursuit, xem navigation_diff.yaml):
  controller_server   FollowPath.desired_linear_vel           = max_linear_mps
                      FollowPath.rotate_to_heading_angular_vel = rotate_angular_rps
  velocity_smoother   max_velocity = [max_linear_mps, 0, max_angular_rps]      (trần cứng cho lệnh Nav2)
                      min_velocity = [-max_reverse_mps, 0, -max_angular_rps]
  4.26.1 (gia tốc, chỉnh ở trang Cài đặt):
  velocity_smoother   max_accel = [accel_mps2, 0, angular_accel_rps2]
                      max_decel = [-decel_mps2, 0, -angular_accel_rps2]
  (Nav2 Jazzy cho đổi 4 tham số mảng này khi node đang ACTIVE; mảng phải đủ 3 phần tử, accel >= 0, decel <= 0.)
  Trần = motion.max_acceleration_mps2 / max_deceleration_mps2 / max_angular_acceleration_rps2 của agv_config.
  File 4.24.2 cũ (chưa có 3 trường này) vẫn đọc được: lấy đúng giá trị yaml (0.3 / 0.3 / 1.0).
"""
from __future__ import annotations

import json
import os
import time
from agv_hmi.ui.i18n import T  # 4.26: chuỗi tiếng Việt -> bản dịch theo câu gốc

SPEED_FILE = os.path.expanduser("~/.agv_hmi/speed_config.json")

FIELDS = ("max_linear_mps", "max_reverse_mps", "max_angular_rps", "rotate_angular_rps")
ACCEL_FIELDS = ("accel_mps2", "decel_mps2", "angular_accel_rps2")          # 4.26.1
ALL_FIELDS = FIELDS + ACCEL_FIELDS
# giới hạn dự phòng khi không đọc được agv_config. Tốc độ THỰC do safety_monitor (speed_guard) giới hạn.
FALLBACK_LIMITS = {"max_linear_mps": 2.0, "max_reverse_mps": 0.5, "max_angular_rps": 0.8,   # 4.25: = model tbd_amra
                   "accel_mps2": 0.3, "decel_mps2": 0.3, "angular_accel_rps2": 1.0}
LOWER = {"max_linear_mps": 0.05, "max_reverse_mps": 0.0, "max_angular_rps": 0.05, "rotate_angular_rps": 0.05,
         "accel_mps2": 0.05, "decel_mps2": 0.05, "angular_accel_rps2": 0.1}
# giá trị khởi tạo ô nhập khi chưa cấu hình = đúng các giá trị trong navigation_diff.yaml
YAML_DEFAULTS = {"max_linear_mps": 0.8, "max_reverse_mps": 0.3, "max_angular_rps": 0.8, "rotate_angular_rps": 0.6,
                 "accel_mps2": 0.3, "decel_mps2": 0.3, "angular_accel_rps2": 1.0}

CONTROLLER_NODE = "/controller_server"
SMOOTHER_NODE = "/velocity_smoother"


def _f(v, d):
    try:
        x = float(v)
        return d if x != x else x
    except (TypeError, ValueError):
        return d


def config_robot_id() -> str | None:
    """Tên robot trong agv_config (robots/<id>.yaml): $AGV_CONFIG_ROBOT > ~/.agv_hmi/config.json "config_robot_id"
    > "robot_id" (mã fleet). Không có file robots/<id>.yaml thì dùng giới hạn dự phòng."""
    rid = os.environ.get("AGV_CONFIG_ROBOT", "").strip()
    if rid:
        return rid
    try:
        with open(os.path.expanduser("~/.agv_hmi/config.json"), encoding="utf-8") as fh:
            c = json.load(fh)
        return str(c.get("config_robot_id") or c.get("robot_id") or "").strip() or None
    except (OSError, ValueError, AttributeError):
        return None


def limits_from_agv_config(robot_id: str | None) -> tuple[dict, str]:
    """Giới hạn cứng từ agv_config (motion.*) của robot. Trả (limits, nguồn)."""
    if robot_id:
        try:
            from agv_config import loader
            m = loader.resolve(robot_id).data["motion"]
            return ({"max_linear_mps": float(m["max_linear_velocity_mps"]),
                     "max_reverse_mps": float(m["max_reverse_velocity_mps"]),
                     "max_angular_rps": float(m["max_angular_velocity_rps"]),
                     "accel_mps2": float(m["max_acceleration_mps2"]),
                     "decel_mps2": float(m["max_deceleration_mps2"]),
                     "angular_accel_rps2": float(m.get("max_angular_acceleration_rps2") or 1.0)},
                    f"agv_config ({robot_id})")
        except Exception:
            pass
    return dict(FALLBACK_LIMITS), T("mặc định HMI (không đọc được agv_config)")


def normalize(cfg, limits: dict | None = None) -> tuple[dict, list[str]]:
    """Kẹp các giá trị vào [LOWER, limits]; quay tại chỗ không vượt quay tối đa. Trả (cfg, ghi chú đã kẹp)."""
    lim = dict(FALLBACK_LIMITS, **(limits or {}))
    lim["rotate_angular_rps"] = lim["max_angular_rps"]
    src = cfg if isinstance(cfg, dict) else {}
    out, notes = {}, []
    for k in ALL_FIELDS:
        v = _f(src.get(k), min(YAML_DEFAULTS[k], lim[k]))
        hi = lim[k] if k != "rotate_angular_rps" else min(lim[k], out.get("max_angular_rps", lim[k]))
        c = max(LOWER[k], min(hi, v))
        if abs(c - v) > 1e-9:
            notes.append(T("{} {:.2f} -> {:.2f} (giới hạn {:.2f}..{:.2f})", k, v, c, LOWER[k], hi))
        out[k] = round(c, 3)
    out["auto_apply"] = bool(src.get("auto_apply", True))
    return out, notes


def load(path: str | None = None) -> dict | None:
    """None = chưa cấu hình (chưa từng bấm Áp dụng & lưu)."""
    path = path or SPEED_FILE
    try:
        with open(path, encoding="utf-8") as fh:
            d = json.load(fh)
        return d if isinstance(d, dict) else None
    except (OSError, ValueError):
        return None


def save(cfg: dict, path: str | None = None) -> None:
    path = path or SPEED_FILE
    os.makedirs(os.path.dirname(path), exist_ok=True)
    data = {"version": 1, **{k: cfg[k] for k in ALL_FIELDS if k in cfg}, "auto_apply": bool(cfg.get("auto_apply", True)),
            "saved_at": time.strftime("%Y-%m-%dT%H:%M:%S")}
    tmp = path + ".tmp"
    with open(tmp, "w", encoding="utf-8") as fh:
        json.dump(data, fh, ensure_ascii=False, indent=1)
    os.replace(tmp, path)


def nav2_plan(cfg: dict) -> dict:
    """{node: [(tên tham số, giá trị)]} — đúng kiểu ROS (double / double[])."""
    lin, rev, ang, rot = (float(cfg[k]) for k in FIELDS)
    acc, dec, alpha = (float(cfg.get(k, YAML_DEFAULTS[k])) for k in ACCEL_FIELDS)
    return {
        CONTROLLER_NODE: [("FollowPath.desired_linear_vel", lin),
                          ("FollowPath.rotate_to_heading_angular_vel", rot)],
        SMOOTHER_NODE: [("max_velocity", [lin, 0.0, ang]),
                        ("min_velocity", [-rev, 0.0, -ang]),
                        ("max_accel", [acc, 0.0, alpha]),             # 4.26.1
                        ("max_decel", [-dec, 0.0, -alpha])],
    }


def accel_warnings(cfg: dict, guard: dict | None = None) -> list[str]:
    """4.26.1 — cảnh báo (không chặn) cho phần gia tốc.
    guard = robot_profile speed_guard ({"decel_mps2": giảm tốc hãm ĐO được, ...})."""
    out = []
    dec, acc = float(cfg["decel_mps2"]), float(cfg["accel_mps2"])
    a_guard = _f((guard or {}).get("decel_mps2"), 0.0)
    if a_guard > 0 and dec > a_guard + 1e-6:
        out.append(T("Giảm tốc {:.2f} m/s² lớn hơn giảm tốc hãm đo được {:.2f} m/s² (lớp an toàn) — "
                     "xe không hãm nhanh được như lệnh, sẽ trôi quá điểm dừng.", dec, a_guard))
    v = float(cfg["max_linear_mps"])
    if acc > 0 and v / acc > 6.0:
        out.append(T("Từ 0 lên {:.2f} m/s mất {:.1f} s ({:.1f} m) — đoạn ngắn giữa hai điểm sẽ không đạt tốc độ tối đa.",
                     v, v / acc, v * v / (2 * acc)))
    return out


def ramp(current: float, target: float, accel: float, decel: float, dt: float) -> float:
    """Một bước dốc vận tốc (giống velocity_smoother): tăng độ lớn cùng chiều -> accel, còn lại -> decel."""
    if accel <= 0 or decel <= 0 or dt <= 0:
        return target
    if current * target < 0.0:                  # đổi chiều: hãm về 0 trước (theo decel), bước sau mới tăng
        step = decel * dt
        return 0.0 if abs(current) <= step else current - step * (1 if current > 0 else -1)
    speeding_up = abs(target) >= abs(current)
    step = (accel if speeding_up else decel) * dt
    if abs(target - current) <= step:
        return target
    return current + step if target > current else current - step


def stop_zone_warning(cfg: dict, profile: dict | None, decel_mps2: float = 0.3, reaction_s: float = 0.3) -> str:
    """Cảnh báo (không chặn) khi vùng CHẬM phía trước/sau của hồ sơ an toàn ngắn hơn quãng cần để hãm từ tốc độ
    tối đa xuống tốc độ chậm — cùng công thức agv_config/derive.py."""
    if not profile:
        return ""
    vs = _f(profile.get("slow_linear_mps"), 0.15)
    stop, slow = profile.get("stop") or {}, profile.get("slow") or {}
    msgs = []
    for side, v in (("front", cfg["max_linear_mps"]), ("rear", cfg["max_reverse_mps"])):
        if v <= vs:
            continue
        need = _f(stop.get(side), 0.25) + max(0.0, (v * v - vs * vs) / (2.0 * decel_mps2)) + v * reaction_s
        have = _f(slow.get(side), 1.0)
        if need > have + 1e-6:
            msgs.append(T("vùng chậm {} {:.2f} m < {:.2f} m cần để hãm từ {:.2f} m/s (giảm tốc {} m/s²)", 'trước' if side == 'front' else 'sau', have, need, v, decel_mps2))
    return "; ".join(msgs)


class ApplyTracker:
    """Gom kết quả đặt tham số theo node. on_result(node, ok, reason). summary() -> (trạng thái, chữ)."""

    def __init__(self, nodes):
        self.pending = set(nodes)
        self.results: dict[str, tuple[bool, str]] = {}

    def on_result(self, node: str, ok: bool, reason: str = ""):
        self.pending.discard(node)
        self.results[node] = (bool(ok), reason)

    @property
    def done(self) -> bool:
        return not self.pending

    def summary(self) -> tuple[str, str]:
        if self.pending:
            return "pending", T("Đang gửi tới ") + ", ".join(sorted(self.pending)) + "…"
        bad = {n: r for n, (ok, r) in self.results.items() if not ok}
        if not bad:
            return "ok", T("Nav2 đã nhận: ") + ", ".join(sorted(self.results))
        txt = "; ".join(f"{n}: {r or T('lỗi')}" for n, r in sorted(bad.items()))
        return ("partial" if len(bad) < len(self.results) else "failed"), txt
