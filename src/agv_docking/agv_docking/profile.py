"""Hồ sơ docking (4.23). Một robot/trạm khác chỉ cần hồ sơ khác — KHÔNG phải sửa chương trình.

Robot hiện tại (BUSAN_AMR, vi sai, 1.8 x 0.7 m): băng tải chuyển hàng NGANG LƯNG robot -> robot đỗ SONG SONG với
băng tải, LÙI vào vị trí. Sai số yêu cầu 2 cm / 0.5°.

Quy ước toạ độ (REP-103): base_footprint x tiến, y sang TRÁI, góc dương = quay TRÁI (ngược chiều kim đồng hồ).
"""
from __future__ import annotations

import math
from dataclasses import asdict, dataclass, field, fields
from typing import Any


OFFSET_LIMITS = {"offset_long_m": 0.10, "offset_lat_m": 0.05, "offset_yaw_deg": 3.0}   # 4.27.0


@dataclass
class DockProfile:
    # --- hình học ---
    side: str = "left"                 # băng tải nằm phía nào của robot: left | right | front | rear (4.24.1)
    approach: str = "reverse"          # robot đi vào vị trí bằng: reverse (lùi) | forward (tiến)
    approach_dist_m: float = 1.0       # quãng đi từ điểm chờ (điểm HMI) tới vị trí nhận hàng
    # đích đo bằng lidar (dạy bằng lệnh "teach" khi robot đã đứng đúng chỗ; None = không dùng mặt băng tải)
    target_lateral_m: float | None = None   # khoảng cách tâm robot -> mặt băng tải (vuông góc)
    target_angle_rad: float = 0.0           # góc robot so với mặt băng tải khi đúng chỗ
    target_reflector_x_m: float | None = None  # toạ độ x (khung robot) của tấm phản quang khi đúng chỗ
    # front/rear (đâm thẳng đầu/đuôi vào băng tải): target_lateral_m = khoảng cách tâm robot -> mặt băng tải phía trước/sau,
    # target_center_m = vị trí giữa mặt băng tải theo phương ngang (y khung robot) khi đúng chỗ
    target_center_m: float | None = None
    face_half_width_m: float = 0.6      # front/rear: chỉ lấy điểm có |y| <= giá trị này (bề rộng băng tải / 2 + dư)
    # --- vùng nhìn mặt băng tải (khung robot) ---
    roi_x_m: tuple[float, float] = (-1.2, 1.2)
    roi_lateral_m: tuple[float, float] = (0.30, 1.20)  # |y| trong khoảng này, phía ``side``
    min_points: int = 25
    max_fit_rms_m: float = 0.015
    reflector_intensity_min: float = -1.0   # < 0: không dùng phản quang (Richbeam L1 có cường độ — chỉnh khi thử)
    # --- điều khiển ---
    v_max: float = 0.10
    v_min: float = 0.02
    w_max: float = 0.25
    k_v: float = 0.6                   # v = k_v * quãng còn lại
    k_lat: float = 1.2                 # sửa lệch ngang
    k_yaw: float = 2.0
    max_heading_corr_rad: float = math.radians(8.0)
    # --- chấp nhận ---
    tol_lateral_m: float = 0.02
    tol_long_m: float = 0.02
    tol_yaw_rad: float = math.radians(0.5)
    settle_s: float = 0.8                   # 4.32 (cũ 0,5): bỏ 0,3 s đầu cho xe dừng hẳn, phần còn lại lấy trung bình các lần quét
    # --- 4.27.0: bù sai số (chỉnh tinh sau khi dạy, không cần dạy lại). Áp vào ĐÍCH, cả lúc vào lẫn lúc kiểm tra ---
    offset_long_m: float = 0.0     # + = đi vào SÂU hơn theo hướng vào (tiến: xa hơn về trước; lùi: xa hơn về sau)
    offset_lat_m: float = 0.0      # bên hông: + = SÁT băng tải hơn · đầu/đuôi: + = lệch sang TRÁI robot
    offset_yaw_deg: float = 0.0    # + = robot quay TRÁI thêm (ngược chiều kim đồng hồ)
    max_retries: int = 2
    # --- an toàn / điều kiện ---
    require_ready: bool = True         # chờ băng tải báo sẵn sàng (PIO HO_AVBL) trước khi lùi vào
    ready_timeout_s: float = 30.0
    timeout_s: float = 90.0
    clear_path_m: float = 0.25         # vật cản trong hành lang phía trước hướng đi (trừ phía băng tải) -> tạm dừng
    obstacle_timeout_s: float = 20.0
    allow_blind: bool = False          # True: không thấy mặt băng tải vẫn đi theo odom (chỉ để mô phỏng / thử)
    extra: dict = field(default_factory=dict)

    @property
    def side_sign(self) -> int:
        return 1 if self.side in ("left", "front") else -1

    @property
    def is_end(self) -> bool:
        """Đâm thẳng đầu/đuôi vào băng tải (không phải đỗ song song)."""
        return self.side in ("front", "rear")

    @property
    def dir_sign(self) -> int:
        return -1 if self.approach == "reverse" else 1

    def validate(self) -> list[str]:
        e = []
        if self.side not in ("left", "right", "front", "rear"):
            e.append("side phải là left|right|front|rear")
        if self.side == "front" and self.approach != "forward":
            e.append("băng tải phía đầu xe: approach phải là forward")
        if self.side == "rear" and self.approach != "reverse":
            e.append("băng tải phía đuôi xe: approach phải là reverse")
        if self.approach not in ("reverse", "forward"):
            e.append("approach phải là reverse|forward")
        if not 0.1 <= self.approach_dist_m <= 5.0:
            e.append("approach_dist_m 0.1..5 m")
        if not 0.0 < self.v_max <= 0.3:
            e.append("v_max 0..0.3 m/s khi docking")
        if abs(self.offset_long_m) > OFFSET_LIMITS["offset_long_m"]:
            e.append(f"offset_long_m trong ±{OFFSET_LIMITS['offset_long_m']} m")
        if abs(self.offset_lat_m) > OFFSET_LIMITS["offset_lat_m"]:
            e.append(f"offset_lat_m trong ±{OFFSET_LIMITS['offset_lat_m']} m")
        if abs(self.offset_yaw_deg) > OFFSET_LIMITS["offset_yaw_deg"]:
            e.append(f"offset_yaw_deg trong ±{OFFSET_LIMITS['offset_yaw_deg']}°")
        return e

    def to_dict(self) -> dict[str, Any]:
        d = asdict(self)
        d["roi_x_m"], d["roi_lateral_m"] = list(self.roi_x_m), list(self.roi_lateral_m)
        return d

    @classmethod
    def from_dict(cls, d: dict | None, base: "DockProfile | None" = None) -> "DockProfile":
        p = cls(**(base.to_dict() if base else {})) if base else cls()
        names = {f.name for f in fields(cls)}
        for k, v in (d or {}).items():
            if k not in names:
                p.extra[k] = v
                continue
            if k in ("roi_x_m", "roi_lateral_m"):
                v = (float(v[0]), float(v[1]))
            elif k in ("side", "approach"):
                v = str(v)
            elif k in ("require_ready", "allow_blind"):
                v = bool(v)
            elif k in ("min_points", "max_retries"):
                v = int(v)
            elif k == "extra":
                continue
            elif v is not None:
                v = float(v)
            setattr(p, k, v)
        return p
