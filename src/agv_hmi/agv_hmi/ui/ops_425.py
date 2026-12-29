"""ops_425.py (4.25) — phần vận hành an toàn của HMI, gắn vào MainWindow bằng vài móc nhỏ:

- chất lượng định vị (/localization/quality) -> HealthModel + cảnh báo;
- nhớ vị trí cuối khi định vị TỐT; sau khi khởi động, nếu AMCL chưa có vị trí thì HỎI người vận hành
  có đặt lại vị trí cũ không (không tự đặt: xe có thể đã bị đẩy đi khi tắt máy);
- Nav2 sẵn sàng + tốc độ đặt so với trần an toàn -> HealthModel (kiểm tra trước khi chạy);
- kiểm tra route với model xe.
"""
from __future__ import annotations

import math
import time

from PyQt6.QtCore import QObject, QTimer
from PyQt6.QtWidgets import QMessageBox

from agv_hmi.core import pose_memory as PM
from agv_hmi.core import robot_profile as RP
from agv_hmi.core import route_checks as RC
from agv_hmi.core import speed_config as SC
from agv_hmi.ui.i18n import T  # 4.26: chuỗi tiếng Việt -> bản dịch theo câu gốc


class Ops425(QObject):
    def __init__(self, win, memory: PM.PoseMemory | None = None, prompt=None):
        super().__init__(win)
        self.win = win
        self.mem = memory or PM.PoseMemory()
        self._prompt = prompt or self._ask_restore         # thay được khi test
        self._t0 = time.monotonic()
        self._pose_t = 0.0
        self._asked = False
        self._loc_prev = None
        self.mapping_active = False       # 4.26.1: đang SLAM -> không ghi vị trí (khung map SLAM khác map chạy)
        self.timer = QTimer(self)
        self.timer.setInterval(2000)
        self.timer.timeout.connect(self.tick)
        self.timer.start()

    # ------------------------------------------------------------------ đầu vào
    def _map_id(self) -> str:
        try:
            return self.win._active_map_path()                 # 5.5.5: bản đồ xe đang chạy, không phải bản đồ đang xem
        except Exception:
            return ""

    def _loc_good(self) -> bool:
        h = self.win.health
        st = h.loc_quality_state()
        if st is not None:
            return st == "ok"
        return h.amcl_sigma_m is not None and h.amcl_sigma_m <= 0.20      # chưa có node giám sát: dùng σ AMCL

    def reset_session(self):
        """4.26.1: Nav2 vừa được HMI khởi động lại -> AMCL chưa có vị trí: cho phép hỏi khôi phục lần nữa."""
        self._asked = False
        self._pose_t = 0.0
        self._t0 = time.monotonic()

    def on_pose(self, x: float, y: float, yaw: float):
        self._pose_t = time.monotonic()
        if self.mapping_active:
            return
        try:
            self.mem.update(x, y, yaw, self._map_id(), self._loc_good())
        except OSError:
            pass

    def on_loc_quality(self, payload: str):
        h = self.win.health
        h.set_loc_quality(payload)
        st = h.loc_quality_state()
        al = getattr(self.win, "alarms", None)
        if al is not None and st != self._loc_prev:
            al.set_condition("loc.lost", st == "lost", "error",
                             T("Mất định vị: nhiệm vụ tự tạm dừng. Đặt lại vị trí rồi Tiếp tục."), "Localization")
            al.set_condition("loc.degraded", st == "degraded", "warn",
                             T("Định vị kém: xe tự giảm tốc."), "Localization")
        self._loc_prev = st

    # ------------------------------------------------------------------ định kỳ
    def tick(self):
        h = self.win.health
        ctl = None
        try:
            from agv_hmi.ui.speed_control import SpeedController
            ctl = SpeedController.instance()
        except Exception:
            pass
        ros = getattr(ctl, "_ros", None)
        if ros is not None and hasattr(ros, "node_params_ready"):
            h.nav2_ready = bool(ros.node_params_ready(SC.CONTROLLER_NODE))
        h.speed_note = self.speed_note(ctl)
        self.maybe_offer_restore()

    def speed_note(self, ctl=None) -> str:
        try:
            prof = self.win._safety.active_profile()
        except Exception:
            return ""
        ceil = RP.guard_ceiling(prof)
        if ctl is None or not getattr(ctl, "configured", False) or not math.isfinite(ceil):
            return ""
        v = ctl.cfg["max_linear_mps"]
        if v > ceil + 0.01:
            g = RP.normalize_guard(prof.get("speed_guard"))
            return (T("đặt {:.2f} m/s nhưng an toàn chỉ cho ≤ {:.2f} m/s (giảm tốc {} m/s², tầm {} m) — xe tự giới hạn", v, ceil, g['decel_mps2'], g['range_m']))
        return ""

    def maybe_offer_restore(self, now: float | None = None):
        """Hỏi MỘT lần mỗi phiên: Nav2 đã chạy, chưa có vị trí AMCL nào sau khi mở HMI, có vị trí cũ hợp lệ."""
        now = time.monotonic() if now is None else now
        h = self.win.health
        if self._asked or not h.nav2_ready or self._pose_t > 0 or now - self._t0 < 6.0:
            return
        cand = self.mem.candidate(self._map_id())
        if cand is None:
            return
        self._asked = True
        if self._prompt(cand):
            self.win.pose_estimate_signal.emit(float(cand["x"]), float(cand["y"]), float(cand["yaw"]))
            try:
                self.win._toasts.show_toast(T("Đã gửi vị trí cũ cho AMCL — kiểm tra robot trên map khớp với thực tế."),
                                            "info", 6000)
            except Exception:
                pass

    def _ask_restore(self, cand: dict) -> bool:
        age_min = max(0, int((time.time() - float(cand.get("t", 0))) / 60))
        txt = (T("Vị trí cuối của xe: x={:.2f}, y={:.2f}, hướng {:.0f}°\n(lưu {} phút trước, map {}).\n\nXe VẪN ĐỨNG ĐÚNG chỗ đó (không bị đẩy/kéo khi tắt máy)?\nCó = gửi vị trí này cho AMCL.  Không = tự đặt vị trí trên map (Pose Estimate).", cand['x'], cand['y'], math.degrees(cand['yaw']), age_min, cand.get('map') or '?'))
        ans = QMessageBox.question(self.win, T("Khôi phục vị trí"), txt,
                                   QMessageBox.StandardButton.Yes | QMessageBox.StandardButton.No,
                                   QMessageBox.StandardButton.No)
        return ans == QMessageBox.StandardButton.Yes

    # ------------------------------------------------------------------ route
    def route_issues(self, wps: list) -> list[str]:
        try:
            prof = self.win._safety.active_profile()
        except Exception:
            return []
        return RC.transfer_issues(wps, prof)
