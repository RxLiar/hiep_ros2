"""health_model.py - one place that knows whether the robot is ready to run.

The MainWindow feeds it from the existing ROS signals; the pre-flight dialog,
dashboard and alarm rules only read from it.
"""
from __future__ import annotations

import json
import time
from dataclasses import dataclass, field
from agv_hmi.ui.i18n import T  # 4.26: chuỗi tiếng Việt -> bản dịch theo câu gốc


@dataclass
class Check:
    key: str
    label_key: str          # i18n key
    ok: bool
    detail: str = ""
    blocking: bool = True   # False = warning only


class HealthModel:
    def __init__(self):
        self.rates: dict[str, float] = {}          # topic -> Hz
        self.plc_online: bool | None = None
        self._plc_t = 0.0
        self.plc_ever = False
        self.driver_ever = False
        self.estop: bool = False
        self.driver: dict = {}
        self._driver_t = 0.0
        self.battery_pct: int | None = None
        self.amcl_sigma_m: float | None = None     # sqrt(max(var_x, var_y))
        self.pose_seen_t = 0.0
        self.ros_online: bool = False
        self.safety_state: str | None = None
        self._safety_t = 0.0
        self.safety_ever = False
        # 4.25
        self.loc_quality: dict | None = None        # /localization/quality
        self._loc_q_t = 0.0
        self.nav2_ready: bool | None = None         # None = chưa biết (không kiểm)
        self.speed_note: str = ""                   # cảnh báo tốc độ đặt > trần an toàn (không chặn)

    # -- feeders --------------------------------------------------------------
    def set_driver_payload(self, payload: str):
        try:
            d = json.loads(payload or "{}")
            if isinstance(d, dict):
                self.driver = d
                self._driver_t = time.monotonic()
                self.driver_ever = True
        except ValueError:
            pass

    def set_plc(self, online: bool):
        self.plc_online = bool(online)
        self.plc_ever = True
        self._plc_t = time.monotonic()

    def plc_alive(self) -> bool:
        return self.plc_online is True and time.monotonic() - self._plc_t < 5.0

    def driver_fresh(self) -> bool:
        return time.monotonic() - self._driver_t < 3.0

    def set_safety(self, state: str):
        self.safety_state = state
        self._safety_t = time.monotonic()
        self.safety_ever = True

    def safety_fresh(self) -> bool:
        return time.monotonic() - self._safety_t < 3.0

    def set_amcl_cov(self, sigma_m: float):
        self.amcl_sigma_m = sigma_m
        self.pose_seen_t = time.monotonic()

    def set_loc_quality(self, payload: str):
        try:
            d = json.loads(payload or "{}")
        except ValueError:
            return
        if isinstance(d, dict) and d.get("state"):
            self.loc_quality, self._loc_q_t = d, time.monotonic()

    def loc_quality_state(self) -> str | None:
        """ok|degraded|lost|unknown; None = chưa có node giám sát định vị (bản cũ)."""
        if self.loc_quality is None:
            return None
        return self.loc_quality["state"] if time.monotonic() - self._loc_q_t < 5.0 else "unknown"

    # -- evaluation -----------------------------------------------------------
    def checks(self, min_scan_hz: float = 3.0, max_sigma_m: float = 0.35,
               min_battery_pct: int = 15) -> list[Check]:
        out: list[Check] = []
        out.append(Check("ros", "pf_ros", self.ros_online))
        scan = self.rates.get("/scan", 0.0)
        out.append(Check("lidar", "pf_lidar", scan >= min_scan_hz, f"{scan:.1f} Hz"))
        # PLC / e-stop and the KEYA driver only count once they have been seen,
        # so the ESP32 test model (no PLC, no KEYA) is not blocked by them.
        if self.plc_ever:
            out.append(Check("estop", "pf_estop", self.plc_alive() and not self.estop,
                             "E-STOP" if self.estop else ("" if self.plc_alive() else "PLC offline")))
        if self.driver_ever:
            if self.driver_fresh():
                d = self.driver
                fault = [int(x) for x in (d.get("fault") or [0, 0])]
                out.append(Check("driver", "pf_driver", bool(d.get("online")) and not any(fault),
                                 "" if d.get("online") else "offline"))
                if "armed" in d:                                          # 4.25: motor đã bật
                    out.append(Check("motor", "pf_motor", bool(d.get("armed")), "" if d.get("armed") else "OFF"))
            else:
                out.append(Check("driver", "pf_driver", False, "no /keya_driver_status"))
        if self.safety_ever:
            ok = self.safety_fresh() and self.safety_state != "no_scan"
            out.append(Check("safety", "pf_safety", ok, "" if ok else ("no_scan" if self.safety_fresh() else "no /safety_state")))
        sig = self.amcl_sigma_m
        # 5.0: xe đứng yên thì AMCL không phát tin mới; localization_monitor còn chấm điểm thì độ bất định cuối vẫn dùng được
        fresh = time.monotonic() - self.pose_seen_t < 5.0 or (sig is not None and self.loc_quality_state() in ("ok", "degraded"))
        out.append(Check("loc", "pf_loc", fresh and sig is not None and sig <= max_sigma_m,
                         "no pose" if not fresh or sig is None else f"σ={sig:.2f} m"))
        lq = self.loc_quality_state()                                      # 4.25
        if lq is not None:
            q = self.loc_quality or {}
            det = T("{} (khớp map {}, σ {})", lq, q.get('match'), q.get('cov_m')) + (f" — {q['reason']}" if q.get("reason") else "")
            out.append(Check("loc_q", "pf_loc_q", lq == "ok", det, blocking=lq != "degraded"))
        if self.nav2_ready is not None:
            out.append(Check("nav2", "pf_nav2", bool(self.nav2_ready), "" if self.nav2_ready else "controller_server"))
        if self.speed_note:
            out.append(Check("speed", "pf_speed", False, self.speed_note, blocking=False))
        if self.battery_pct is not None:
            out.append(Check("battery", "pf_battery", self.battery_pct >= min_battery_pct,
                             f"{self.battery_pct}%", blocking=False))
        return out
