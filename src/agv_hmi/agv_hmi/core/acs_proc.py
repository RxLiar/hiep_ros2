"""acs_proc.py (5.5.3) — HMI tự mở chương trình nối ACS (agv_comm_mqtt/mqtt_bridge_node) khi chưa ai mở.

Trước đây chỉ robot_edge_bringup mở nó, nên mở xe bằng Gazebo + HMI thì điền địa chỉ ACS đúng vẫn báo "Chưa bật".
Chỉ mở khi công tắc "Nối tới ACS" đang bật: xe không dùng ACS thì không gõ cửa địa chỉ lạ.
"""
from __future__ import annotations

import importlib.util
import os
import re

from agv_hmi.core import node_params as NP
from agv_hmi.core import prefs
from agv_hmi.core.battery_proc import BatteryProgram

DEFAULT_ID = "TBD_AMR_01_RSA"           # mặc định của mqtt_bridge.launch.py


def params_file() -> str:
    try:
        from ament_index_python.packages import get_package_share_directory
        p = os.path.join(get_package_share_directory("agv_comm_mqtt"), "config", "mqtt_bridge.yaml")
    except Exception:
        return ""
    return p if os.path.exists(p) else ""


def enabled() -> bool:
    """Chưa đụng công tắc: coi là bật khi đã từng lưu địa chỉ ACS trên máy này."""
    v = prefs.get("acs_on")
    return bool(NP.overrides(NP.MQTT).get("broker_host")) if v is None else bool(v)


def robot_id() -> str:
    from agv_hmi.core.speed_config import config_robot_id
    r = str(config_robot_id() or "").strip()
    return r if re.fullmatch(r"[A-Za-z0-9_-]{2,40}", r) else DEFAULT_ID


class AcsProgram(BatteryProgram):
    MODULE, CHILD = "agv_comm_mqtt.mqtt_bridge_node", "AGV_ACS_CHILD"

    def __init__(self, params=params_file, log="~/.agv_hmi/logs/acs.log", on=enabled, **kw):
        super().__init__(params=params, log=log, **kw)
        self._is_on = on

    def _args(self, cfg: str) -> list:
        # sau cùng thắng: yaml gốc, rồi giá trị đã lưu trong Cài đặt, rồi mã xe
        saved = ["--params-file", NP.FILE] if os.path.isfile(NP.FILE) else []
        return ["--params-file", cfg, *saved, "-p", f"robot_id:={robot_id()}"]

    def want(self):
        """Vừa lưu hoặc vừa bật công tắc: mở ngay, không chờ."""
        self._next = min(self._next, self._clock() + 0.5)

    def tick(self):
        if not self._is_on():
            if self.proc is not None:
                self._kill()
            self.problem = ""
            return
        try:
            paho = self._find("paho.mqtt.client") is not None
        except ModuleNotFoundError:
            paho = False
        if not paho and self.proc is None:
            self.problem = "paho"; return
        super().tick()


def note(on: bool, problem: str, state: str | None, reason: str, executive: bool, modes: bool) -> tuple[str, str, str, str]:
    """(nhãn, màu nhãn, câu giải thích, màu câu) cho mục ACS trong Cài đặt. state: online | lost | None (chưa có chương trình nối)."""
    from agv_hmi.ui.i18n import T
    if state == "online":
        if not (executive and modes):
            return T("Đã kết nối"), "ok", T("ACS đã thấy xe. Chưa nhận việc từ ACS được vì phần mềm xe (agv_executive, mode_manager) chưa chạy."), "warn"
        return T("Đã kết nối"), "ok", "", "mut"
    if state == "lost":
        why = {"hb_timeout": T("Tới được máy ACS nhưng ACS không trả lời. Kiểm tra máy chủ ACS đang chạy."), "hb_missing": T("Tới được máy ACS nhưng ACS không trả lời. Kiểm tra máy chủ ACS đang chạy.")}
        return T("Mất kết nối"), "stop", why.get(reason, T("Chưa nối được tới ACS, xe tự thử lại. Bấm Kiểm tra để biết lý do.")), "stop"
    if not on:
        return T("Chưa bật"), "off", "", "mut"
    bad = {"missing": T("Chưa build gói agv_comm_mqtt."), "paho": T("Thiếu thư viện MQTT. Chạy: sudo apt install python3-paho-mqtt"), "crash": T("Chương trình nối ACS bị dừng. Xem ~/.agv_hmi/logs/acs.log")}.get(problem)
    return (T("Lỗi"), "stop", bad, "stop") if bad else (T("Đang nối"), "info", "", "mut")
