"""speed_control.py (4.24.2) — bộ điều khiển tốc độ DÙNG CHUNG cho mọi panel tốc độ (Điều hướng, Dựng Maps).

- Áp dụng: kẹp theo giới hạn agv_config -> LƯU ~/.agv_hmi/speed_config.json -> đặt tham số Nav2 qua dịch vụ
  set_parameters (controller_server + velocity_smoother) -> báo ✅ chỉ khi Nav2 trả successful.
- Tự áp dụng lại: khi Nav2 (re)start, dịch vụ set_parameters xuất hiện lại -> đẩy lại giá trị đã lưu.
- Chưa từng lưu -> không đẩy gì (xe chạy theo yaml như cũ).
"""
from __future__ import annotations

import json

from PyQt6.QtCore import QObject, QTimer, pyqtSignal

from agv_hmi.core import speed_config as SC
from agv_hmi.ui.i18n import T  # 4.26: chuỗi tiếng Việt -> bản dịch theo câu gốc


class SpeedController(QObject):
    changed = pyqtSignal(dict)          # cfg đã chuẩn hoá (sau khi lưu / nạp)
    status = pyqtSignal(str, str)       # trạng thái: none|pending|ok|partial|failed|offline, chữ

    _inst = None

    @classmethod
    def instance(cls) -> "SpeedController":
        if cls._inst is None:
            cls._inst = SpeedController()
        return cls._inst

    def __init__(self):
        super().__init__()
        self._ros = None
        self._robot_id = None
        self.limits, self.limits_src = SC.limits_from_agv_config(None)
        saved = SC.load()
        self.configured = saved is not None
        self.cfg, _ = SC.normalize(saved or SC.YAML_DEFAULTS, self.limits)
        self._tracker = None
        self._ready_seen = {n: False for n in SC.nav2_plan(self.cfg)}
        self.last_state, self.last_text = ("none", T("Chưa lưu tốc độ trên HMI — Nav2 đang dùng giá trị trong yaml.")) \
            if not self.configured else ("pending", T("Đã lưu; chờ Nav2 chạy để áp dụng."))
        self._timer = QTimer(self)
        self._timer.setInterval(2000)
        self._timer.timeout.connect(self.tick)

    # ------------------------------------------------------------------ nối ROS
    def attach_ros(self, ros, robot_id: str | None = None):
        self._ros = ros
        if robot_id:
            self._robot_id = robot_id
            self.limits, self.limits_src = SC.limits_from_agv_config(robot_id)
            self.cfg, _ = SC.normalize(self.cfg, self.limits)
        if ros is not None and hasattr(ros, "param_result_signal"):
            ros.param_result_signal.connect(self._on_param_result)
            self._timer.start()
        self.changed.emit(dict(self.cfg))

    # ------------------------------------------------------------------ áp dụng
    def apply(self, values: dict) -> list[str]:
        """Lưu + đẩy vào Nav2. Trả ghi chú các giá trị bị kẹp."""
        cfg, notes = SC.normalize(dict(self.cfg, **values), self.limits)
        SC.save(cfg)
        self.cfg, self.configured = cfg, True
        self.changed.emit(dict(cfg))
        self.push()
        return notes

    def push(self):
        if not self.configured:
            return
        plan = SC.nav2_plan(self.cfg)
        if self._ros is None or not hasattr(self._ros, "set_node_parameters"):
            self._set_status("offline", T("Đã lưu. Chưa kết nối ROS — sẽ áp dụng khi Nav2 chạy."))
            return
        self._tracker = SC.ApplyTracker(plan)
        self._set_status(*self._tracker.summary())
        for node, params in plan.items():
            self._ros.set_node_parameters(node, params, tag="speed")

    def tick(self):
        """Gọi định kỳ: Nav2 vừa (re)start -> đẩy lại giá trị đã lưu."""
        if self._ros is None or not hasattr(self._ros, "node_params_ready"):
            return
        fresh = False
        for node in self._ready_seen:
            ready = bool(self._ros.node_params_ready(node))
            if ready and not self._ready_seen[node]:
                fresh = True
            self._ready_seen[node] = ready
        if fresh and self.configured and self.cfg.get("auto_apply", True):
            self.push()

    def _on_param_result(self, payload: str):
        try:
            d = json.loads(payload)
        except ValueError:
            return
        if d.get("tag") != "speed" or self._tracker is None:
            return
        self._tracker.on_result(d.get("node", ""), d.get("ok"), d.get("reason", ""))
        self._set_status(*self._tracker.summary())

    def _set_status(self, state: str, text: str):
        self.last_state, self.last_text = state, text
        self.status.emit(state, text)
