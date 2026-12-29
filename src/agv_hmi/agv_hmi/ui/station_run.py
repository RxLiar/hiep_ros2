"""station_run.py (5.5.0) — bộ chạy dự phòng của HMI ra lệnh vào / ra giá cho agv_docking và chờ kết quả.

Khi có agv_executive thì executive làm việc này (bước DOCK_CONVEYOR / UNDOCK_CONVEYOR), lớp dưới đây không dùng tới.
"""
from __future__ import annotations

import json
import time

from PyQt6.QtCore import QObject, QTimer

from agv_hmi.core import station_model as SM
from agv_hmi.ui.i18n import T

SILENT_S = 8.0            # gửi lệnh mà không thấy trả lời
LOST_S = 4.0              # đang chạy mà mất trạng thái


def dock_help(code: str, detail: str = "") -> str:
    """5.5.1: mã lỗi vào giá -> việc người đứng cạnh xe cần làm."""
    f = {"D01": lambda: T("Giá chưa báo sẵn sàng. Kiểm tra tín hiệu PIO."),
         "D02": lambda: T("Không thấy đủ tấm phản quang. Lau tấm, bỏ vật che rồi thử lại."),
         "D03": lambda: T("Vào mấy lần vẫn lệch. Xem sàn có trơn không, tấm có bị xê dịch không."),
         "D04": lambda: T("Có vật cản cạnh giá. Dọn đi rồi thử lại."),
         "D05": lambda: T("Vào giá quá lâu nên đã dừng. Xem xe có bị vướng không."),
         "D06": lambda: T("Xe đứng lệch đường vào ra. Lái tay về gần điểm chờ, hoặc xem lại cài đặt nhận hàng.")}.get(code)
    return f"{f()} ({code})" if f else detail


class StationRun(QObject):
    def __init__(self, send, problem=lambda: "", clock=time.monotonic, parent=None):
        super().__init__(parent)
        self._send, self._problem, self._clock = send, problem, clock
        self.docked = False                                  # xe đang nằm trong giá: phải ra bằng đường ra, không để Nav2 kéo đi
        self._job = None
        self._t = QTimer(self); self._t.setInterval(500); self._t.timeout.connect(self._tick)

    def busy(self) -> bool: return self._job is not None

    def start(self, cmd: str, st: dict, done):
        """done(ok, câu báo). cmd = dock | undock | leave (5.5.1: ra khỏi giá nếu đang ở trong)."""
        self._job = {"id": f"hmi-{cmd}-{int(time.time() * 1000)}", "cmd": cmd, "st": st, "done": done, "t": self._clock(), "seen": 0.0, "sent": self._clock()}
        if cmd == "dock":
            self.docked = True                               # từ lúc bắt đầu vào đã coi là ở trong khu giá
        self._emit(); self._t.start()

    def _emit(self):
        j = self._job
        self._send(json.dumps({"id": j["id"], "cmd": j["cmd"], "profile": {"station": SM.for_robot(j["st"])}}, ensure_ascii=False))

    def on_status(self, d: dict):
        j = self._job
        if j is None or d.get("id") != j["id"]:
            return
        j["seen"] = self._clock(); s = d.get("state")
        if s in ("DONE", "FAILED", "CANCELLED"):
            if s == "DONE" and j["cmd"] in ("undock", "leave"):
                self.docked = False
            self._end(s == "DONE", dock_help(str(d.get("error_code") or ""), str(d.get("detail") or "")))

    def _tick(self):
        j, now = self._job, self._clock()
        if j is None:
            self._t.stop(); return
        if not j["seen"]:
            if self._problem() == "missing":
                self._end(False, T("Chưa cài gói agv_docking."))
            elif now - j["t"] > SILENT_S:
                self._end(False, T("Chương trình vào giá không trả lời."))
            elif now - j["sent"] > 1.5:                      # node vừa mở chưa kịp nghe: gửi lại cùng mã lệnh, node bỏ qua nếu đã nhận
                j["sent"] = now; self._emit()
        elif now - j["seen"] > LOST_S:
            self.cancel_cmd(); self._end(False, T("Mất liên lạc với chương trình vào giá."))

    def _end(self, ok: bool, text: str):
        j, self._job = self._job, None; self._t.stop()
        if j:
            j["done"](ok, text)

    def cancel_cmd(self):
        self._send(json.dumps({"id": f"hmi-cancel-{int(time.time() * 1000)}", "cmd": "cancel"}))

    def cancel(self):
        """Dừng lộ trình: bỏ lệnh đang chạy, không gọi lại."""
        if self._job is not None:
            self._job = None; self._t.stop(); self.cancel_cmd()
        self.docked = False
