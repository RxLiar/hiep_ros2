"""battery_proc.py (5.4.1) — HMI tự mở chương trình đọc pin (agv_bms_can/tabos_bms_node) khi chưa ai mở.

Trước đây chỉ robot_edge_bringup mở nó, nên mở riêng HMI thì cắm pin vào vẫn hiện "—".
Có node đọc pin khác (bringup) thì HMI tắt bản của mình, vì một cổng RS232 chỉ một chương trình đọc được.
Rút / cắm lại cáp do chính node lo: mỗi 0,5 s nó thử mở lại /dev/agv_bms.
"""
from __future__ import annotations

import importlib.util
import os
import subprocess
import sys
import time

WAIT_S = 4.0            # đợi xem đã có node đọc pin nào chưa
RETRY_S = 10.0
LOG = "~/.agv_hmi/logs/battery.log"


def params_file() -> str:
    """bms_can.yaml đã cài; rỗng khi gói chưa build."""
    try:
        from ament_index_python.packages import get_package_share_directory
        p = os.path.join(get_package_share_directory("agv_bms_can"), "config", "bms_can.yaml")
    except Exception:                                          # LookupError, hoặc không có ament (chạy test)
        return ""
    return p if os.path.exists(p) else ""


class BatteryProgram:
    MODULE, CHILD = "agv_bms_can.tabos_bms_node", "AGV_BMS_CHILD"

    def __init__(self, clock=time.monotonic, popen=subprocess.Popen, find=importlib.util.find_spec, params=params_file, log=LOG):
        self._clock, self._popen, self._find, self._params, self._log = clock, popen, find, params, os.path.expanduser(log)
        self.proc, self._readers, self._next, self.problem = None, None, 0.0, ""       # problem: "" | missing | crash

    def enable(self, readers):
        """readers() = số node đang phát /agv/bms/state, kể cả bản của HMI."""
        self._readers, self._next = readers, self._clock() + WAIT_S

    def _args(self, cfg: str) -> list:
        return ["--params-file", cfg]

    def running(self) -> bool:
        return self.proc is not None

    def tick(self):
        if self._readers is None:
            return
        now, n = self._clock(), self._readers()
        if self.proc is not None:
            if self.proc.poll() is None:
                if n > 1:                                      # có node khác: nhường
                    self._kill(); self._next = now + RETRY_S
                return
            self.proc, self.problem, self._next = None, "crash", now + RETRY_S
        if n > 0:
            self.problem, self._next = "", max(self._next, now + WAIT_S)
            return
        if now < self._next:
            return
        self._next = now + RETRY_S
        try:
            found = self._find(self.MODULE) is not None
        except ModuleNotFoundError:
            found = False
        cfg = self._params() if found else ""
        if not cfg:
            self.problem = "missing"; return
        try:
            os.makedirs(os.path.dirname(self._log), exist_ok=True)
            with open(self._log, "w", encoding="utf-8") as f:
                self.proc = self._popen([sys.executable, "-u", "-m", self.MODULE, "--ros-args", *self._args(cfg)],
                                        stdout=f, stderr=subprocess.STDOUT, stdin=subprocess.DEVNULL, start_new_session=True,
                                        env={**os.environ, self.CHILD: "1"})
            self.problem = ""
        except OSError:
            self.problem = "crash"

    def _kill(self):
        p, self.proc = self.proc, None
        if p is None or p.poll() is not None:
            return
        p.terminate()
        try:
            p.wait(2.0)
        except subprocess.TimeoutExpired:
            p.kill(); p.wait(1.0)

    def stop(self):
        self._readers = None
        self._kill()
