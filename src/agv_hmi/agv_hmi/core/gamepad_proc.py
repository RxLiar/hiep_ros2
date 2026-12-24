"""gamepad_proc.py (5.2.1) — HMI tự mở chương trình tay cầm (agv_control/gamepad_teleop_node) khi trên xe chưa có ai mở.

Trước đây chỉ control.launch.py mở nó, nên mở xe bằng Gazebo + HMI thì tay cầm không có ai đọc.
Chạy làm tiến trình con để cùng ROS_DOMAIN_ID với HMI. HMI đóng hoặc chết thì chương trình tay cầm tự thoát (AGV_GAMEPAD_CHILD).
"""
from __future__ import annotations

import importlib.util
import os
import subprocess
import sys
import time

WAIT_S = 4.0            # đợi xem đã có chương trình tay cầm nào chạy sẵn chưa
RETRY_S = 10.0
EXIT_BUSY = 3           # gamepad_teleop_node: máy này đã có bản khác giữ khoá
LOG = "~/.agv_hmi/logs/gamepad.log"


class GamepadProgram:
    def __init__(self, clock=time.monotonic, popen=subprocess.Popen, find=importlib.util.find_spec, log=LOG):
        self._clock, self._popen, self._find, self._log = clock, popen, find, os.path.expanduser(log)
        self.proc, self._on, self._next, self.problem = None, False, 0.0, ""       # problem: "" | missing | busy | crash

    def enable(self):
        self._on, self._next = True, self._clock() + WAIT_S

    def tick(self, alive: bool):
        """Gọi đều. alive = đang nhận được /agv/gamepad/state."""
        if not self._on:
            return
        now = self._clock()
        if self.proc is not None:
            rc = self.proc.poll()
            if rc is None:
                if alive:
                    self.problem = ""
                return
            self.proc, self.problem, self._next = None, "busy" if rc == EXIT_BUSY else "crash", now + RETRY_S
        if alive:
            self.problem, self._next = "", now + WAIT_S
            return
        if now < self._next:
            return
        self._next = now + RETRY_S
        try:
            if self._find("agv_control.gamepad_teleop_node") is None:
                raise ModuleNotFoundError
        except ModuleNotFoundError:                            # agv_control chưa build hoặc còn bản cũ
            self.problem = "missing"; return
        try:
            os.makedirs(os.path.dirname(self._log), exist_ok=True)
            with open(self._log, "w", encoding="utf-8") as f:
                self.proc = self._popen([sys.executable, "-u", "-m", "agv_control.gamepad_teleop_node"], stdout=f, stderr=subprocess.STDOUT,
                                        stdin=subprocess.DEVNULL, start_new_session=True, env={**os.environ, "AGV_GAMEPAD_CHILD": "1"})
        except OSError:
            self.problem = "crash"

    def stop(self):
        self._on = False
        p, self.proc = self.proc, None
        if p is None or p.poll() is not None:
            return
        p.terminate()
        try:
            p.wait(2.0)
        except subprocess.TimeoutExpired:
            p.kill(); p.wait(1.0)
