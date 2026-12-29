"""control_desk.py (5.5.6) — ai điều khiển xe: người ở xe cao nhất, rồi tới ACS. Lấy quyền, giao quyền, nút DỪNG, và phần mềm nhận việc do HMI tự mở.

Quy ước: HMI lấy quyền lúc nào cũng được (đang chạy việc của ACS thì hỏi một câu, việc đó bị huỷ). ACS chỉ có quyền khi người ở xe giao
hoặc đồng ý, và không gỡ được lệnh dừng / tạm dừng do người ở xe bấm. Executive và mode_manager giữ luật này, ở đây chỉ là phần màn hình.
"""
from __future__ import annotations

import time

from PyQt6.QtCore import QObject, QTimer
from PyQt6.QtWidgets import QMessageBox

from agv_hmi.core import audit_log
from agv_hmi.core import authority_policy as AP
from agv_hmi.core import jobs_proc as JP
from agv_hmi.core import nav_runtime as NR
from agv_hmi.ui.i18n import T

WAIT_S = 12.0
BUSY = (1, 2, 3, 4, 6, 8)            # MissionState: đang chạy, tạm dừng, chuyển hàng, sạc, hỏng còn giữ, chờ xác nhận


class ControlDesk(QObject):
    def __init__(self, win):
        super().__init__(win)
        self._w = win; self.jobs = JP.JobsProgram(); self._want = None
        self.nav_kind = lambda: ""           # main.py gắn: "" | mux | direct, theo ai đang phát lệnh tốc độ
        self.sim = lambda: False; self._mine = 0.0

    # trạng thái --------------------------------------------------------------------------
    def authority(self):
        return self._w._exec_authority if self._w._exec_alive() else None

    def acs_busy(self) -> bool:
        ms = self._w._exec_ms or {}
        return self._w._exec_alive() and str(ms.get("source")) == "ACS" and int(ms.get("state", 0) or 0) in BUSY and bool(ms.get("order_id"))

    def stopped(self) -> bool:
        """mode_manager đang giữ dừng khẩn bằng phần mềm (tại xe hoặc ACS bấm)."""
        return self._w._exec_alive() and self._w._exec_mode == "ESTOP" and not self._w._estop_active

    # quyền -------------------------------------------------------------------------------
    def _ask(self, head: str, text: str, yes: str) -> bool:
        b = QMessageBox(QMessageBox.Icon.Question, head, text, parent=self._w)
        y = b.addButton(yes, QMessageBox.ButtonRole.AcceptRole); n = b.addButton(T("Không"), QMessageBox.ButtonRole.RejectRole)
        b.setDefaultButton(n); b.setEscapeButton(n); b.exec()
        return b.clickedButton() is y

    def _job_text(self) -> str:
        t = T("Xe đang chạy việc của ACS. Lấy quyền thì xe dừng lại và việc này bị huỷ.")
        if "@" in str((self._w._exec_ms or {}).get("station") or ""):
            t += "\n\n" + T("Xe đang ở thang máy. Lấy quyền xong phải lái tay xe ra khỏi thang.")
        return t

    def take(self, then=None, fail=None, ask: bool = True) -> bool:
        """Lấy quyền về xe rồi làm `then`."""
        if self.authority() != AP.ACS:
            if then: then()
            return True
        if ask and self.acs_busy() and not self._ask(T("Lấy quyền về xe"), self._job_text(), T("Lấy quyền")):
            if fail: fail()
            return False
        audit_log.audit("take_control", "acs_job" if self.acs_busy() else "")
        self._w._exec_send("SET_AUTHORITY", authority=AP.LOCAL)
        self._wait(AP.LOCAL, then, fail); return True

    def give(self):
        """Giao xe cho ACS: về tự động rồi mới giao."""
        audit_log.audit("give_control", "ACS")
        self._w._to_auto(lambda: (self._w._exec_send("SET_AUTHORITY", authority=AP.ACS), self._wait(AP.ACS)))

    def _wait(self, auth, then=None, fail=None):
        me = self._want = (auth, then, fail)

        def late():
            if self._want is not me:
                return
            self._want = None
            why = self._w._mode_why or T("không có trả lời")
            self._w._toasts.show_toast((T("Chưa lấy được quyền về xe: {}", why) if auth == AP.LOCAL else T("Chưa giao được xe cho ACS: {}", why)), "error", 8000)
            if fail: fail()
        QTimer.singleShot(int(WAIT_S * 1000), late)

        def again():                                          # mode_manager chỉ nhận khi xe đứng hẳn. Lấy quyền về xe thì executive tự hỏi lại
            if self._want is me:
                self._w._exec_send("SET_AUTHORITY", authority=auth); QTimer.singleShot(700, again)
        if auth == AP.ACS:
            QTimer.singleShot(700, again)

    def on_authority(self):
        """Gọi mỗi khi có tin /agv/mode."""
        w = self._want
        if w is not None and self._w._exec_authority == w[0]:
            self._want = None
            if w[1]:
                QTimer.singleShot(200, w[1])                  # executive cũng phải nhận tin này trước

    def hold(self, then, cancel) -> bool:
        """Sắp chạy một lộ trình tại xe. True = quyền đang ở ACS, đã hỏi; đồng ý thì lấy quyền rồi tự chạy `then`."""
        if self.authority() != AP.ACS:
            return False
        if self._w._queue_run_active or self._w._skip_preflight_once:      # lịch chạy tự động: không tự giành xe của ACS
            self._w._skip_preflight_once = False
            return False
        t = self._job_text() if self.acs_busy() else T("Xe đang do ACS điều phối. Lấy quyền về xe để chạy lộ trình này?")
        if self._ask(T("Chạy tại xe"), t, T("Lấy quyền và chạy")):
            self.take(then, cancel, ask=False)
        else:
            cancel()
        return True

    # nút DỪNG ----------------------------------------------------------------------------
    def stop(self):
        """Trước 5.5.6 nút DỪNG chỉ tắt motor: việc do ACS giao vẫn còn, và khi chạy Gazebo xe không dừng."""
        if self._w._exec_alive():
            self._w._exec_send("SOFT_ESTOP")
            if not self._w._exec_run and int((self._w._exec_ms or {}).get("state", 0) or 0) in BUSY:      # chuyến chạy tại xe thì _stop_mission lo
                self._w._exec_send("CANCEL")

    def release(self):
        if self.stopped():
            self._w._exec_send("RELEASE_ESTOP")

    # phần mềm nhận việc --------------------------------------------------------------------
    def tick(self):
        k = self.nav_kind()
        la = self._w._nav_launcher
        now = time.monotonic()
        if la.is_running():
            self._mine = now
        elif self._mine and now - self._mine < 30.0:          # HMI vừa tắt Nav2 của mình: ROS còn nhớ tên nó thêm khoảng 20 giây
            k = ""
        if not k and la.is_running():                        # HMI vừa mở Nav2, chưa thấy trên mạng ROS
            k = "mux" if any(str(a).startswith("nav_params_file:=") for a in (la.current_extra_args or [])) and NR.mux_params_file(1) and self.jobs.modes.running() else "direct"
        self.jobs.tick(k, bool(self.sim()))
        if self.jobs.running_dock():
            self._w.dock_prog.want()

    def note(self):
        return JP.note(self.jobs.on(), self.jobs.problem, self._w._exec_alive() and bool(self._w.modes_alive_fn()), self.jobs.closing)

    def set_on(self, on: bool) -> bool:
        """Công tắc trong Cài đặt. Tắt lúc ACS đang giao việc thì lấy quyền về trước. False = người dùng đổi ý."""
        from agv_hmi.core import prefs
        if not on and self.authority() == AP.ACS:
            if not self.take(lambda: (prefs.set("jobs_on", False), self.tick())):
                return False
            return True
        prefs.set("jobs_on", bool(on))
        if on:
            self.jobs.modes.want(); self.jobs.execu.want()
        self.tick(); return True
