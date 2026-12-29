"""jobs_proc.py (5.5.6) — HMI tự mở phần nhận việc từ ACS: mode_manager và agv_executive (thay lệnh nhan_viec_acs.launch.py).

Đã có bản khác chạy (robot_edge_bringup, hoặc mở tay) thì nhường, từng chương trình một.
mode_manager là nơi duy nhất phát /cmd_vel. Nav2 mở lúc chưa có nó thì cũng phát thẳng /cmd_vel: hai nơi cùng phát, xe nhích rồi đứng.
Vì vậy chỉ mở / tắt mode_manager khi Nav2 không chạy, hoặc Nav2 đang chạy đúng kiểu có mode_manager.
"""
from __future__ import annotations

import os

from agv_hmi.core import acs_proc as ACSP
from agv_hmi.core import nav_runtime as NR
from agv_hmi.core import node_params as NP
from agv_hmi.core import prefs
from agv_hmi.core.battery_proc import BatteryProgram

ROOT = "~/.agv/generated"


def modes_file(root: str = ROOT) -> str:
    """Cấu hình do agv_config sinh. Rỗng khi chưa sinh, hoặc khi thiếu tệp Nav2 đi kèm (mở lên xe sẽ chạy giật)."""
    p = os.path.join(os.path.expanduser(root), ACSP.robot_id(), "mode_manager.yaml")
    return p if os.path.isfile(p) and NR.mux_params_file(1, root) else ""


def enabled() -> bool:
    """Mặc định theo công tắc Nối tới ACS; người dùng tắt riêng được."""
    return ACSP.enabled() and prefs.get("jobs_on") is not False


class _Prog(BatteryProgram):
    sim = False

    def _args(self, cfg: str) -> list:
        return [*(["--params-file", cfg] if os.path.isfile(cfg) else []), "-p", "use_sim_time:=" + ("true" if self.sim else "false")]

    def want(self):
        self._next = min(self._next, self._clock())


class ModesProgram(_Prog):
    MODULE, CHILD = "agv_control.mode_manager_node", "AGV_JOBS_CHILD"

    def __init__(self, params=modes_file, log="~/.agv_hmi/logs/mode_manager.log", **kw):
        super().__init__(params=params, log=log, **kw)


class ExecProgram(_Prog):
    MODULE, CHILD = "agv_executive.executive_node", "AGV_JOBS_CHILD"

    def __init__(self, params=lambda: NP.FILE, log="~/.agv_hmi/logs/executive.log", **kw):      # tệp thông số có thể chưa có: chạy mặc định
        super().__init__(params=params, log=log, **kw)


class JobsProgram:
    """problem: "" | off | missing | noconfig | crash | nav (Nav2 đang chạy kiểu không có mode_manager)"""

    def __init__(self, modes=None, execu=None, on=enabled):
        self.modes, self.execu, self._on = modes or ModesProgram(), execu or ExecProgram(), on
        self._live = False; self.problem = "off"; self.closing = False

    def enable(self, modes_readers, exec_readers):
        self.modes.enable(modes_readers); self.execu.enable(exec_readers); self._live = True

    def running_dock(self) -> bool:
        """Cần cả chương trình vào giá hàng (việc ACS có thể tới giá)."""
        return self.execu.running()

    def on(self) -> bool:
        return self._on()

    def own(self) -> bool:
        return self.modes.running() or self.execu.running()

    def _ready(self) -> str:
        for p in (self.modes, self.execu):
            try:
                if p._find(p.MODULE) is None:
                    return "missing"
            except ModuleNotFoundError:
                return "missing"
        return "" if self.modes._params() else "noconfig"

    def coming(self) -> bool:
        """Sắp mở Nav2: mode_manager có (hoặc sắp có) không? Có thì mở luôn, để Nav2 chọn đúng đường lệnh tốc độ."""
        if not self._live or not self._on() or self.problem in ("missing", "noconfig", "crash") or self._ready():
            return False
        self.modes.want(); self.modes.tick()
        return self.modes.running()

    def tick(self, nav: str = "", sim: bool = False):
        """nav: "" Nav2 không chạy | "mux" chạy qua mode_manager | "direct" phát thẳng /cmd_vel. sim: có đồng hồ Gazebo."""
        if not self._live:
            return
        on = self._on()
        if not on:
            self.closing = nav == "mux" and self.modes.running()      # tắt lúc này thì Nav2 không còn ai chuyển lệnh, chờ Nav2 tắt
            if not self.closing:
                self._kill()
            self.problem = "off"; return
        self.closing = False
        if self.own() and sim != self.modes.sim and nav == "":        # mở HMI trước rồi mới mở Gazebo: đồng hồ khác, mở lại
            self._kill(); self.modes.want(); self.execu.want()
        if not self.own():
            self.modes.sim = self.execu.sim = sim
        why = self._ready() if not self.own() and self.modes._readers() == 0 else ""
        if why:
            self.problem = why; return
        if nav == "direct" and not self.modes.running() and self.modes._readers() == 0:
            self.problem = "nav"; return
        self.modes.tick()
        if self.modes.running() or self.modes._readers() > 0:
            self.execu.tick()
        self.problem = self.modes.problem or self.execu.problem

    def _kill(self):
        for p in (self.execu, self.modes):                             # executive trước: nó dừng xe và cất việc đang dở
            p._kill()

    def stop(self):
        self._live = False
        self.execu.stop(); self.modes.stop()


def note(on: bool, problem: str, alive: bool, closing: bool) -> tuple[str, str]:
    """(câu giải thích, màu) dưới công tắc Nhận việc từ ACS."""
    from agv_hmi.ui.i18n import T
    if closing:
        return T("Đã trả quyền về xe. Phần mềm nhận việc tắt hẳn khi tắt Nav2."), "mut"
    if not on:
        return T("Đang tắt. ACS vẫn thấy xe nhưng không giao việc được."), "mut"
    if alive and not problem:
        return T("Đang chạy, xe sẵn sàng nhận việc."), "ok"
    return {"missing": (T("Chưa build gói agv_control hoặc agv_executive."), "stop"),
            "noconfig": (T("Chưa sinh cấu hình cho xe. Chạy một lần: ros2 run agv_config agv_config generate {}", ACSP.robot_id()), "stop"),
            "crash": (T("Phần mềm nhận việc bị dừng, đang mở lại. Xem ~/.agv_hmi/logs/executive.log và mode_manager.log"), "stop"),
            "nav": (T("Nav2 mở trước khi có phần mềm nhận việc. Tắt Nav2 rồi bật lại."), "warnink")}.get(problem, (T("Đang mở…"), "mut"))
