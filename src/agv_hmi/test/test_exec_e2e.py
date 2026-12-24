"""HMI ↔ agv_executive đầu-cuối: MainWindow thật + ExecutiveNode thật (rclpy giả), nối qua đúng signal/topic."""
import json, os, sys, tempfile, time

HERE = os.path.dirname(os.path.abspath(__file__))
HMI = os.environ.get("HMI_ROOT", os.path.join(HERE, ".."))
EXE = os.environ.get("EXEC_ROOT", os.path.join(HERE, "..", "..", "agv_executive"))
sys.path.insert(0, HMI); sys.path.insert(0, os.path.join(EXE, "test")); sys.path.insert(0, EXE)
os.environ["HOME"] = tempfile.mkdtemp()
os.environ.setdefault("QT_QPA_PLATFORM", "offscreen")

import mock_exec_ros as M
M.install()
from PyQt6.QtWidgets import QApplication
app = QApplication([])
import agv_executive.executive_node as XN
from agv_hmi.ui.main_window import MainWindow

MS = M.MissionState


class Clock:
    t = 5000.0


class FakeNav:
    def __init__(self): self.goals, self.cancels = [], 0
    def is_ready(self, timeout_sec=0): return True
    def send_goal(self, x, y, yaw=0.0, on_result=None, on_feedback=None): self.goals.append((x, y))
    def cancel_goal(self): self.cancels += 1; return True


class Rig:
    def __init__(self, *, mode=0, authority=1, acs="online", **ex_params):
        M.Node.overrides = {"sim_mode": True, "state_dir": tempfile.mkdtemp(), "robot_id": "R1", **ex_params}
        XN.time = type("T", (), {"monotonic": staticmethod(lambda: Clock.t), "time": time.time})
        self.ex = XN.ExecutiveNode()
        self.w = MainWindow(role="engineer"); self.w.resize(1400, 850); self.w.show()
        self.nav = FakeNav(); self.w.nav_client = self.nav
        self.w.exec_order_signal.connect(lambda js: self.ex.subs["/agv/hmi/order_raw"](M.String(data=js)))
        self.w.exec_action_signal.connect(lambda a, p: self.ex.subs["/agv/hmi/instant_action_raw"](
            M.String(data=json.dumps({"action_type": a, "params": json.loads(p or "{}"), "requested_by": "hmi:local"}))))
        self.w.standalone_program_signal.connect(lambda js: self.ex.subs["/agv/standalone/program"](M.String(data=js)))
        self.w.standalone_ctl_signal.connect(lambda js: self.ex.subs["/agv/standalone/ctl"](M.String(data=js)))
        self._seen = {"ms": 0, "ack": 0, "st": 0}
        self.set_mode(mode, authority); self.link(acs); self.pump(0.2)

    # ── mô phỏng robot ──
    def set_mode(self, mode, authority):
        self.ex.subs["/agv/mode"](M.ModeState(mode=mode, dispatch_authority=authority))
        names_m = {0: "AUTO", 1: "MANUAL", 3: "FAULT", 4: "ESTOP"}; names_a = {0: "NONE", 1: "LOCAL_HMI", 2: "ACS_AUTO"}
        self.w.on_exec_mode(names_m[mode], names_a[authority])

    def link(self, state):
        self.ex.subs["/agv/acs/link"](M.String(data=json.dumps({"state": state})))
        self.w.on_acs_link(json.dumps({"state": state}))

    def flush(self):
        sent = self.ex.pubs["/agv/mission/ack"].sent
        for m in sent[self._seen["ack"]:]: self.w.on_exec_ack(m.data)
        self._seen["ack"] = len(sent)
        sent = self.ex.pubs["/agv/standalone/status"].sent
        for m in sent[self._seen["st"]:]: self.w.on_standalone_status(m.data)
        self._seen["st"] = len(sent)
        sent = self.ex.pubs["/agv/mission/state"].sent
        for m in sent[self._seen["ms"]:]:
            self.w.on_exec_mission({"order_id": m.order_id, "order_type": m.order_type, "source": m.source, "state": m.state,
                                    "step": m.current_step_index, "total": m.total_steps, "station": m.current_station,
                                    "progress": m.progress_pct, "error_code": m.error_code, "detail": m.detail})
        self._seen["ms"] = len(sent)
        app.processEvents()

    def pump(self, seconds, dt=0.2):
        for _ in range(int(round(seconds / dt))):
            Clock.t += dt; self.ex._tick()
            if int(Clock.t * 5) % 5 == 0: self.ex._failover_tick()
            self.flush()

    def until(self, cond, limit=60.0):
        n = 0.0
        while not cond() and n < limit:
            self.pump(0.4); n += 0.4
        assert cond(), "timeout waiting for condition"


WPS = [
    {"label": "1", "name": "Trạm sạc", "x": 1.0, "y": 1.0, "tasks": []},
    {"label": "2", "name": "Kho A", "x": 3.0, "y": 2.0, "tasks": [
        {"type": "conveyor", "order": "parallel", "conveyor_ids": [1], "conveyor_mode": "receive", "speed": 70, "duration": 2},
        {"type": "confirm", "order": "sequential"},
        {"type": "wait", "order": "sequential", "delay": 1}]},
    {"label": "3", "x": 5.0, "y": 2.0, "tasks": []},
]


def test_mission_runs_through_executive_not_through_hmi_nav():
    r = Rig(); w = r.w
    w._start_mission([dict(x) for x in WPS])
    assert w._exec_run and w._mission_running
    r.until(lambda: w._confirm_continue == ("exec",))                          # dừng ở bước CONFIRM của điểm 2
    assert w._mission_phase == "task" and r.ex._state == MS.STATE_WAITING_CONFIRM
    conv = [json.loads(m.data) for m in r.ex.pubs["/conveyor_cmd"].sent]
    assert conv == [{"conveyor_id": 1, "mode": "receive", "speed": 70, "duration": 2}]
    w._confirm_task_continue()                                                 # người vận hành bấm xác nhận
    r.until(lambda: not w._mission_running)
    assert r.nav.goals == [] and not w._exec_run                               # HMI không tự gửi goal Nav2
    h = [json.loads(m.data) for m in r.ex.pubs["/agv/mission/history"].sent][-1]["orders"][-1]
    assert h["state"] == "COMPLETED" and h["source"] == "LOCAL_HMI"


def test_route_revisits_junction_through_executive():
    """4.15: C → A(nút giao) → B → A chạy hết qua executive; A được ghé 2 lần, không có waypoint thừa."""
    from agv_hmi.core import waypoint_model as WM
    r = Rig(); w = r.w
    route = []
    for xy, t in (((0.0, 0.0), "work"), ((5.0, 0.0), "junction"), ((5.0, 4.0), "work"), ((5.01, 0.0), "work")):
        WM.append_click(route, xy[0], xy[1], t, 0.3)
    assert [x["label"] for x in route] == ["1", "2", "3", "4"] and route[1]["node"] == route[3]["node"]
    sent = []
    w.exec_order_signal.connect(lambda js: sent.append(json.loads(js)))
    w._start_mission([dict(x) for x in route])
    assert w._exec_run and w._mission_running
    r.until(lambda: not w._mission_running)
    assert r.nav.goals == [] and not w._exec_run
    navs = [s for s in sent[-1]["steps"] if s["action"] == "NAVIGATE"]
    assert [(s["pose"]["x"], s["pose"]["y"]) for s in navs] == [(0.0, 0.0), (5.0, 0.0), (5.0, 4.0), (5.0, 0.0)]
    assert navs[1]["params"]["pass_through"] and navs[1]["meta"]["node"] == navs[3]["meta"]["node"]
    h = [json.loads(m.data) for m in r.ex.pubs["/agv/mission/history"].sent][-1]["orders"][-1]
    assert h["state"] == "COMPLETED"


def test_gate_blocks_local_start_only_while_acs_really_dispatches():
    r = Rig(authority=2, acs="online"); w = r.w
    for _ in range(3): r.link("online"); r.pump(0.2)
    w._start_mission([dict(x) for x in WPS])
    assert not w._mission_running and not w._exec_run and r.nav.goals == []   # ACS đang điều phối: khóa
    assert r.ex._order is None
    # ACS chết nhưng quyền còn ở ACS: vẫn bị chặn nhưng chỉ cần 1 cú bấm "Lấy quyền local"
    r.pump(8.0)                                                                # link cũ dần -> mất
    w._start_mission([dict(x) for x in WPS]); assert not w._mission_running
    assert w._auth_banner.isVisible() and w._auth_banner._btns["take_local"].isVisible()
    w._banner_take_local()
    assert r.ex.clients["/agv/authority/set"].calls[-1].authority == 1
    r.set_mode(0, 1)                                                           # mode manager đổi quyền
    w._start_mission([dict(x) for x in WPS]); assert w._mission_running and w._exec_run
    r.until(lambda: w._confirm_continue == ("exec",)); w._confirm_task_continue()
    r.until(lambda: not w._mission_running)


def test_manual_mode_or_no_executive_uses_legacy_runner():
    # 5.1.2: robot MANUAL thì mode_manager bỏ mọi lệnh Nav2, gửi thẳng Nav2 xe cũng không chạy -> HMI xin về AUTO rồi giao executive
    r = Rig(mode=1); w = r.w; asked = []; w.mode_request_signal.connect(asked.append)
    w._start_mission([dict(x) for x in WPS])
    assert w._mission_running and asked[:1] == ["AUTO"] and r.nav.goals == [] and not w._exec_run
    r.set_mode(0, 1); end = time.time() + 2
    while time.time() < end and not w._exec_run:                                # HMI đợi 0,2 s cho executive cũng nhận tin AUTO
        app.processEvents()
    assert w._exec_run and r.nav.goals == []
    w._stop_mission()
    w2 = MainWindow(role="engineer"); w2.nav_client = FakeNav()               # chưa có executive nào
    w2._start_mission([dict(x) for x in WPS])
    assert w2._mission_running and not w2._exec_run and w2.nav_client.goals == [(1.0, 1.0)]
    w2._stop_mission()


def test_stuck_retry_and_skip_whole_waypoint():
    r = Rig(); w = r.w
    wps = [dict(x) for x in WPS]; wps[1]["tasks"] = [{"type": "wait", "order": "sequential", "delay": 1}]
    w._start_mission(wps)
    r.until(lambda: r.ex._step_idx == 1 and r.ex._step_started)
    r.ex._state = MS.STATE_FAILED; r.ex._error_code = "E004"; r.ex._detail = "nav failed"   # Nav2 hỏng ở WP2
    r.pump(0.6)
    assert w._mission_stuck and w._stuck_wp_idx == 1 and w._mission_phase == "stuck"
    w._on_retry_wp(); r.pump(0.6)
    assert not r.ex._state == MS.STATE_FAILED and r.ex._order is not None
    r.ex._state = MS.STATE_FAILED; r.pump(0.6); assert w._mission_stuck
    w._on_skip_wp()                                                            # bỏ cả WP2 (NAVIGATE + wait)
    r.until(lambda: not w._mission_running)
    h = [json.loads(m.data) for m in r.ex.pubs["/agv/mission/history"].sent][-1]["orders"]
    assert [x["state"] for x in h if x["order_id"] == r.ex._last_order_id][-1] == "COMPLETED"
    assert r.nav.goals == []


def test_pause_resume_stop_go_to_executive():
    r = Rig(); w = r.w
    w._start_mission([dict(x) for x in WPS]); r.pump(0.6)
    assert w._mission_phase == "moving"
    w._pause_mission(); r.pump(0.4)
    assert r.ex._state == MS.STATE_PAUSED and w._mission_paused
    w._resume_mission(); r.pump(0.6)
    assert r.ex._state != MS.STATE_PAUSED and not w._mission_paused and r.nav.goals == []
    w._stop_mission(); r.pump(0.4)
    assert r.ex._order is None and r.ex._state == MS.STATE_CANCELLED and not w._mission_running and not w._exec_run


def test_executive_rejection_stops_mission_cleanly():
    r = Rig(); w = r.w
    r.ex.subs["/agv/mode"](M.ModeState(mode=0, dispatch_authority=2))          # robot đã đổi sang ACS mà HMI chưa kịp biết
    w._start_mission([dict(x) for x in WPS]); r.pump(0.4)
    assert not w._mission_running and not w._exec_run and r.ex._order is None


def test_silent_executive_falls_back_to_legacy_runner():
    r = Rig(); w = r.w
    sink = r.w.exec_order_signal
    sink.disconnect(); w._exec_seen = time.monotonic()                          # executive "sống" nhưng không trả lời order này
    w._start_mission([dict(x) for x in WPS]); assert w._exec_run
    oid = w._exec_pending; w._exec_ack_timeout(oid, w._mission_token)
    assert not w._exec_run and w._mission_running and r.nav.goals == [(1.0, 1.0)]
    w._stop_mission()


def test_autonomy_program_sync_and_banner_flow():
    r = Rig(authority=2); w = r.w
    for _ in range(3): r.link("online"); r.pump(0.2)
    prog_route = {"id": "r9", "name": "Vòng A", "waypoints": [dict(x) for x in WPS]}
    import agv_hmi.ui.route_manager as RM
    RM.save_all([prog_route])
    w._nav._reload_aut_routes(); w._nav._aut_route.setCurrentIndex(1); w._nav.set_exec_alive(True)
    w._nav._aut_sync(); r.pump(0.4)
    assert r.ex._program.has_program() and r.ex._program.name == "Vòng A"
    assert "CONFIRM" not in [s["action"] for s in r.ex._program.program["order"]["steps"]]    # không có người -> bỏ xác nhận
    # ACS mất: banner cảnh báo; qua ngưỡng -> tự chủ, robot tự xin quyền local và chạy chương trình
    for _ in range(60):
        Clock.t += 1.0; r.ex._tick(); r.ex._failover_tick(); r.flush()
        if r.ex._failover.state == "AUTONOMOUS": break
    assert r.ex._failover.state == "AUTONOMOUS"
    Clock.t += 1.0; r.ex._tick(); r.ex._failover_tick(); r.flush()               # tick kế tiếp phát lệnh xin quyền
    assert r.ex.clients["/agv/authority/set"].calls[-1].requested_by == "failover:acs_lost"
    r.set_mode(0, 1)
    for _ in range(30):
        Clock.t += 1.0; r.ex._tick(); r.ex._failover_tick(); r.flush()
        if r.ex._program.running: break
    assert r.ex._program.running
    assert w._auth_banner.isVisible() and "Vòng A" in w._auth_banner._text.text()
    assert w._auth_banner._btns["isolate"].isVisible()
    assert w._nav._aut_status.text().startswith("AUTONOMOUS")
    r.ex.subs["/agv/standalone/ctl"](M.String(data=json.dumps({"cmd": "stop"}))); r.flush()


if __name__ == "__main__":
    fails = 0
    for name, fn in list(globals().items()):
        if name.startswith("test_"):
            try:
                fn(); print("ok  ", name)
            except Exception as e:                       # noqa: BLE001
                import traceback; fails += 1; print("FAIL", name, repr(e)); traceback.print_exc(limit=6)
    sys.exit(1 if fails else 0)


import pytest as _pt427


@_pt427.fixture(autouse=True)
def _junction_pass_option_427_3():
    """4.27.3: cua sớm qua giao lộ là TUỲ CHỌN (mặc định tắt). Các test 4.23 ở đây kiểm kiểu cua sớm -> bật."""
    from agv_hmi.core import prefs
    old = prefs.get("route_junction_pass")
    prefs.set("route_junction_pass", True)
    yield
    prefs.set("route_junction_pass", old or False)
