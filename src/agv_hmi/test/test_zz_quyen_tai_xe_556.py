"""5.5.6 — HMI tự mở phần nhận việc từ ACS; người ở xe cao hơn ACS."""
import json, os, sys, time
os.environ.setdefault("QT_QPA_PLATFORM", "offscreen")
HERE = os.path.dirname(os.path.abspath(__file__)); sys.path[:0] = [os.path.join(HERE, ".."), HERE]
import pytest
from agv_hmi.core import authority_policy as AP, jobs_proc as JP, nav_runtime as NR, prefs
from test_battery_430 import qapp  # noqa: F401


class P:
    def __init__(self, log, a): self.log, self.a, self.rc = log, a, None; log.append(a)
    def poll(self): return self.rc
    def terminate(self): self.rc = 0; self.log.append("tắt " + self.a[3].split(".")[-1])
    def wait(self, t): return 0


@pytest.fixture
def rig(tmp_path):
    t, log, ext = [0.0], [], {"m": 0, "e": 0}
    mk = lambda C, f: C(params=lambda: f, log=str(tmp_path / "l.log"), clock=lambda: t[0], popen=lambda a, **k: P(log, a), find=lambda m: True)
    on = [True]; m, e = mk(JP.ModesProgram, os.path.abspath(__file__)), mk(JP.ExecProgram, "/khong/co.yaml")
    j = JP.JobsProgram(m, e, on=lambda: on[0]); j.enable(lambda: ext["m"] + m.running(), lambda: ext["e"] + e.running())
    return j, t, log, ext, on


def started(log): return [a[3].split(".")[-1] for a in log if isinstance(a, list)]


def test_opens_by_itself_and_yields_to_bringup(rig):
    j, t, log, ext, on = rig
    j.tick(); assert not log                                        # đợi xem đã có ai mở chưa
    t[0] = 5; j.tick("", True); assert started(log) == ["mode_manager_node", "executive_node"] and "use_sim_time:=true" in log[0] and j.problem == ""
    assert "--params-file" in log[0] and "--params-file" not in log[1]                   # chưa có tệp thông số: chạy mặc định
    ext["m"] = ext["e"] = 1; j.tick(); assert not j.own()           # robot_edge_bringup vừa mở: nhường
    t[0] = 60; j.tick(); assert len(started(log)) == 2


def test_never_two_sources_of_speed_commands(rig):
    j, t, log, ext, on = rig; t[0] = 5
    j.tick("direct"); assert not log and j.problem == "nav"          # Nav2 đang phát thẳng /cmd_vel: không mở thêm mode_manager
    j.tick(""); assert len(started(log)) == 2
    on[0] = False; j.tick("mux"); assert j.own() and j.closing       # tắt lúc Nav2 đang chạy qua mode_manager: chờ Nav2 tắt
    j.tick(""); assert not j.own() and not j.closing and [x for x in log if isinstance(x, str)] == ["tắt executive_node", "tắt mode_manager_node"]


def test_nav2_started_right_after_hmi_waits_for_nothing(rig):
    j, t, log, ext, on = rig
    assert j.coming() and started(log) == ["mode_manager_node"]      # bấm bật Nav2 ngay: mở mode_manager trước, Nav2 chọn đúng đường
    on[0] = False; assert not j.coming()


def test_gazebo_opened_after_hmi(rig):
    j, t, log, ext, on = rig; t[0] = 5; j.tick("", False); j.tick("mux", True); assert len(started(log)) == 2       # đang có Nav2: để yên
    j.tick("", True); t[0] = 20; j.tick("", True); assert started(log)[2:] == ["mode_manager_node", "executive_node"] and "use_sim_time:=true" in [a for a in log if isinstance(a, list)][2]


def test_missing_config_says_what_to_run(rig, tmp_path, monkeypatch):
    j, t, log, ext, on = rig; j.modes._params = lambda: ""; t[0] = 5
    j.tick(); assert j.problem == "noconfig" and not log and not j.coming() and "agv_config generate" in JP.note(True, "noconfig", False, False)[0]
    monkeypatch.setattr(JP.ACSP, "robot_id", lambda: "X1"); (tmp_path / "X1").mkdir(); (tmp_path / "X1" / "mode_manager.yaml").write_text("a: 1")
    assert JP.modes_file(str(tmp_path)) == ""                        # thiếu tệp Nav2 đi kèm thì xe sẽ chạy giật
    (tmp_path / "X1" / "nav2_params.yaml").write_text(f"cmd_vel_out_topic: {NR.MUX_TOPIC}"); assert JP.modes_file(str(tmp_path))


@pytest.fixture
def win(qapp, monkeypatch):  # noqa: F811
    from agv_hmi.ui.main_window import MainWindow
    w = MainWindow(role="engineer"); w.sent, w.asked = [], []
    w.exec_action_signal.connect(lambda a, p: w.sent.append((a, json.loads(p)))); w.answer = True
    monkeypatch.setattr(w.control, "_ask", lambda h, t, y: (w.asked.append(t), w.answer)[1])
    w._acs_state, w._acs_seen = "online", time.monotonic()
    yield w
    w.close()


def job(w, st=1, src="ACS", station="N1"): w.on_exec_mission({"state": st, "order_id": "O1" if st else "", "source": src, "station": station, "order_type": "MOVE", "step": 0, "total": 3, "detail": ""})


def test_take_control_during_acs_job(win):
    w = win; w._exec_seen = time.monotonic(); w.on_exec_mode("AUTO", "ACS_AUTO"); job(w, station="ELV_A@F2")
    w.answer = False; w._banner_take_local(); assert not w.sent and "thang" in w.asked[0]
    w.answer = True; w._banner_take_local(); assert w.sent == [("SET_AUTHORITY", {"authority": "LOCAL_HMI"})]
    w.on_exec_mode("AUTO", "LOCAL_HMI"); assert w.control._want is None


def test_run_route_while_acs_has_the_robot(win, monkeypatch, qapp):  # noqa: F811
    w = win; w._exec_seen = time.monotonic(); w.on_exec_mode("AUTO", "ACS_AUTO"); job(w, 0); ran = []
    monkeypatch.setattr(w, "_ensure_nav_running", lambda p="": ran.append(p) or (False, "x")); monkeypatch.setattr(w, "_preflight", lambda: True)
    wps = [{"label": "0", "x": 1, "y": 1, "tasks": []}]
    w.answer = False; w._run_navigation_mission(wps, "m"); assert not ran and not w.sent               # không đụng tới Nav2 đang chạy cho ACS
    w.answer = True; w._run_navigation_mission(wps, "m"); assert not ran and w.sent[0][0] == "SET_AUTHORITY"
    w._exec_seen = time.monotonic(); w.on_exec_mode("AUTO", "LOCAL_HMI"); t = time.time()
    while time.time() - t < 1 and not ran: qapp.processEvents(); time.sleep(.01)
    assert ran == ["m"]                                              # có quyền rồi thì tự chạy, không phải bấm lại
    w.on_exec_mode("AUTO", "ACS_AUTO"); w._queue_run_active = True; n = len(w.asked); assert not w.control.hold(lambda: None, lambda: None) and len(w.asked) == n       # lịch tự động không giành xe


def test_stop_button_stops_the_acs_job(win):
    w = win; w._exec_seen = time.monotonic(); w.on_exec_mode("AUTO", "ACS_AUTO"); job(w)
    w._on_soft_estop(); assert [a for a, _ in w.sent] == ["SOFT_ESTOP", "CANCEL"] and w._status_state()["soft_stop"] == "local"
    w.on_motor_enable_result(False, False, "__no_service__")         # chạy Gazebo: không hiện hộp thoại che màn hình lúc đang dừng khẩn
    w.on_exec_mode("ESTOP", "ACS_AUTO"); w.sent.clear(); w.on_motor_enable_result(True, False, "__no_service__")
    assert w.sent == [("RELEASE_ESTOP", {})] and not w._soft_stop
    assert w._status_state()["soft_stop"] == "acs"                   # chưa nhả xong, hoặc ACS dừng: vẫn báo đang dừng
    w.on_exec_mode("MANUAL", "ACS_AUTO"); assert not w._status_state()["soft_stop"]


def test_banner_and_switch(win, monkeypatch):
    w = win; b = lambda **k: AP.banner_state(exec_alive=True, acs="online", status={}, **k)
    assert b(authority="LOCAL_HMI", mode="AUTO")["buttons"]["give_acs"] and b(authority="LOCAL_HMI", mode="MANUAL")["buttons"]["give_acs"]
    assert not b(authority="LOCAL_HMI", mode="AUTO", busy=True)["visible"] and not b(authority="ACS_AUTO", mode="AUTO")["buttons"]["give_acs"]
    w._exec_seen = time.monotonic(); w.on_exec_mode("AUTO", "LOCAL_HMI"); w._auth_banner.give_acs.emit(); assert w.sent == [("SET_AUTHORITY", {"authority": "ACS_AUTO"})]
    store = {"acs_on": True}; monkeypatch.setattr(prefs, "get", lambda k, *a: store.get(k)); monkeypatch.setattr(prefs, "set", lambda k, v: store.__setitem__(k, v))
    assert JP.enabled(); w.on_exec_mode("AUTO", "ACS_AUTO"); w.answer = False; job(w); w._settings.jobs_toggled.emit(False); assert JP.enabled()
    w.answer = True; w._exec_seen = time.monotonic(); w.control.set_on(False); assert w.sent[-1][1] == {"authority": "LOCAL_HMI"}
    store["acs_on"] = False; assert not JP.enabled()
