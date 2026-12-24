"""5.2.0 — tay cầm PS5 trên HMI: hiện trạng thái, gác chuyến khi người lái, không cho lái khi đang chuyển hàng, chỉnh trong Cài đặt."""
import json, os, sys
os.environ.setdefault("QT_QPA_PLATFORM", "offscreen")
HERE = os.path.dirname(os.path.abspath(__file__)); sys.path.insert(0, os.path.join(HERE, "..")); sys.path.insert(0, HERE)
import pytest
from test_zz_ui_500 import qapp, win          # noqa: F401
from test_zz_teleop_512 import T              # noqa: F401
from agv_hmi.core.gamepad_view import GamepadView
CFG = {"enabled": True, "v_normal": .5, "v_fast": 1.0, "w_normal": .5, "w_fast": .8, "steer": "right"}
G = lambda **k: json.dumps({"connected": True, "bus": "usb", "battery": 65, "driving": False, "brake": False, "why": "", "detail": "", "host": "xe", "l1": False, "cfg": CFG, **k})


@pytest.fixture
def P(T):                                     # noqa: F811
    w, log, said, mp = T; w.gamepad, w._pad_was = GamepadView(), (False, False, ""); yield T
    w.gamepad, w._pad_was = GamepadView(), (False, False, ""); w._titlebar.set_gamepad(False, None, False)


def test_driving_pauses_trip_but_hmi_sends_no_velocity(P):
    w, log, said, _ = P; w._mission_running, w._mission_phase = True, "moving"; w.on_gamepad(G())
    assert not w._titlebar._pad.isHidden() and w._titlebar._pad.text() == "65%" and any("L1 + R1" in s for s in said) and not w._mission_paused
    w.on_gamepad(G(driving=True)); assert w._mission_paused and ("mode", "MANUAL") in log and not [x for x in log if x[0] == "vel" and x[1:] != (0.0, 0.0)]
    assert w._status_state()["pad"] == "drive"; w.on_gamepad(G(brake=True)); assert w._status_state()["pad"] == "brake"


def test_hold_while_own_trip_transfers(P):
    w, log, said, _ = P; got = []; w.gamepad_hold_signal.connect(got.append); w._mission_running, w._mission_phase = True, "task"
    w._pad_tick(); assert not got; w.on_gamepad(G()); w._pad_tick(); assert got == ["transfer"]
    w.on_gamepad(G(why="transfer")); assert any("chuyển hàng" in s for s in said); w._mission_phase = "moving"; w._pad_tick(); assert len(got) == 1


def test_lost_and_unplugged_are_said(P):
    w, log, said, _ = P; w.on_gamepad(G(driving=True)); w.on_gamepad(G(why="lost")); assert "Mất sóng tay cầm, xe đã dừng" in said
    w.on_gamepad(G(driving=True)); w.on_gamepad(G(connected=False)); assert "Tay cầm đã ngắt, xe đã dừng" in said and w._titlebar._pad.isHidden() and not w._tele["on"]


def test_old_joy_topic_ignored_while_ps5_connected(P):
    w, log, said, _ = P; w.on_gamepad(G()); w.on_joy([0, 1, 0, 0], [0, 0, 0, 0, 1]); assert not log


def test_view_rejects_garbage_and_other_host():
    c = [0.0]; v = GamepadView(lambda: c[0]); assert not v.feed("x") and not v.feed("[]") and v.battery() is None and v.feed(G(battery=True, cfg={"v_fast": "x", "v_normal": 1})) and v.battery() is None
    assert v.cfg()["v_fast"] == 1.0 and v.cfg()["v_normal"] == 1.0; assert not v.feed(G(connected=False, host="laptop")) and v.connected(); c[0] = 3; assert not v.connected()


def test_settings_show_and_send(P, qapp):     # noqa: F811
    from PyQt6.QtTest import QTest
    w, log, said, _ = P; s = w._settings; got = []; w.gamepad_config_signal.connect(got.append); w.on_gamepad(G(cfg={**CFG, "v_normal": .3, "enabled": False, "steer": "left"}))
    assert s._pad_w["v_normal"].value() == .3 and not s._pad_w["enabled"].isChecked() and s._pad_w["steer"].value() == "left" and not got, "chỉ hiện, không tự gửi ngược"
    s._pad_w["v_fast"].setValue(.8); w.on_gamepad(G()); assert s._pad_w["v_fast"].value() == .8, "đang chỉnh thì không bị ghi đè"; QTest.qWait(500); assert got == [{"v_fast": .8}]


def test_take_over_twice_in_one_trip(P):
    w, log, said, _ = P; w._mission_running, w._exec_run, w._mission_phase = True, True, "moving"
    for ph in ("moving", "task"):
        w._mission_phase, w._mission_paused = ph, False; w._exec_apply([("paused",)]); assert w._mission_paused and w._mission_phase == "paused_moving"
        w._exec_apply([("resumed",)]); assert not w._mission_paused and w._mission_phase == ph
    w._mission_phase = "moving"; w._pause_mission(); w._exec_apply([("resumed",)]); w._tele["ask"] = 0; log.clear()
    assert w._teleop_take() and ("act", "PAUSE") in log, "sau Tiếp tục vẫn giành lái được lần nữa"


# ── 5.2.1: HMI tự mở chương trình tay cầm ──
class _Proc:
    def __init__(s, *a, **k): s.a, s.k, s.rc, s.term = a, k, None, 0
    def poll(s): return s.rc
    def terminate(s): s.term += 1; s.rc = 0
    def wait(s, _t): return s.rc


def _prog(tmp_path, find=lambda n: object()):
    from agv_hmi.core.gamepad_proc import GamepadProgram
    c, made = [0.0], []
    def popen(*a, **k): made.append(_Proc(*a, **k)); return made[-1]
    return GamepadProgram(lambda: c[0], popen, find, str(tmp_path / "l" / "g.log")), c, made


def test_program_started_only_when_nobody_runs_it(tmp_path):
    g, c, made = _prog(tmp_path); g.tick(False); c[0] = 9; g.tick(False); assert not made, "chưa đăng nhập: chưa mở"
    g.enable(); g.tick(False); assert not made; c[0] = 14; g.tick(True); c[0] = 17; g.tick(False); assert not made, "đã có bản khác chạy"
    c[0] = 19; g.tick(False); assert len(made) == 1 and made[0].a[0][-1] == "agv_control.gamepad_teleop_node" and made[0].k["env"]["AGV_GAMEPAD_CHILD"] == "1"
    c[0] = 60; g.tick(False); assert len(made) == 1; made[0].rc = 3; g.tick(False); assert g.problem == "busy"; c[0] = 75; g.tick(False); assert len(made) == 2
    made[1].rc = 1; g.tick(False); assert g.problem == "crash"; c[0] = 90; g.tick(False); g.stop(); assert made[2].term == 1; c[0] = 200; g.tick(False); assert len(made) == 3


def test_program_missing_package(tmp_path):
    def none(n): raise ModuleNotFoundError
    g, c, made = _prog(tmp_path, none); g.enable(); c[0] = 5; g.tick(False); assert g.problem == "missing" and not made


def test_hint_when_pad_cannot_be_read(P):
    w, log, said, _ = P; w.on_gamepad(G(connected=False, why="permission")); w.on_gamepad(G(connected=False, why="permission"))
    assert len([s for s in said if "99-tbd-gamepad.rules" in s]) == 1; w.gamepad.program = "crash"; w.gamepad._t = -1e9; assert "gamepad.log" in w.gamepad.status()[0]


def test_r2_pauses_own_trip_without_mode_manager(P):
    w, log, said, _ = P; w._exec_mode = None; w._mission_running, w._mission_phase = True, "moving"; w.on_gamepad(G(brake=True)); assert w._mission_paused
    w._mission_paused, w._mission_phase = False, "task"; said.clear(); w.on_gamepad(G(brake=True)); assert not w._mission_paused and not said


def test_mode_manager_not_confused_with_nav2_behavior_server():
    """behavior_server của Nav2 nghe /cmd_vel_teleop; chỉ mode_manager phát /agv/mode."""
    from types import SimpleNamespace as N
    from agv_hmi.core.nav_runtime import has_mode_manager as f
    assert not f(N(count_subscribers=lambda t: 1, count_publishers=lambda t: 0)) and f(N(count_publishers=lambda t: int(t == "/agv/mode"))) and not f(None)
    src = open(os.path.join(HERE, "..", "agv_hmi", "ros", "ros_node.py"), encoding="utf-8").read(); assert "self._teleop_pub if self._has_mux()" in src
