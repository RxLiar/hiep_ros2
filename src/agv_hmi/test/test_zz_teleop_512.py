"""5.1.2 — lái tay: chạm joystick khi xe đang tự chạy phải giành được lái; Tiếp tục thì tự về AUTO."""
import json, os, sys, time
os.environ.setdefault("QT_QPA_PLATFORM", "offscreen")
HERE = os.path.dirname(os.path.abspath(__file__)); sys.path.insert(0, os.path.join(HERE, "..")); sys.path.insert(0, HERE)
import pytest
from test_zz_ui_500 import qapp, win          # noqa: F401  (dùng chung cửa sổ)


@pytest.fixture
def T(win, qapp, monkeypatch):                # noqa: F811
    log = []; w = win
    a = [w.mode_request_signal, w.exec_action_signal, w.velocity_signal]
    f = [lambda m: log.append(("mode", m)), lambda x, p: log.append(("act", x)), lambda l, r: log.append(("vel", round(l, 2), round(r, 2)))]
    [s.connect(g) for s, g in zip(a, f)]
    monkeypatch.setattr(w, "_exec_alive", lambda: True); said = []; monkeypatch.setattr(w._toasts, "show_toast", lambda t, *x, **k: said.append(t))
    w._tele.update(on=False, t0=0.0, ask=0.0, say={}); w._auto_wait = None; w._exec_ms = {"state": 0}; w._exec_authority = "LOCAL_HMI"; w._exec_mode = "AUTO"; w._mode_why = ""
    yield w, log, said, monkeypatch
    [s.disconnect(g) for s, g in zip(a, f)]
    w._mission_running = w._mission_paused = w._mission_stuck = w._exec_run = False; w._mission_phase = "idle"; w._exec_ms = {}; w._exec_mode = None; w._auto_wait = None


def test_joystick_takes_over_running_trip(T):
    w, log, said, _ = T; w._mission_running, w._exec_run, w._mission_phase = True, True, "moving"
    w._teleop(0.2, 0.0)
    assert ("act", "PAUSE") in log and ("mode", "MANUAL") in log and log[-1] == ("vel", 0.2, 0.0) and w._mission_paused
    n = len(log); w._teleop(0.2, 0.0); assert log[n:] == [("vel", 0.2, 0.0)], "không hỏi lại liên tục"
    w._teleop(0.0, 0.0); assert log[-1] == ("vel", 0.0, 0.0)


def test_joystick_takes_over_acs_order_and_stuck_trip(T):
    w, log, said, _ = T; w._exec_authority = "ACS_AUTO"; w._exec_ms = {"state": 1}
    w._teleop(0.0, 0.3); assert ("act", "PAUSE") in log and ("mode", "MANUAL") in log
    log.clear(); w._tele["ask"] = 0.0; w._exec_ms = {"state": 6}; w._mission_running = w._mission_stuck = True
    w._teleop(-0.1, 0.0); assert ("act", "PAUSE") not in log and ("mode", "MANUAL") in log and log[-1] == ("vel", -0.1, 0.0)


def test_no_takeover_while_transferring_or_charging(T):
    w, log, said, _ = T
    for st in (3, 4, 8):
        log.clear(); w._exec_ms = {"state": st}; w._teleop(0.3, 0.0); assert log == [("vel", 0.0, 0.0)], st
    assert len(said) == 2


def test_resume_goes_back_to_auto_first(T, qapp):                       # noqa: F811
    w, log, said, mp = T; w._exec_mode = "MANUAL"; w._mission_running = w._mission_paused = w._exec_run = True
    w._resume_mission(); assert ("mode", "AUTO") in log and ("act", "RESUME") not in log
    w.on_exec_mode("AUTO", "LOCAL_HMI"); e = time.time() + 1
    while time.time() < e and ("act", "RESUME") not in log:
        qapp.processEvents()
    assert ("act", "RESUME") in log
    w._exec_mode = "MANUAL"; w._exec_send("RETRY_STEP"); assert w._auto_wait
    w._teleop(0.1, 0.0); assert w._auto_wait is None, "cầm lái lại thì không tự về AUTO nữa"


def test_override_survives_when_stuck_but_not_when_running(T):
    w, *_ = T
    from agv_hmi.ui.safety_override import OVERRIDE
    role, w._role = w._role, "engineer"
    try:
        w._mission_running = w._mission_stuck = True; OVERRIDE._on = True; w._refresh_override()   # đặt thẳng: cửa sổ của test khác cũng nghe công tắc này
        assert OVERRIDE.is_on()
        w._mission_stuck = False; w._refresh_override(); assert not OVERRIDE.is_on()
    finally:
        OVERRIDE.set(False); w._role = role


@pytest.mark.parametrize("d,word", [({"state": "bumper"}, "Cạnh xe"), ({"state": "plc_offline"}, "PLC"), ({"state": "stop"}, "sát vật cản"), ({"state": "ok", "cmd_in": [0, 0]}, "chế độ")])
def test_says_why_robot_does_not_move(T, d, word):
    from agv_hmi.ui import i18n
    w, log, said, _ = T; old = i18n.get_lang(); i18n.set_lang("vi")
    try:
        w._tele.update(on=True, t0=time.monotonic() - 2); w.on_safety_state(json.dumps({"cmd_in": [0.2, 0], "cmd_out": [0, 0], **d})); assert any(word in s for s in said), said
    finally:
        i18n.set_lang(old)
