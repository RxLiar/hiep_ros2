import os, sys
sys.path.insert(0, os.path.join(os.path.dirname(__file__), ".."))
from agv_executive.failover_core import (
    FailoverController, FailoverConfig, StandaloneProgram, ONLINE, SUSPECT, AUTONOMOUS, RESTORING, ISOLATED, UNKNOWN,
    REQUEST_LOCAL_AUTHORITY, REQUEST_ACS_AUTHORITY, START_STANDALONE, STOP_STANDALONE_AFTER_CYCLE, HANDBACK_READY)

BASE = dict(authority="ACS_AUTO", mode_auto=True, mission_idle=True, has_program=True, standalone_running=False)


def ctl(**kw):
    return FailoverController(FailoverConfig(lost_after_s=10, restore_hold_s=10, **kw))


def step(c, t, acs, **over):
    a = dict(BASE); a.update(over)
    return c.update(t, acs=acs, **a)


def test_unknown_until_link_seen():
    c = ctl()
    assert step(c, 0, None) == [] and c.state == UNKNOWN


def test_short_outage_never_triggers_failover():
    c = ctl()
    step(c, 0, "online")
    step(c, 1, "lost"); assert c.state == SUSPECT
    assert step(c, 9.9, "lost") == [] and c.state == SUSPECT
    step(c, 10, "online"); assert c.state == ONLINE


def test_failover_then_standalone_start_once():
    c = ctl()
    step(c, 0, "online"); step(c, 1, "lost")
    assert step(c, 11.5, "lost") == [REQUEST_LOCAL_AUTHORITY] or c.state == AUTONOMOUS
    # authority chưa đổi -> chỉ xin quyền, chưa chạy chương trình
    cmds = step(c, 12, "lost")
    assert START_STANDALONE not in cmds
    # authority đã là LOCAL -> chạy chương trình, không spam
    cmds = step(c, 20, "lost", authority="LOCAL_HMI")
    assert cmds == [START_STANDALONE]
    assert step(c, 21, "lost", authority="LOCAL_HMI") == []


def test_never_starts_program_when_not_auto_or_no_program_or_busy():
    for over in (dict(mode_auto=False), dict(has_program=False), dict(mission_idle=False), dict(standalone_running=True)):
        c = ctl(); step(c, 0, "online"); step(c, 1, "lost"); step(c, 12, "lost")
        assert START_STANDALONE not in step(c, 30, "lost", authority="LOCAL_HMI", **over), over


def test_auto_handback_waits_for_idle_and_hold():
    c = ctl()
    step(c, 0, "online"); step(c, 1, "lost"); step(c, 12, "lost", authority="LOCAL_HMI")
    assert c.state == AUTONOMOUS
    step(c, 20, "online", authority="LOCAL_HMI")                    # ACS về, bắt đầu đếm
    assert c.state == AUTONOMOUS
    step(c, 29, "online", authority="LOCAL_HMI", standalone_running=True)
    assert c.state == AUTONOMOUS                                     # chưa đủ 10 s
    cmds = step(c, 31, "online", authority="LOCAL_HMI", standalone_running=True)
    assert c.state == RESTORING
    cmds = step(c, 32, "online", authority="LOCAL_HMI", standalone_running=True)
    assert cmds == [STOP_STANDALONE_AFTER_CYCLE]
    assert step(c, 40, "online", authority="LOCAL_HMI", standalone_running=True) == []   # còn chạy: không giật quyền
    assert step(c, 41, "online", authority="LOCAL_HMI", mission_idle=False) == []
    assert step(c, 42, "online", authority="LOCAL_HMI") == [REQUEST_ACS_AUTHORITY]
    step(c, 43, "online", authority="ACS_AUTO"); assert c.state == ONLINE


def test_flapping_acs_resets_restore_timer():
    c = ctl()
    step(c, 0, "online"); step(c, 1, "lost"); step(c, 12, "lost", authority="LOCAL_HMI")
    step(c, 20, "online", authority="LOCAL_HMI"); step(c, 25, "lost", authority="LOCAL_HMI")
    step(c, 26, "online", authority="LOCAL_HMI"); step(c, 35, "online", authority="LOCAL_HMI")
    assert c.state == AUTONOMOUS                                     # 9 s liên tục chưa đủ
    step(c, 37, "online", authority="LOCAL_HMI"); assert c.state == RESTORING


def test_restoring_then_lost_again_goes_back_to_autonomous():
    c = ctl()
    step(c, 0, "online"); step(c, 1, "lost"); step(c, 12, "lost", authority="LOCAL_HMI")
    step(c, 20, "online", authority="LOCAL_HMI"); step(c, 31, "online", authority="LOCAL_HMI")
    assert c.state == RESTORING
    step(c, 32, "lost", authority="LOCAL_HMI"); assert c.state == AUTONOMOUS


def test_operator_handback_mode():
    c = ctl(handback_mode="operator")
    step(c, 0, "online"); step(c, 1, "lost"); step(c, 12, "lost", authority="LOCAL_HMI")
    step(c, 20, "online", authority="LOCAL_HMI"); step(c, 31, "online", authority="LOCAL_HMI")
    assert step(c, 32, "online", authority="LOCAL_HMI") == [HANDBACK_READY]
    assert step(c, 50, "online", authority="LOCAL_HMI") == []        # không tự trả
    c.operator_handback()
    assert step(c, 51, "online", authority="LOCAL_HMI") == [REQUEST_ACS_AUTHORITY]


def test_isolated_ignores_acs_and_never_hands_back():
    c = ctl()
    step(c, 0, "online")
    cmds = step(c, 1, "online", isolated=True)
    assert c.state == ISOLATED and cmds == [REQUEST_LOCAL_AUTHORITY]
    for t in (20, 60, 200):
        cmds = step(c, t, "online", isolated=True, authority="LOCAL_HMI")
        assert REQUEST_ACS_AUTHORITY not in cmds
    assert START_STANDALONE in step(c, 300, "online", isolated=True, authority="LOCAL_HMI")


def test_disabled_does_nothing():
    c = FailoverController(FailoverConfig(enabled=False))
    assert step(c, 0, "lost") == [] and step(c, 100, "lost") == []


def test_standalone_program_cycle_logic():
    p = StandaloneProgram()
    assert p.build_order() is None and not p.has_program()
    p.set_program({"name": "Loop A", "repeat": True, "interval_s": 5, "speed_pct": 400,
                   "order": {"order_id": "x", "steps": [{"action": "NAVIGATE", "released": False,
                                                          "pose": {"x": 1, "y": 2}}]}})
    assert p.speed_pct == 100.0
    o = p.start(100.0)
    assert o["order_type"] == "STANDALONE" and o["order_id"].startswith("SA-Loop_A-1-")
    assert o["steps"][0]["released"] is True
    p.on_order_finished(110.0, ok=True)
    assert p.running and p.cycles == 1 and not p.due(114.9) and p.due(115.0)
    p.request_stop_after_cycle(); p.on_order_finished(130.0, ok=True)
    assert not p.running and p.cycles == 2
    p.start(0); p.on_order_finished(1.0, ok=False); assert not p.running


if __name__ == "__main__":
    for n, f in list(globals().items()):
        if n.startswith("test_"):
            f(); print("ok", n)
