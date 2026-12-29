"""Tests of agv_control logic (no ROS) including the end-to-end chain error -> mode -> velocity.
    python3 test/test_control.py     (needs ../agv_diagnostics next to this package for the pipeline test)"""
import os
import sys

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, os.path.dirname(HERE))
sys.path.insert(0, os.path.join(os.path.dirname(os.path.dirname(HERE)), "agv_diagnostics"))
from agv_control import mode_core as M, mux_core as X          # noqa: E402

ENG, OP = "engineer:hiep", "operator:an"


def stationary(m):
    m.set_speed(0.0, 0.0)
    return m


def mgr(**kw):
    return stationary(M.ModeManager(**kw))


# ------------------------------------------------------------------ modes
def test_boot_in_manual_never_auto():
    assert M.ModeManager().snapshot().mode == M.MANUAL
    try:
        M.ModeManager(initial=M.AUTO); raise AssertionError
    except ValueError:
        pass


def test_normal_transitions():
    m = mgr()
    assert m.request(M.AUTO, OP) == (True, "") and m.effective() == M.AUTO
    assert m.request(M.MANUAL, OP)[0] and m.effective() == M.MANUAL
    assert m.request(M.FAULT, OP)[0] is False and m.request(M.ESTOP, OP)[0] is False


def test_auto_and_maintenance_need_a_stationary_robot_but_manual_does_not():
    m = M.ModeManager()
    ok, why = m.request(M.AUTO, OP)
    assert not ok and "odom" in why
    m.set_speed(0.4, 0.0)
    assert not m.request(M.AUTO, OP)[0] and "chuyển động" in m.snapshot().reason
    assert m.request(M.MANUAL, OP)[0], "taking over by hand is always possible"
    m.set_speed(0.0, 0.0); m.request(M.AUTO, OP); m.set_speed(0.5, 0.0)
    assert m.request(M.MANUAL, OP)[0] and m.effective() == M.MANUAL, "switching to MANUAL while driving is allowed"


def test_maintenance_is_for_engineers_only():
    m = mgr()
    ok, why = m.request(M.MAINTENANCE, OP)
    assert not ok and "Engineer" in why
    assert m.request(M.MAINTENANCE, ENG)[0] and m.effective() == M.MAINTENANCE


def test_a_blocking_error_gives_fault_and_auto_is_not_resumed_by_itself():
    m = mgr(); m.request(M.AUTO, OP)
    m.set_errors(["E001"], ["E001"], [])
    s = m.snapshot()
    assert s.mode == M.FAULT and s.requested == M.AUTO and s.blocking_errors == ["E001"]
    m.set_errors([], [], [])
    assert m.effective() == M.FAULT, "the error cleared but AUTO must be asked for again"
    ok, _ = m.request(M.AUTO, OP)
    assert ok and m.effective() == M.AUTO


def test_request_auto_is_refused_while_the_error_is_still_there():
    m = mgr(); m.request(M.AUTO, OP)
    m.set_errors(["E003"], [], [])
    assert m.effective() == M.FAULT
    ok, why = m.request(M.AUTO, OP)
    assert not ok and "E003" in why
    assert m.request(M.MANUAL, OP)[0] and m.effective() == M.MANUAL, "E003 only blocks AUTO: drive it out by hand"


def test_manual_comes_back_by_itself_when_a_manual_blocking_error_clears():
    m = mgr()
    m.set_errors([], ["E016"], [])
    assert m.effective() == M.FAULT
    m.set_errors([], [], [])
    assert m.effective() == M.MANUAL


def test_maintenance_ignores_stop_errors_but_not_safety_errors():
    m = mgr(); m.request(M.MAINTENANCE, ENG)
    m.set_errors(["E001"], ["E001"], [])
    assert m.effective() == M.MAINTENANCE
    m.set_errors(["E001"], ["E001"], ["E008"])
    assert m.effective() == M.ESTOP


def test_estop_sources_and_the_way_out():
    m = mgr(); m.request(M.AUTO, OP)
    m.set_hw_estop(True)
    assert m.effective() == M.ESTOP and not m.snapshot().transition_allowed
    assert not m.request(M.MANUAL, OP)[0]
    ok, why = m.soft_estop(False, OP)
    m.set_hw_estop(False)
    assert m.effective() == M.MANUAL, "after the E-stop the robot is in MANUAL, not AUTO"
    assert m.soft_estop(True, OP)[0] and m.effective() == M.ESTOP
    assert m.soft_estop(False, OP)[0] and m.effective() == M.MANUAL
    m.request(M.AUTO, OP); m.set_hw_estop(True)
    assert m.soft_estop(False, OP) == (False, "E-stop cứng vẫn đang nhấn")


def test_safety_error_keeps_estop_until_it_is_acknowledged():
    m = mgr()
    m.set_errors([], [], ["E008"])
    assert m.effective() == M.ESTOP and m.snapshot().blocking_errors == ["E008"]
    m.set_errors([], [], [])
    assert m.effective() == M.MANUAL


def test_soft_release_reports_a_remaining_safety_error():
    m = mgr(); m.soft_estop(True, OP); m.set_errors([], [], ["E008"])
    ok, note = m.soft_estop(False, OP)
    assert ok and "E008" in note and m.effective() == M.ESTOP


# ------------------------------------------------------------------ mux
def mux():
    return X.default_mux(max_linear=1.0, max_reverse=0.5, max_angular=0.8, nav_timeout_s=0.5, teleop_timeout_s=0.3,
                         teleop_heartbeat_required=True)


def test_only_the_source_of_the_mode_is_passed_on():
    x = mux(); x.feed("nav", 0.6, 0.1, 0.0); x.feed("teleop", -0.2, 0.3, 0.0)
    o = x.select(M.AUTO, 0.1)
    assert (o.vx, o.wz, o.source) == (0.6, 0.1, "nav")
    o = x.select(M.MANUAL, 0.1)
    assert (o.vx, o.wz, o.source) == (-0.2, 0.3, "teleop")
    for mode in (M.FAULT, M.ESTOP):
        o = x.select(mode, 0.1)
        assert (o.vx, o.wz) == (0.0, 0.0) and "không cho phép" in o.reason


def test_a_silent_source_becomes_zero_after_its_timeout():
    x = mux(); x.feed("nav", 0.6, 0.0, 0.0)
    assert x.select(M.AUTO, 0.4).vx == 0.6
    o = x.select(M.AUTO, 0.7)
    assert o.vx == 0.0 and "im lặng" in o.reason and not o.source_lost, "Nav2 is allowed to be idle"
    assert x.select(M.MANUAL, 0.7).reason == "chưa nhận lệnh nào"


def test_output_is_clamped_and_nan_is_zero():
    x = mux()
    x.feed("nav", 5.0, -9.0, 0.0)
    o = x.select(M.AUTO, 0.1)
    assert (o.vx, o.wz) == (1.0, -0.8)
    x.feed("nav", -5.0, 0.0, 0.2); assert x.select(M.AUTO, 0.3).vx == -0.5, "reverse limit"
    x.feed("nav", float("nan"), 0.1, 0.4); o = x.select(M.AUTO, 0.5)
    assert (o.vx, o.wz) == (0.0, 0.0)
    x.feed("nav", float("inf"), 0.1, 0.6); assert x.select(M.AUTO, 0.7).vx == 0.0


def test_teleop_heartbeat_loss_is_flagged_only_after_it_was_alive():
    x = mux()
    assert not x.select(M.MANUAL, 0.0).source_lost
    x.feed("teleop", 0.1, 0.0, 1.0)
    assert not x.select(M.MANUAL, 1.1).source_lost
    o = x.select(M.MANUAL, 1.5)
    assert o.source_lost and o.vx == 0.0
    x.select(M.AUTO, 2.0); x.select(M.MANUAL, 2.1)
    assert not x.select(M.MANUAL, 3.0).source_lost, "entering the mode again resets the memory"


def test_unknown_source_in_the_mode_table_is_refused():
    try:
        X.CmdVelMux([X.SourceCfg("nav", 0.5)], {M.AUTO: "nav", M.MANUAL: "ghost"}, 1, 0.5, 0.8); raise AssertionError
    except ValueError:
        pass


# ------------------------------------------------------------------ the acceptance chain of phase 2
def test_unplug_the_lidar_E001_robot_stops_and_it_is_logged():
    """Lidar silent -> watchdog -> E001 -> mode FAULT -> mux output zero -> row in the error log with its context."""
    from agv_diagnostics import catalog, error_core, watchdog_core
    from agv_diagnostics.error_log import ErrorLog
    cat = catalog.load_catalog()
    log = ErrorLog(":memory:")
    modes = mgr()
    mx = X.default_mux(1.0, 0.5, 0.8)
    em = error_core.ErrorManager(cat, context_fn=lambda: {"mode": M.NAME[modes.effective()], "config_hash": "d3a4e4669947"})
    wd = watchdog_core.Watchdog(watchdog_core.rules_from_list([
        {"name": "front_lidar", "code": "E001", "topic": "/front_lidar/scan", "type": "sensor_msgs/msg/LaserScan",
         "timeout_s": 1.0, "grace_s": 5.0}]), start=0.0)
    modes.request(M.AUTO, OP)
    now, driven = 0.0, []
    while now < 12.0:
        if now < 6.0:
            wd.feed("front_lidar", now)                          # the lidar works until t = 6 s (cable pulled)
        mx.feed("nav", 0.8, 0.0, now)                            # Nav2 keeps asking to drive
        for code, (present, detail) in wd.by_code(now).items():
            for ev in em.report(code, present, now, detail=detail, source="watchdog") + em.tick(now):
                log.record(ev, wall_time=1_700_000_000 + now)
        modes.set_errors(em.blocking("auto"), em.blocking("manual"), em.safety_codes())
        driven.append((now, mx.select(modes.effective(), now).vx, M.NAME[modes.effective()]))
        now = round(now + 0.1, 3)
    assert all(v == 0.8 for t, v, mode in driven if t < 6.9), "drives while the lidar is alive"
    first_stop = next(t for t, v, mode in driven if t >= 6.0 and v == 0.0)
    assert first_stop <= 8.2, f"robot stopped {first_stop - 6.0:.1f} s after the cable was pulled"
    assert driven[-1][1:] == (0.0, "FAULT")
    rows = log.query(code="E001")
    assert len(rows) == 1 and rows[0]["state"] == error_core.RAISED
    assert rows[0]["context"]["config_hash"] == "d3a4e4669947" and "front_lidar" in rows[0]["detail"]
    # the lidar comes back: E001 clears by itself, but the robot does NOT restart AUTO by itself
    for step in range(100):
        t = 12.0 + step * 0.1
        wd.feed("front_lidar", t); mx.feed("nav", 0.8, 0.0, t)
        for code, (present, detail) in wd.by_code(t).items():
            em.report(code, present, t, detail=detail); em.tick(t)
        modes.set_errors(em.blocking("auto"), em.blocking("manual"), em.safety_codes())
    assert em.active_codes() == [] and modes.effective() == M.FAULT, "needs an explicit AUTO request"
    assert mx.select(modes.effective(), 22.0).vx == 0.0
    assert modes.request(M.AUTO, OP)[0] and mx.select(modes.effective(), 22.0).vx == 0.8


if __name__ == "__main__":
    failed = 0
    for name, fn in list(globals().items()):
        if name.startswith("test_") and callable(fn):
            try:
                fn(); print("ok  ", name)
            except Exception as exc:                                  # noqa: BLE001
                failed += 1; print("FAIL", name, "->", repr(exc)[:400])
    sys.exit(1 if failed else 0)


def test_a_stop_pressed_at_the_robot_is_only_released_at_the_robot():
    """5.5.6"""
    from agv_control import mode_core as MC
    m = MC.ModeManager()
    m.soft_estop(True, "hmi:local"); m.soft_estop(True, "acs:engineer:an")
    assert m.soft_estop(False, "acs:engineer:an") == (False, "stop_local") and m.effective() == MC.ESTOP
    assert m.soft_estop(False, "hmi:local")[0] and m.effective() == MC.MANUAL
    m.soft_estop(True, "acs:engineer:an"); assert m.soft_estop(False, "acs:engineer:an")[0]      # ACS dừng thì ACS nhả được
    m.soft_estop(True, "acs:engineer:an"); assert m.soft_estop(False, "hmi:local")[0]             # người ở xe cũng nhả được
