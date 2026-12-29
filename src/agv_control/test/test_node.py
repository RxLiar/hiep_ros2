"""Smoke test of mode_manager_node with a fake rclpy.   python3 test/test_node.py"""
import os
import sys
import types

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, os.path.dirname(HERE)); sys.path.insert(0, HERE)
import mock_ros as R                                                      # noqa: E402
R.install()
from rclpy.node import Node                                               # noqa: E402
from agv_control import mode_manager_node as MN                           # noqa: E402

OP, ENG = "operator:an", "engineer:hiep"
AUTO, MANUAL, MAINT, FAULT, ESTOP = 0, 1, 2, 3, 4


def make_node(**params):
    Node.sim_time, Node.overrides = 0.0, params
    return MN.build_node_class()()


def run(n, until, step=0.05, per_step=None):
    t = Node.sim_time
    while t < until - 1e-9:
        t = round(t + step, 6)
        Node.sim_time = t
        if per_step:
            per_step(t)
        for _, cb in n.timers:
            cb()


def twist(vx, wz=0.0):
    m = R.Twist(); m.linear.x, m.angular.z = vx, wz
    return m


def odom(v=0.0, w=0.0):
    o = R.Odometry(); o.twist.twist.linear.x, o.twist.twist.angular.z = v, w
    return o


def call(n, svc, **req):
    res = types.SimpleNamespace(accepted=None, reason="")
    n.services[svc](types.SimpleNamespace(**req), res)
    return res.accepted, res.reason


def active(*errs):
    m = R.ActiveErrors()
    for code, cls, blocks in errs:
        m.errors.append(R.ErrorEvent(code=code, error_class=cls, blocks=blocks))
    return m


def last_out(n):
    return n.pubs["/cmd_vel"].sent[-1]


def mode(n):
    return n.pubs["/agv/mode"].sent[-1].mode


def test_starts_in_manual_and_publishes_zero_until_told_otherwise():
    n = make_node()
    run(n, 0.5)
    assert mode(n) == MANUAL
    assert all(m.linear.x == 0.0 and m.angular.z == 0.0 for m in n.pubs["/cmd_vel"].sent)
    assert len(n.pubs["/cmd_vel"].sent) >= 9, "the output topic is published at a constant rate (30 Hz default)"
    assert n.pubs["/agv/heartbeat/mode_manager"].sent


def test_soft_estop_brakes_hard_and_lets_go_when_released():
    """5.5.6"""
    n = make_node(); n.subs["/odometry/filtered"](odom()); run(n, 0.2); assert not n.pubs["/safety_brake"].sent
    call(n, "/agv/estop/soft", engage=True, requested_by="hmi:local"); run(n, 0.5)
    b = n.pubs["/safety_brake"].sent; assert len(b) >= 5 and all('"active": true' in m.data for m in b)
    call(n, "/agv/estop/soft", engage=False, requested_by="hmi:local"); run(n, 1.0); assert '"active": false' in b[-1].data; k = len(b); run(n, 1.5); assert len(b) == k


def test_auto_follows_nav_and_ignores_teleop_and_the_other_way_round():
    n = make_node()
    n.subs["/odometry/filtered"](odom())
    assert call(n, "/agv/mode/set", mode=AUTO, requested_by=OP) == (True, "")
    def feed(t):
        n.subs["/cmd_vel_auto"](twist(0.6)); n.subs["/cmd_vel_teleop"](twist(-0.2))
    run(n, 0.3, per_step=feed)
    assert mode(n) == AUTO and last_out(n).linear.x == 0.6
    assert call(n, "/agv/mode/set", mode=MANUAL, requested_by=OP)[0]
    run(n, 0.6, per_step=feed)
    assert mode(n) == MANUAL and last_out(n).linear.x == -0.2
    run(n, 1.2)                                                         # nobody sends any more
    assert last_out(n).linear.x == 0.0, "teleop silent for 0.3 s -> zero"


def test_the_speed_ceiling_of_the_config_is_enforced():
    n = make_node(max_linear_mps=1.0, max_angular_rps=0.8)
    n.subs["/odometry/filtered"](odom())
    call(n, "/agv/mode/set", mode=AUTO, requested_by=OP)
    run(n, 0.3, per_step=lambda t: n.subs["/cmd_vel_auto"](twist(3.0, 5.0)))
    assert (last_out(n).linear.x, last_out(n).angular.z) == (1.0, 0.8)


def test_a_blocking_error_stops_the_robot_and_auto_is_not_resumed_by_itself():
    n = make_node()
    n.subs["/odometry/filtered"](odom())
    call(n, "/agv/mode/set", mode=AUTO, requested_by=OP)
    feed = lambda t: n.subs["/cmd_vel_auto"](twist(0.6))                  # noqa: E731
    run(n, 0.5, per_step=feed)
    assert last_out(n).linear.x == 0.6
    n.subs["/agv/errors/active"](active(("E001", 1, 3)))                 # the lidar error blocks AUTO and MANUAL
    run(n, 0.8, per_step=feed)
    m = n.pubs["/agv/mode"].sent[-1]
    assert m.mode == FAULT and m.requested_mode == AUTO and m.blocking_errors == ["E001"] and last_out(n).linear.x == 0.0
    n.subs["/agv/errors/active"](active())                               # the error clears
    run(n, 1.2, per_step=feed)
    assert mode(n) == FAULT and last_out(n).linear.x == 0.0, "needs an explicit AUTO request"
    assert call(n, "/agv/mode/set", mode=AUTO, requested_by=OP) == (True, "")
    run(n, 1.4, per_step=feed)
    assert mode(n) == AUTO and last_out(n).linear.x == 0.6


def test_refusals_come_back_with_a_reason_and_are_published():
    n = make_node()
    ok, why = call(n, "/agv/mode/set", mode=AUTO, requested_by=OP)
    assert not ok and "odom" in why and n.pubs["/agv/mode"].sent[-1].reason == why
    n.subs["/odometry/filtered"](odom(0.5))
    ok, why = call(n, "/agv/mode/set", mode=AUTO, requested_by=OP)
    assert not ok and "chuyển động" in why
    n.subs["/odometry/filtered"](odom())
    ok, why = call(n, "/agv/mode/set", mode=MAINT, requested_by=OP)
    assert not ok and "Engineer" in why
    assert call(n, "/agv/mode/set", mode=MAINT, requested_by=ENG)[0] and (run(n, 0.2), mode(n))[1] == MAINT


def test_hardware_estop_and_soft_estop_report_their_errors_and_force_estop():
    n = make_node()
    n.subs["/odometry/filtered"](odom())
    call(n, "/agv/mode/set", mode=AUTO, requested_by=OP)
    n.subs["/agv/estop_hw"](R.Bool(data=True))
    run(n, 0.3, per_step=lambda t: n.subs["/cmd_vel_auto"](twist(0.6)))
    assert mode(n) == ESTOP and last_out(n).linear.x == 0.0
    assert [(m.code, m.state) for m in n.pubs["/agv/errors/report"].sent] == [("E008", 0)]
    n.subs["/agv/estop_hw"](R.Bool(data=False))
    run(n, 0.6)
    assert mode(n) == MANUAL, "after the E-stop: MANUAL, never AUTO"
    assert call(n, "/agv/estop/soft", engage=True, requested_by=OP)[0]
    run(n, 0.9)
    assert mode(n) == ESTOP and ("E018", 0) in [(m.code, m.state) for m in n.pubs["/agv/errors/report"].sent]
    assert call(n, "/agv/estop/soft", engage=False, requested_by=OP)[0]
    run(n, 1.3)
    assert mode(n) == MANUAL and ("E018", 1) in [(m.code, m.state) for m in n.pubs["/agv/errors/report"].sent]
    # a safety-class error (from the error manager) also forces ESTOP
    n.subs["/agv/errors/active"](active(("E008", 2, 3)))
    run(n, 1.5)
    assert mode(n) == ESTOP


def test_teleop_heartbeat_loss_reports_E016_when_required():
    n = make_node(teleop_heartbeat_required=True)
    run(n, 0.2, per_step=lambda t: n.subs["/cmd_vel_teleop"](twist(0.3)))
    assert mode(n) == MANUAL and last_out(n).linear.x == 0.3
    run(n, 1.0)                                                         # the tablet stops talking
    assert ("E016", 0) in [(m.code, m.state) for m in n.pubs["/agv/errors/report"].sent] and last_out(n).linear.x == 0.0
    off = make_node()                                                   # default: not required (until the gateway has a heartbeat)
    run(off, 0.2, per_step=lambda t: off.subs["/cmd_vel_teleop"](twist(0.3))); run(off, 1.0)
    assert off.pubs["/agv/errors/report"].sent == []


if __name__ == "__main__":
    failed = 0
    for name, fn in list(globals().items()):
        if name.startswith("test_") and callable(fn):
            try:
                fn(); print("ok  ", name)
            except Exception as exc:                                  # noqa: BLE001
                import traceback; failed += 1; print("FAIL", name, "->", repr(exc)[:300]); traceback.print_exc(limit=3)
    sys.exit(1 if failed else 0)
