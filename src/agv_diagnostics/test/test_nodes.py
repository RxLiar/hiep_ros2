"""Smoke tests of the ROS wrappers (error_manager, comm_health, battery_monitor) with a fake rclpy.
    python3 test/test_nodes.py"""
import math
import os
import sys
import tempfile
import types

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, os.path.dirname(HERE)); sys.path.insert(0, HERE)
import mock_ros as R                                                      # noqa: E402
R.install()
from rclpy.node import Node                                               # noqa: E402
from agv_diagnostics import battery_monitor_node as BN, comm_health_node as CN, error_manager_node as EN   # noqa: E402

LOCAL, OP, ENG = "local:reset_button", "operator:an", "engineer:hiep"


def make_node(builder, **params):
    Node.sim_time, Node.overrides = 0.0, params
    return builder.build_node_class()()


def run(node, until, step=0.1, per_step=None):
    t = Node.sim_time
    while t < until - 1e-9:
        t = round(t + step, 6)
        Node.sim_time = t
        if per_step:
            per_step(t)
        for _, cb in node.timers:
            cb()


def codes(pub, state=None):
    return [(m.code, m.state) for m in pub.sent if state is None or m.state == state]


def test_error_manager_unplugged_lidar_is_raised_logged_and_published():
    d = tempfile.mkdtemp()
    wd = os.path.join(d, "watchdogs.yaml")
    open(wd, "w").write("watchdogs:\n- {name: front_lidar, code: E001, topic: /front_lidar/scan, type: sensor_msgs/msg/LaserScan, timeout_s: 1.0, grace_s: 2.0}\n")
    n = make_node(EN, log_path=os.path.join(d, "e.db"), watchdogs_file=wd)
    assert "/front_lidar/scan" in n.subs
    n.subs["/agv/config_info"](R.ConfigInfo(config_hash="d3a4e4669947"))
    n.subs["/agv/mode"](R.ModeState(mode=0))
    alive = {"on": True}
    def lidar(t):
        if alive["on"] and t < 6.0:
            n.subs["/front_lidar/scan"](R.LaserScan())
    run(n, 9.0, per_step=lidar)
    raised = codes(n.pubs["/agv/errors/event"], R.ErrorEvent.STATE_RAISED)
    assert raised == [("E001", 0)], raised
    ev = n.pubs["/agv/errors/event"].sent[0]
    assert ev.source == "watchdog" and "front_lidar" in ev.detail and ev.config_hash == "d3a4e4669947" and ev.error_class == 1 and ev.blocks == 3
    active = n.pubs["/agv/errors/active"].sent[-1]
    assert [e.code for e in active.errors] == ["E001"]
    row = n.log.query(code="E001")[0]
    assert row["context"]["mode"] == "AUTO" and row["context"]["config_hash"] == "d3a4e4669947"
    assert n.pubs["/agv/heartbeat/error_manager"].sent, "heartbeat is published"
    run(n, 14.0, per_step=lambda t: n.subs["/front_lidar/scan"](R.LaserScan()))       # the lidar is back
    assert codes(n.pubs["/agv/errors/event"], R.ErrorEvent.STATE_CLEARED) == [("E001", 1)]
    assert [e.code for e in n.pubs["/agv/errors/active"].sent[-1].errors] == []


def test_error_manager_reports_acknowledge_and_unknown_codes():
    n = make_node(EN, log_path=os.path.join(tempfile.mkdtemp(), "e.db"))
    rep = lambda code, state, detail="": n.subs["/agv/errors/report"](R.ErrorEvent(code=code, state=state, detail=detail, source="test"))   # noqa: E731
    rep("E004", 0, "path blocked")
    rep("E999", 0)                                                              # unknown: ignored with a warning
    run(n, 0.5)
    assert codes(n.pubs["/agv/errors/event"]) == [("E004", 0)]
    assert any("E999" in line for _, line in n.get_logger().lines)
    rep("E009", 0, "no answer")
    run(n, 1.5, per_step=lambda t: rep("E009", 0, "no answer"))
    assert "E009" in [e.code for e in n.pubs["/agv/errors/active"].sent[-1].errors]
    res = R.SetMode and types.SimpleNamespace(accepted=None, reason="")
    n.services["/agv/errors/acknowledge"](types.SimpleNamespace(code="E009", operator_name=OP), res)
    assert res.accepted is False and "vẫn còn" in res.reason
    run(n, 5.0, per_step=lambda t: rep("E009", 1))                              # cause gone
    waiting = [m for m in n.pubs["/agv/errors/active"].sent[-1].errors if m.code == "E009"]
    assert waiting and waiting[0].state == R.ErrorEvent.STATE_WAITING_ACK
    res = types.SimpleNamespace(accepted=None, reason="")
    n.services["/agv/errors/acknowledge"](types.SimpleNamespace(code="E009", operator_name=OP), res)
    assert res.accepted is True
    assert "E009" not in [e.code for e in n.pubs["/agv/errors/active"].sent[-1].errors]
    assert codes(n.pubs["/agv/errors/event"], R.ErrorEvent.STATE_ACKNOWLEDGED) == [("E009", 2)]


def test_error_manager_localization_and_wheel_faults():
    n = make_node(EN, log_path=os.path.join(tempfile.mkdtemp(), "e.db"), overcurrent_a=20.0)
    pose = R.PoseWithCovarianceStamped(); pose.pose.covariance[0] = 1.0; pose.pose.covariance[7] = 0.5
    wheels = R.WheelState(left_fault_code=0x0005, left_current_a=25.0)
    def feed(t):
        n.subs["/amcl_pose"](pose); n.subs["/agv/wheel_state"](wheels)
    run(n, 3.0, per_step=feed)
    raised = {c for c, s in codes(n.pubs["/agv/errors/event"], R.ErrorEvent.STATE_RAISED)}
    assert raised == {"E003", "E005", "E010"}, raised
    assert n.ctx["pose"] == [0.0, 0.0, 0.0]


def test_comm_health_publishes_links_and_reports_link_errors():
    d = tempfile.mkdtemp(); f = os.path.join(d, "comm_rules.yaml")
    open(f, "w").write("stale_after_s: 3.0\ngrace_s: 5.0\nexpected_links: [can:keya]\nrules:\n- {link: 'can:keya', code: E009}\n- {link: 'opcua:*', code: E013}\n")
    n = make_node(CN, comm_rules_file=f)
    link = R.CommLink(name="opcua:ST_A", protocol="opcua", state=1, last_rx_age_s=0.1, rx_count=3)
    run(n, 2.0, step=1.0, per_step=lambda t: n.subs["/agv/comm/link"](link))
    health = n.pubs["/agv/comm/health"].sent[-1]
    assert {l.name: l.state for l in health.links} == {"can:keya": 0, "opcua:ST_A": 1}
    assert n.pubs["/agv/errors/report"].sent == [], "nothing wrong yet (can:keya is still in its start-up grace)"
    run(n, 8.0, step=1.0, per_step=lambda t: n.subs["/agv/comm/link"](link) if t < 4 else None)
    reps = {(m.code, m.state) for m in n.pubs["/agv/errors/report"].sent}
    assert ("E009", 0) in reps and ("E013", 0) in reps, reps                      # never reported / went silent


def test_battery_monitor_low_critical_and_bms_lost():
    n = make_node(BN, comm_timeout_s=3.0)
    st = R.BatteryState(voltage=25.0, current=-3.0, percentage=0.18)
    n.subs["/battery_state"](st)
    run(n, 3.0, step=0.5, per_step=lambda t: n.subs["/battery_state"](st))
    out = n.pubs["/agv/battery"].sent[-1]
    assert abs(out.percentage - 0.18) < 1e-6
    assert [(m.code, m.state) for m in n.pubs["/agv/errors/report"].sent] == [("E301", 0)], "low only; E302/E007 absent"
    st2 = R.BatteryState(voltage=24.0, percentage=0.08)
    run(n, 6.0, step=0.5, per_step=lambda t: n.subs["/battery_state"](st2))
    rep = [(m.code, m.state) for m in n.pubs["/agv/errors/report"].sent]
    assert ("E302", 0) in rep and ("E301", 1) in rep, rep
    run(n, 12.0, step=0.5)                                                       # BMS silent
    assert ("E007", 0) in [(m.code, m.state) for m in n.pubs["/agv/errors/report"].sent]
    n2 = make_node(BN)
    n2.subs["/battery_state"](R.BatteryState(voltage=25.6))                       # no percentage: estimated from the voltage
    assert 0.0 < n2.pubs["/agv/battery"].sent[-1].percentage < 0.5 and not math.isnan(n2.pubs["/agv/battery"].sent[-1].percentage)


if __name__ == "__main__":
    failed = 0
    for name, fn in list(globals().items()):
        if name.startswith("test_") and callable(fn):
            try:
                fn(); print("ok  ", name)
            except Exception as exc:                                  # noqa: BLE001
                import traceback; failed += 1; print("FAIL", name, "->", repr(exc)[:300]); traceback.print_exc(limit=3)
    sys.exit(1 if failed else 0)
