"""4.28.0 — đi theo làn: follow_path đường thẳng giữa các điểm; gặp vật cản DỪNG CHỜ, thử lại; tuỳ chọn lách / báo kẹt."""
import json, math, os, sys, types
HERE = os.path.dirname(__file__)
sys.path.insert(0, HERE); sys.path.insert(0, os.path.join(HERE, ".."))
import mock_exec_ros as M
M.install()
from agv_executive import executive_node as XN
from agv_executive import lane_core as LC
from agv_executive import order_schema as osch
from test_executive_node import Clock, make_node, mode, run, last_state, nav
from test_dock_pass_423 import _Nav, _GH, send

MS = M.MissionState


# ------------------------------------------------------------------ lõi
def test_lane_start_join_and_path():
    steps = [nav(1, x=0.0), {"step_id": "S9", "action": "WAIT"}, nav(2, x=10.0)]
    assert LC.lane_start(steps, 2, osch.NAV_ACTIONS) == (0.0, 0.0)
    assert LC.lane_start(steps, 0, osch.NAV_ACTIONS) is None
    sw = [nav(1, x=0.0), {"step_id": "S2", "action": "SWITCH_MAP"}, nav(3, x=5.0)]
    assert LC.lane_start(sw, 2, osch.NAV_ACTIONS) is None, "đổi map: không nối làn"
    assert LC.join_point((4.0, 0.3), (0, 0), (10, 0), 0.5) == (4.0, 0.0)
    assert LC.join_point((4.0, 0.8), (0, 0), (10, 0), 0.5) is None, "lệch làn 0.8 m"
    assert LC.join_point((-0.3, 0.0), (0, 0), (10, 0), 0.5) == (0.0, 0.0)
    p = LC.straight_path((0, 0), (0, 10), end_yaw=math.pi)
    assert all(abs(x) < 1e-9 for x, _, _ in p) and abs(p[0][2] - math.pi / 2) < 1e-9 and p[-1] == (0, 10, math.pi)
    assert max(math.hypot(p[i + 1][0] - p[i][0], p[i + 1][1] - p[i][1]) for i in range(len(p) - 1)) <= 0.0501
    assert len(LC.straight_path((1, 1), (1, 1.01), 0.3)) == 2


def test_block_wait_decisions():
    w = LC.BlockWait(retry_s=2, bypass_after_s=0, give_up_s=0)
    w.on_fail(100.0)
    assert w.decide(101.0) == "wait" and w.decide(102.1) == "retry"
    assert LC.BlockWait(2, 0, 0).decide(10_000) in ("wait", "retry"), "0/0: chờ mãi"
    w = LC.BlockWait(2, 30, 60); w.on_fail(0.0)
    assert w.decide(31.0) == "bypass" and w.decide(61.0) == "give_up"


# ------------------------------------------------------------------ executive
class _Goal(types.SimpleNamespace):
    pass


def _install_fakes(n):
    Pose = lambda: types.SimpleNamespace(position=types.SimpleNamespace(x=0.0, y=0.0),
                                         orientation=types.SimpleNamespace(z=0.0, w=1.0))
    XN.NavigateToPose = types.SimpleNamespace(Goal=lambda: _Goal(pose=None, kind="pose"))
    XN.PoseStamped = lambda: types.SimpleNamespace(header=types.SimpleNamespace(frame_id="", stamp=None), pose=Pose())
    XN.FollowPath = types.SimpleNamespace(Goal=lambda: _Goal(path=None, controller_id="", goal_checker_id="", kind="path"))
    XN.NavPath = lambda: types.SimpleNamespace(header=types.SimpleNamespace(frame_id="", stamp=None), poses=[])
    n.nav_cli = _Nav()
    n.follow_cli = _Nav()


def _accept(cli, i):
    gh = _GH(); gh.cancelled = 0
    gh.cancel_goal_async = lambda: setattr(gh, "cancelled", gh.cancelled + 1)
    cli.sent[i][1].val = gh
    for cb in cli.sent[i][1].cbs:
        cb(cli.sent[i][1])
    return gh


def _finish(gh, status):
    gh.res.val = types.SimpleNamespace(status=status)
    for cb in gh.res.cbs:
        cb(gh.res)


def navxy(i, x, y, **kw):
    s = nav(i, x=x, **kw)
    s["pose"]["y"] = y
    return s


def _pose(n, x, y):
    n._pose = (x, y)


def test_first_leg_planner_then_lane_followpath():
    n, _ = make_node(sim_mode=False)
    _install_fakes(n)
    mode(n, 2)
    send(n, [navxy(1, 0.0, 0.0), navxy(2, 0.0, 10.0)])
    _pose(n, -3.0, 2.0)
    run(n, 0.4)
    assert len(n.nav_cli.sent) == 1 and not n.follow_cli.sent, "bước đầu: vào làn bằng navigate_to_pose"
    _finish(_accept(n.nav_cli, 0), 4)
    _pose(n, 0.05, 0.0)
    run(n, 0.4)
    assert len(n.follow_cli.sent) == 1 and n._nav_mode == "lane"
    g = n.follow_cli.sent[0][0]
    xs = [p.pose.position.x for p in g.path.poses]
    ys = [p.pose.position.y for p in g.path.poses]
    assert max(abs(x) for x in xs) < 1e-9, "đường làn thẳng x = 0 (hình chiếu của xe lên làn)"
    assert ys[0] == 0.0 and ys[-1] == 10.0 and g.controller_id == "FollowPath"
    _finish(_accept(n.follow_cli, 0), 4)
    run(n, 0.4)
    assert last_state(n).state == MS.STATE_COMPLETED


def test_off_lane_uses_planner_and_lane_false_param():
    n, _ = make_node(sim_mode=False)
    _install_fakes(n)
    mode(n, 2)
    send(n, [nav(1, x=0.0), nav(2, x=10.0)])
    run(n, 0.4); _finish(_accept(n.nav_cli, 0), 4)
    _pose(n, 3.0, 1.2)                                   # lệch làn 1.2 m
    run(n, 0.4)
    assert len(n.nav_cli.sent) == 2 and not n.follow_cli.sent
    n2, _ = make_node(sim_mode=False)
    _install_fakes(n2)
    mode(n2, 2)
    send(n2, [nav(1, x=0.0), nav(2, x=10.0, params={"lane": False})])
    run(n2, 0.4); _finish(_accept(n2.nav_cli, 0), 4)
    _pose(n2, 0.0, 0.0)
    run(n2, 0.4)
    assert len(n2.nav_cli.sent) == 2 and not n2.follow_cli.sent, "params.lane = False: planner như cũ"


def _blocked_node(params=None):
    n, _ = make_node(sim_mode=False)
    _install_fakes(n)
    mode(n, 2)
    send(n, [nav(1, x=0.0), nav(2, x=10.0, params=params or {})])
    run(n, 0.4); _finish(_accept(n.nav_cli, 0), 4)
    _pose(n, 2.0, 0.0)
    run(n, 0.4)
    _finish(_accept(n.follow_cli, 0), 6)                 # RPP thấy vật cản -> follow_path ABORTED
    run(n, 0.2)
    return n


def test_obstacle_waits_and_retries_never_fails_by_default():
    n = _blocked_node()
    st = last_state(n)
    assert st.state == MS.STATE_EXECUTING and n._nav_status in ("BLOCKED", "RUNNING") and st.error_code == ""
    assert "lane blocked" in n._detail
    run(n, 2.2)
    assert len(n.follow_cli.sent) == 2, "thử lại sau retry_s, vẫn theo làn"
    assert len(n.nav_cli.sent) == 1, "không lách"
    for i in range(1, 30):                               # chặn mãi ~60 s
        _finish(_accept(n.follow_cli, i), 6)
        run(n, 2.2)
    assert last_state(n).state == MS.STATE_EXECUTING and len(n.nav_cli.sent) == 1, "mặc định chờ mãi, không lách"
    k = len(n.follow_cli.sent) - 1
    _finish(_accept(n.follow_cli, k), 4)                 # đường trống: đi tiếp tới đích
    run(n, 0.4)
    assert last_state(n).state == MS.STATE_COMPLETED


def test_bypass_after_and_give_up():
    n = _blocked_node({"lane_bypass_after_s": 5})
    for i in range(1, 3):
        run(n, 2.2)
        _finish(_accept(n.follow_cli, i), 6)
    run(n, 2.2)
    assert len(n.nav_cli.sent) == 2 and n._nav_mode == "free", "sau 5 s: cho lách bằng navigate_to_pose"
    n2 = _blocked_node({"lane_give_up_s": 4})
    run(n2, 2.2); _finish(_accept(n2.follow_cli, 1), 6)
    run(n2, 2.4)
    st = last_state(n2)
    assert st.state == MS.STATE_FAILED and st.error_code == "E043"


def test_pause_while_blocked_and_pass_through_ignored_in_lane():
    n = _blocked_node()
    n.subs["/agv/hmi/instant_action_raw"](M.String(data=json.dumps({"action_type": "PAUSE"})))
    run(n, 3.0)
    assert last_state(n).state == MS.STATE_PAUSED
    k = len(n.follow_cli.sent)
    run(n, 3.0)
    assert len(n.follow_cli.sent) == k, "đang tạm dừng: không tự thử lại"
    n.subs["/agv/hmi/instant_action_raw"](M.String(data=json.dumps({"action_type": "RESUME"})))
    run(n, 0.4)
    assert len(n.follow_cli.sent) == k + 1 and last_state(n).state == MS.STATE_EXECUTING
    n._nav_mode = "lane"
    assert not n._pass_through_ready({"params": {"pass_through": True}})


# ---------------------------------------------------------------- 5.0: người tại xe cho lách + đổi tham số khi đang chạy
def _act(n, a):
    n.subs["/agv/hmi/instant_action_raw"](M.String(data=json.dumps({"action_type": a, "requested_by": "hmi:local"})))


def test_operator_bypass_works_under_acs_authority_only_while_blocked():
    n = _blocked_node(); n._authority = XN.ModeState.AUTHORITY_ACS_AUTO
    _act(n, "BYPASS_LANE"); run(n, 0.4)
    assert n._lane_bypass and "bypass" in n._detail and len(n.nav_cli.sent) == 2 and n._nav_mode == "free"
    m = _blocked_node(); m._authority = XN.ModeState.AUTHORITY_ACS_AUTO; m._lane_wait.reset()
    _act(m, "BYPASS_LANE")
    assert m._lane_wait.bypass_after_s == 0.0, "không có vật cản thì không được cho lách"


def _params(monkeypatch):
    mod = types.ModuleType("rcl_interfaces.msg")
    mod.SetParametersResult = lambda successful=True, reason="": types.SimpleNamespace(successful=successful, reason=reason)
    monkeypatch.setitem(sys.modules, "rcl_interfaces", types.ModuleType("rcl_interfaces")); monkeypatch.setitem(sys.modules, "rcl_interfaces.msg", mod)
    return lambda **k: [types.SimpleNamespace(name=a, value=b) for a, b in k.items()]


def test_live_params_checked_and_applied(monkeypatch):
    P = _params(monkeypatch); n = _blocked_node()
    assert n._on_set_params(P(acs_lost_after_s=25.0, failover_enabled=False, lane_bypass_after_s=12.0)).successful
    assert n._failover.cfg.lost_after_s == 25.0 and n._failover.cfg.enabled is False and n.lane_defaults[1] == 12.0
    r = n._on_set_params(P(acs_lost_after_s=99.0, handback_mode="sai"))
    assert not r.successful and n._failover.cfg.lost_after_s == 25.0, "một giá trị sai thì không áp gì cả"
