"""4.23 — executive: bước DOCK_CONVEYOR/UNDOCK_CONVEYOR (qua node agv_docking) và đi qua điểm không dừng."""
import json, os, sys, types
HERE = os.path.dirname(__file__)
sys.path.insert(0, HERE); sys.path.insert(0, os.path.join(HERE, ".."))
import mock_exec_ros as M
M.install()
from agv_executive import executive_node as XN
from agv_executive import order_schema as osch
from test_executive_node import Clock, make_node, mode, msgs, run, last_state, nav

MS = M.MissionState


def send(n, steps, oid="D1"):
    n.subs["/agv/acs/link"](M.String(data=json.dumps({"state": "online"})))
    n.subs["/agv/acs/order_raw"](M.String(data=json.dumps({"order_id": oid, "order_type": "MOVE", "steps": steps})))


def dock_steps():
    return [nav(1), {"step_id": "S2", "action": "DOCK_CONVEYOR", "station_id": "ST1",
                     "params": {"profile": {"side": "left", "approach_dist_m": 1.0}}},
            {"step_id": "S3", "action": "UNDOCK_CONVEYOR", "station_id": "ST1", "params": {"profile": {}}}]


def test_schema():
    osch.parse_order({"order_id": "x", "order_type": "MOVE", "steps": dock_steps()})
    bad = dock_steps()
    bad[1]["params"]["profile"] = "x"
    try:
        osch.parse_order({"order_id": "x", "order_type": "MOVE", "steps": bad})
        assert False
    except osch.OrderError:
        pass


def test_sim_mode_runs_dock_steps():
    n, _ = make_node()
    mode(n, 2)
    send(n, dock_steps())
    run(n, 10)
    assert last_state(n).state == MS.STATE_COMPLETED
    cmds = msgs(n, "/agv/dock/command")
    assert [c["cmd"] for c in cmds] == ["dock", "undock"] and cmds[0]["id"] == "D1:1"
    assert cmds[0]["profile"]["approach_dist_m"] == 1.0


def test_real_mode_waits_dock_status_and_fails_with_code():
    n, _ = make_node(sim_mode=False)
    n.nav_cli = None
    mode(n, 2)
    send(n, dock_steps()[1:])
    run(n, 1)
    assert last_state(n).current_step_index == 0
    jid = msgs(n, "/agv/dock/command")[-1]["id"]
    n.subs["/agv/dock/status"](M.String(data=json.dumps({"id": jid, "state": "RUNNING", "phase": "APPROACH"})))
    run(n, 1)
    assert "APPROACH" in n._detail
    n.subs["/agv/dock/status"](M.String(data=json.dumps({"id": jid, "state": "DONE"})))
    run(n, 1)
    assert last_state(n).current_step_index == 1
    jid2 = msgs(n, "/agv/dock/command")[-1]["id"]
    n.subs["/agv/dock/status"](M.String(data=json.dumps({"id": jid2, "state": "FAILED", "error_code": "D03",
                                                         "detail": "lệch ngang 3 cm"})))
    run(n, 1)
    s = last_state(n)
    assert s.state == MS.STATE_FAILED and s.error_code == "E040"


def test_dock_timeout_cancels():
    n, _ = make_node(sim_mode=False, dock_timeout_s=5.0)
    n.nav_cli = None
    mode(n, 2)
    send(n, dock_steps()[1:2])
    run(n, 7)
    assert last_state(n).error_code == "E041" and msgs(n, "/agv/dock/command")[-1]["cmd"] == "cancel"


class _Fut:
    def __init__(self, val=None):
        self.cbs, self.val = [], val

    def add_done_callback(self, cb):
        self.cbs.append(cb)

    def result(self):
        return self.val


class _GH:
    accepted = True

    def __init__(self):
        self.res = _Fut()

    def get_result_async(self):
        return self.res

    def cancel_goal_async(self):
        pass


class _Nav:
    def __init__(self):
        self.sent = []

    def server_is_ready(self):
        return True

    def send_goal_async(self, goal):
        f = _Fut()
        self.sent.append((goal, f))
        return f


def test_pass_through_chains_goals_and_ignores_old_result():
    Pose = lambda: types.SimpleNamespace(position=types.SimpleNamespace(x=0.0, y=0.0),
                                         orientation=types.SimpleNamespace(z=0.0, w=1.0))
    XN.NavigateToPose = types.SimpleNamespace(Goal=lambda: types.SimpleNamespace(pose=None))
    XN.PoseStamped = lambda: types.SimpleNamespace(header=types.SimpleNamespace(frame_id="", stamp=None), pose=Pose())
    n, _ = make_node(sim_mode=False)
    n.nav_cli = _Nav()
    mode(n, 2)
    steps = [nav(1, x=2.0, params={"pass_through": True, "lane": False}), nav(2, x=4.0), nav(3, x=6.0)]
    send(n, steps)
    run(n, 0.4)
    assert len(n.nav_cli.sent) == 1
    gh1 = _GH()
    n.nav_cli.sent[0][1].val = gh1
    n.nav_cli.sent[0][1].cbs[0](n.nav_cli.sent[0][1])
    n._pose = (1.0, 0.0)
    run(n, 0.4)
    assert len(n.nav_cli.sent) == 1, "còn xa (1 m > 0.6 m): chưa gửi goal kế"
    n._pose = (1.6, 0.0)
    run(n, 0.4)
    assert len(n.nav_cli.sent) == 2 and last_state(n).current_step_index == 1, "gần điểm đi qua: gửi luôn goal kế"
    gh1.res.val = types.SimpleNamespace(status=6)            # Nav2 huỷ goal cũ khi bị thay
    for cb in gh1.res.cbs:
        cb(gh1.res)
    run(n, 0.4)
    assert last_state(n).state == MS.STATE_EXECUTING, "kết quả của goal cũ bị bỏ qua"
    n._pose = (3.8, 0.0)
    run(n, 0.4)
    assert len(n.nav_cli.sent) == 2, "điểm 2 không phải điểm đi qua: chờ Nav2 báo xong"


def test_pass_through_switch_distance_follows_rpp_lookahead_427_2():
    """4.27.2: đổi goal ở khoảng = tốc độ × 1.5 s (tầm nhìn RPP), kẹp [0.6, 2.5] m; bù /amcl_pose phát thưa bằng odom."""
    from test_executive_node import Clock
    Pose = lambda: types.SimpleNamespace(position=types.SimpleNamespace(x=0.0, y=0.0),
                                         orientation=types.SimpleNamespace(z=0.0, w=1.0))
    XN.NavigateToPose = types.SimpleNamespace(Goal=lambda: types.SimpleNamespace(pose=None))
    XN.PoseStamped = lambda: types.SimpleNamespace(header=types.SimpleNamespace(frame_id="", stamp=None), pose=Pose())
    n, _ = make_node(sim_mode=False)
    n.nav_cli = _Nav()
    mode(n, 2)
    assert n.pass_look_t == 1.5 and n.pass_max == 2.5
    send(n, [nav(1, x=10.0, params={"pass_through": True, "lane": False}), nav(2, x=10.0, y=-10.0)])
    run(n, 0.4)
    gh = _GH(); n.nav_cli.sent[0][1].val = gh; n.nav_cli.sent[0][1].cbs[0](n.nav_cli.sent[0][1])

    def odom(v):
        n._on_odom(types.SimpleNamespace(twist=types.SimpleNamespace(twist=types.SimpleNamespace(
            linear=types.SimpleNamespace(x=v)))))

    def pose(x):
        n._on_pose(types.SimpleNamespace(pose=types.SimpleNamespace(pose=types.SimpleNamespace(
            position=types.SimpleNamespace(x=x, y=0.0), orientation=types.SimpleNamespace(z=0.0, w=1.0)))))

    odom(0.0)
    assert n._pass_switch_m() == 0.6, "đứng yên / không có odom: như cũ 0.6 m"
    odom(1.0)
    assert abs(n._pass_switch_m() - 1.5) < 1e-9
    odom(2.0)
    assert n._pass_switch_m() == 2.5, "kẹp theo max_lookahead_dist của RPP"
    odom(1.0); pose(8.0)                          # còn 2 m > 1.5 m
    run(n, 0.2)
    assert len(n.nav_cli.sent) == 1
    odom(1.0); pose(8.3)                          # còn 1.7 m, AMCL chưa phát thêm; 0.4 s sau xe đã đi thêm ~0.4 m
    run(n, 0.4); odom(1.0)
    run(n, 0.2)
    assert len(n.nav_cli.sent) == 2 and last_state(n).current_step_index == 1, "bù odom: đổi goal đúng lúc"
    Clock.t += 5.0                                # odom cũ (> 1 s) -> bỏ, về 0.6 m
    assert n._pass_switch_m() == 0.6


def test_pause_cancels_goal_accepted_late_427_3():
    """4.27.3: bấm Tạm dừng khi goal vừa gửi mà Nav2 chưa chấp nhận -> khi chấp nhận phải huỷ ngay (trước: xe chạy tiếp)."""
    Pose = lambda: types.SimpleNamespace(position=types.SimpleNamespace(x=0.0, y=0.0),
                                         orientation=types.SimpleNamespace(z=0.0, w=1.0))
    XN.NavigateToPose = types.SimpleNamespace(Goal=lambda: types.SimpleNamespace(pose=None))
    XN.PoseStamped = lambda: types.SimpleNamespace(header=types.SimpleNamespace(frame_id="", stamp=None), pose=Pose())
    n, _ = make_node(sim_mode=False)
    n.nav_cli = _Nav()
    mode(n, 2)
    send(n, [nav(1, x=5.0), nav(2, x=9.0)])
    run(n, 0.4)
    assert len(n.nav_cli.sent) == 1
    n.subs["/agv/hmi/instant_action_raw"](M.String(data=json.dumps({"action_type": "PAUSE"})))
    run(n, 0.2)
    assert last_state(n).state == MS.STATE_PAUSED
    gh = _GH(); gh.cancelled = 0
    gh.cancel_goal_async = lambda: setattr(gh, "cancelled", gh.cancelled + 1)
    n.nav_cli.sent[0][1].val = gh
    for cb in n.nav_cli.sent[0][1].cbs:                   # Nav2 chấp nhận MUỘN
        cb(n.nav_cli.sent[0][1])
    assert gh.cancelled == 1 and n._nav_goal_handle is None
    n.subs["/agv/hmi/instant_action_raw"](M.String(data=json.dumps({"action_type": "RESUME"})))
    run(n, 0.4)
    assert len(n.nav_cli.sent) == 2, "Tiếp tục: gửi lại goal mới"
    gh2 = _GH()
    n.nav_cli.sent[1][1].val = gh2
    for cb in n.nav_cli.sent[1][1].cbs:
        cb(n.nav_cli.sent[1][1])
    assert n._nav_goal_handle is gh2
