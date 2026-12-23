"""4.32 — các lỗi tìm ra khi chạy với Nav2 thật: tăng tốc trước cua, trôi quá đích, chạy khi mất định vị, bù điểm chờ docking."""
import json, os, sys, time
HERE = os.path.dirname(__file__)
sys.path.insert(0, HERE); sys.path.insert(0, os.path.join(HERE, ".."))
import mock_exec_ros as M
M.install()
from test_executive_node import make_node, mode, run, last_state, nav, acs_action
from test_dock_pass_423 import send
from test_lane_428 import _install_fakes, navxy
from test_lane_chain_4281 import _node, jn

MS = M.MissionState


def loc(n, state):
    n._on_loc_quality(M.String(data=json.dumps({"state": state})))


def abs_limits(n):
    return [v for pct, v in n.speed_pub.sent if pct is False]


def test_absolute_speed_limit_is_never_above_cruise():
    """/speed_limit tuyệt đối THAY tốc độ hành trình của RPP: gửi 1,2 m/s là xe tăng tốc."""
    n = _node([navxy(1, 0.0, 0.0), jn(2, 5.0, 0.0), jn(3, 10.0, 0.0), navxy(4, 10.0, 6.0)])
    n.cruise = 0.8
    n._pose = (0.0, 0.0); run(n, 0.4)
    for i in range(0, 101, 2):
        n._pose = (i / 10.0, 0.0); run(n, 0.2)
    lim = [v for v in abs_limits(n) if v > 0]
    assert lim and max(lim) < 0.8, lim


def test_slows_down_to_stop_at_goal():
    n = _node([navxy(1, 0.0, 0.0), navxy(2, 10.0, 0.0)])
    n.cruise = 0.8
    n._pose = (0.0, 0.0); run(n, 0.4)
    n._pose = (5.0, 0.0); run(n, 0.2)
    assert not abs_limits(n), "còn xa: chạy hết tốc độ"
    n._pose = (9.2, 0.0); run(n, 0.2)
    v1 = abs_limits(n)[-1]
    n._pose = (9.7, 0.0); run(n, 0.2)
    v2 = abs_limits(n)[-1]
    assert v2 < v1 < 0.8
    assert v1 ** 2 / (2 * 0.3) < 0.8, "với phanh 0,3 m/s² phải dừng kịp trong 0,8 m còn lại"


def test_order_while_localization_lost_is_paused_and_cannot_resume():
    n, _ = make_node(); mode(n, 2); n.sim_mode = False
    loc(n, "lost")
    send(n, [nav(1), nav(2)], oid="A")
    assert n._order is not None and n._state == MS.STATE_PAUSED and "định vị" in n._detail
    acs_action(n, "RESUME")
    assert n._state == MS.STATE_PAUSED, "chưa biết mình ở đâu thì không được chạy tiếp"
    loc(n, "ok")
    assert n._state == MS.STATE_PAUSED, "định vị lại xong vẫn chờ người bấm Tiếp tục"
    acs_action(n, "RESUME")
    assert n._state == MS.STATE_EXECUTING


def test_standing_near_first_pass_through_node_goes_straight_into_the_lane():
    s = [navxy(1, 0.0, 0.0), navxy(2, 5.0, 0.0)]
    s[0]["params"] = {"lane": True, "pass_through": True}; s[1]["params"] = {"lane": True}
    for x0, step, planner in ((0.15, 1, 0), (1.5, 0, 1)):          # lệch 15 cm: vào làn luôn; lệch 1,5 m: phải đi tới nút
        n, _ = make_node(sim_mode=False); _install_fakes(n); mode(n, 2)
        n._pose, n._pose_t = (x0, -0.05), time.monotonic()
        send(n, [dict(x, params=dict(x["params"])) for x in s]); run(n, 0.6)
        assert (n._step_idx, len(n.nav_cli.sent), len(n.follow_cli.sent)) == (step, planner, step), x0


def test_dock_command_carries_the_waiting_point():
    n, _ = make_node(); mode(n, 2)
    send(n, [navxy(1, 12.0, -3.0), {"step_id": 2, "action": "DOCK_CONVEYOR", "node_id": "SB", "params": {"profile": {}}}], oid="D")
    n._step_idx = 1
    w = n._dock_wait_pose()
    assert w and abs(w[0] - 12.0) < 1e-6 and abs(w[1] + 3.0) < 1e-6
    n._step_idx = 0
    assert n._dock_wait_pose() is None
