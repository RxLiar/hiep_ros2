"""4.31 — chạy mượt theo ACS: chuỗi dừng trước nút chưa mở, nối dài đường khi ACS mở thêm mà không dừng, nút thẳng không giảm tốc,
CANCEL gửi muộn không huỷ nhầm order mới, lỗi Nav2 thoáng qua thì thử lại."""
import json, os, sys, types
HERE = os.path.dirname(__file__)
sys.path.insert(0, HERE); sys.path.insert(0, os.path.join(HERE, ".."))
import mock_exec_ros as M
M.install()
from test_executive_node import make_node, mode, run, last_state, nav, acs_action
from test_dock_pass_423 import send
from test_lane_428 import _install_fakes, _accept, _finish, navxy
from test_lane_chain_4281 import _node, jn, path_xy

MS = M.MissionState


def line(released, upto=5, goal=5):
    """N1..N5 cách nhau 5 m trên một đường thẳng; ``released`` nút đầu đã mở; pass_through đúng như ACS 4.31 gửi."""
    out = []
    for i in range(1, upto + 1):
        s = navxy(i, 5.0 * (i - 1), 0.0, released=i <= released)
        s["params"] = {"lane": True, **({"pass_through": True} if i < goal and i + 1 <= released else {})}
        out.append(s)
    return out


def test_path_never_enters_unreleased_node_even_if_flag_says_so():
    steps = [navxy(1, 0.0, 0.0), jn(2, 5.0, 0.0), jn(3, 10.0, 0.0), navxy(4, 15.0, 0.0)]
    steps[3]["released"] = False                                  # cờ pass_through ở bước 3 sai (ACS cũ / lỗi) vẫn phải an toàn
    n = _node(steps); n._pose = (0.0, 0.0); run(n, 0.4)
    assert path_xy(n, 0)[-1] == (10.0, 0.0)


def test_horizon_update_extends_running_path_without_cancel():
    n = _node(line(3)); n._pose = (0.0, 0.0); run(n, 0.4)
    assert len(n.follow_cli.sent) == 1 and path_xy(n, 0)[-1] == (10.0, 0.0)
    gh = _accept(n.follow_cli, 0)
    n._pose = (3.0, 0.0); run(n, 0.2)
    assert len(n.follow_cli.sent) == 1, "chưa mở thêm thì không gửi lại"
    send(n, line(5)); run(n, 0.2)
    assert len(n.follow_cli.sent) == 2 and path_xy(n, 1)[-1] == (20.0, 0.0)
    assert gh.cancelled == 0, "không huỷ goal cũ (huỷ là xe dừng)"
    gh2 = _accept(n.follow_cli, 1)
    _finish(gh, 6)                                                # controller_server báo goal cũ ABORTED vì bị thay
    run(n, 0.4)
    assert last_state(n).state == MS.STATE_EXECUTING and n._nav_status == "RUNNING"
    run(n, 1.0)
    assert len(n.follow_cli.sent) == 2, "không gửi lặp"
    n._pose = (20.0, 0.0); _finish(gh2, 4); run(n, 2.0)
    assert last_state(n).state == MS.STATE_COMPLETED


def test_straight_node_does_not_slow_down_but_corner_does():
    n = _node([navxy(1, 0.0, 0.0), jn(2, 5.0, 0.0), jn(3, 10.0, 0.0), navxy(4, 10.0, 6.0)])
    n._pose = (0.0, 0.0); run(n, 0.4)
    n._pose = (4.8, 0.0); run(n, 0.2)
    assert not [s for s in n.speed_pub.sent if s[0] is False], "nút trên đường thẳng: không giới hạn tốc độ"
    n._pose = (5.4, 0.0); run(n, 0.4)
    n._pose = (9.3, 0.0); run(n, 0.2)
    assert n.speed_pub.sent[-1][0] is False and n.speed_pub.sent[-1][1] < 0.8, "góc cua 90°: có giảm tốc"


def test_late_cancel_of_old_order_does_not_kill_new_one():
    n, _ = make_node(); mode(n, 2)
    send(n, [nav(1), nav(2), nav(3)], oid="MOI")
    acs_action(n, "CANCEL", order_id="CU")
    assert n._order is not None and n._order["order_id"] == "MOI"
    acs_action(n, "CANCEL", order_id="MOI")
    assert n._order is None and n._state == MS.STATE_CANCELLED


def test_cancel_without_order_id_still_works():
    n, _ = make_node(); mode(n, 2)
    send(n, [nav(1), nav(2)], oid="A")
    acs_action(n, "CANCEL")
    assert n._order is None


def _nav_node(**p):
    n, _ = make_node(sim_mode=False, **p); _install_fakes(n); mode(n, 2)
    send(n, [navxy(1, 5.0, 0.0)]); run(n, 0.4)
    return n


def test_nav2_transient_failure_is_retried_then_completes():
    n = _nav_node()
    _finish(_accept(n.nav_cli, 0), 6); run(n, 1.0)
    assert len(n.nav_cli.sent) == 1 and last_state(n).state == MS.STATE_EXECUTING, "chờ nav_retry_s rồi mới gửi lại"
    run(n, 3.0)
    assert len(n.nav_cli.sent) == 2
    _finish(_accept(n.nav_cli, 1), 4); run(n, 0.6)
    assert last_state(n).state == MS.STATE_COMPLETED


def test_nav2_permanent_failure_still_fails():
    n = _nav_node(nav_retry_max=2, nav_retry_s=1.0)
    for i in range(3):
        _finish(_accept(n.nav_cli, i), 6); run(n, 2.0)
    assert len(n.nav_cli.sent) == 3 and last_state(n).state == MS.STATE_FAILED


def test_pause_during_retry_wait_stops_resending():
    n = _nav_node()
    _finish(_accept(n.nav_cli, 0), 6); run(n, 0.4)
    acs_action(n, "PAUSE"); run(n, 6.0)
    assert len(n.nav_cli.sent) == 1 and n._state == MS.STATE_PAUSED
