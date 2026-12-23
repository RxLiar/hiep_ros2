"""4.28.1 — đi theo làn + qua giao lộ không dừng: MỘT follow_path liền qua các giao lộ (bo góc), bước giao lộ xong khi
xe đã qua góc, giảm tốc trước giao lộ qua /speed_limit; ghé lại giao lộ cũ khi đi về vẫn đi qua đúng nút."""
import math, os, sys, types
HERE = os.path.dirname(__file__)
sys.path.insert(0, HERE); sys.path.insert(0, os.path.join(HERE, ".."))
import mock_exec_ros as M
M.install()
from agv_executive import executive_node as XN
from agv_executive import lane_core as LC
from test_executive_node import make_node, mode, run, last_state, nav
from test_dock_pass_423 import send
from test_lane_428 import _install_fakes, _accept, _finish, navxy

MS = M.MissionState


class SpeedPub:
    def __init__(self):
        self.sent = []

    def publish(self, m):
        self.sent.append((m.percentage, m.speed_limit))


def jn(i, x, y, **p):
    return navxy(i, x, y, params={"pass_through": True, "lane": True, **p})


def _node(steps):
    n, _ = make_node(sim_mode=False)
    _install_fakes(n)
    XN.SpeedLimit = lambda: types.SimpleNamespace(percentage=None, speed_limit=None)
    n.speed_pub = SpeedPub()
    mode(n, 2)
    send(n, steps)
    run(n, 0.4)
    _finish(_accept(n.nav_cli, 0), 4)             # bước đầu: vào làn bằng planner
    return n


def path_xy(n, i):
    return [(p.pose.position.x, p.pose.position.y) for p in n.follow_cli.sent[i][0].path.poses]


def test_chain_one_goal_through_junction_and_revisit():
    # A(stop) -> J(0,0) -> K(0,-10) stop ... rồi về J -> B: hai lượt qua cùng giao lộ J
    steps = [navxy(1, -6.0, 0.0), jn(2, 0.0, 0.0), navxy(3, 0.0, -10.0),
             jn(4, 0.0, 0.0), navxy(5, 8.0, 0.0)]
    n = _node(steps)
    n._pose = (-6.0, 0.0)
    run(n, 0.4)
    assert len(n.follow_cli.sent) == 1 and n._chain["steps"] == [1, 2]
    pts = path_xy(n, 0)
    assert min(math.hypot(x, y) for x, y in pts) < 0.25, "đường bo đi sát tâm giao lộ (≈0.21 m)"
    assert pts[-1] == (0.0, -10.0)
    # xe tới gần giao lộ: giảm tốc tuyệt đối
    n._pose = (-1.0, 0.0); run(n, 0.2)
    assert n.speed_pub.sent and n.speed_pub.sent[-1][0] is False and n.speed_pub.sent[-1][1] < 0.9
    assert last_state(n).current_step_index == 1
    n._pose = (0.15, -0.3); run(n, 0.2)           # đã qua góc
    assert last_state(n).current_step_index == 2 and len(n.follow_cli.sent) == 1, "không gửi goal mới"
    assert n.speed_pub.sent[-1][0] is True, "qua giao lộ xong: trả giới hạn %"
    _finish(_accept(n.follow_cli, 0), 4)          # tới kho K (dừng)
    run(n, 0.4)
    # lượt VỀ: K -> J -> B, J là giao lộ cũ
    assert len(n.follow_cli.sent) == 2 and n._chain["steps"] == [3, 4]
    pts = path_xy(n, 1)
    assert min(math.hypot(x, y) for x, y in pts) < 0.25, "lượt về vẫn đi qua sát giao lộ cũ"
    n._pose = (0.3, 0.1); run(n, 0.2)
    assert last_state(n).current_step_index == 4
    _finish(_accept(n.follow_cli, 1), 4)
    run(n, 0.4)
    assert last_state(n).state == MS.STATE_COMPLETED


def test_chain_finishes_even_if_pass_detection_missed_and_uturn_breaks_chain():
    steps = [navxy(1, -6.0, 0.0), jn(2, 0.0, 0.0), jn(3, 0.0, -5.0), navxy(4, 0.0, -10.0)]
    n = _node(steps)
    n._pose = (-6.0, 0.0)
    run(n, 0.4)
    assert n._chain["steps"] == [1, 2, 3]
    _finish(_accept(n.follow_cli, 0), 4)          # tới đích cuối, chưa thấy pose qua các góc
    run(n, 1.0)
    assert last_state(n).state == MS.STATE_COMPLETED and len(n.follow_cli.sent) == 1
    # quay đầu tại J: không bo được -> chuỗi dừng ở J (tới tâm, quay)
    steps = [navxy(1, -6.0, 0.0), jn(2, 0.0, 0.0), navxy(3, -6.0, 0.0)]
    n2 = _node(steps)
    n2._pose = (-6.0, 0.0)
    run(n2, 0.4)
    assert n2._chain is None and path_xy(n2, 0)[-1] == (0.0, 0.0)


def test_blocked_mid_chain_retries_from_current_and_pause_releases_limit():
    steps = [navxy(1, -6.0, 0.0), jn(2, 0.0, 0.0), jn(3, 0.0, -5.0), navxy(4, 5.0, -5.0)]
    n = _node(steps)
    n._pose = (-6.0, 0.0)
    run(n, 0.4)
    n._pose = (0.1, -0.4); run(n, 0.2)
    assert last_state(n).current_step_index == 2
    _finish(_accept(n.follow_cli, 0), 6)          # vật cản trên làn giữa J và J2
    run(n, 0.4)
    assert n._nav_status in ("BLOCKED", "RUNNING") and last_state(n).state == MS.STATE_EXECUTING
    n._pose = (0.0, -2.0)
    run(n, 2.2)
    assert len(n.follow_cli.sent) == 2 and n._chain["steps"] == [2, 3], "thử lại: chuỗi dựng từ bước hiện tại"
    pts = path_xy(n, 1)
    assert abs(pts[0][0]) < 1e-9 and abs(pts[0][1] + 2.0) < 1e-9
    n._pose = (0.0, -4.5); run(n, 0.2)
    assert n._corner_limit is not None
    import json
    n.subs["/agv/hmi/instant_action_raw"](M.String(data=json.dumps({"action_type": "PAUSE"})))
    run(n, 0.2)
    assert n._corner_limit is None and n._chain is None


def test_corner_speed_profile():
    assert abs(LC.corner_speed(0.0, 0.3, 0.3) - 0.3) < 1e-9
    assert LC.corner_speed(5.0, 0.3, 0.3) > 1.5
    assert LC.passed_corner((0.2, -0.3), (0, 0), (1, 0), (0, -1))
    assert not LC.passed_corner((-0.5, 0.0), (0, 0), (1, 0), (0, -1))
    assert not LC.passed_corner((0.5, -5.0), (0, 0), (1, 0), (0, -1)), "xa giao lộ: không tính"
