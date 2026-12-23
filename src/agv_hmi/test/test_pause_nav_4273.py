"""4.27.3 — Tạm dừng phải huỷ được goal đang chạy: kết quả "bị thay" của goal CŨ không xoá goal hiện tại;
goal Nav2 chấp nhận MUỘN sau khi đã bấm dừng thì bị huỷ ngay. Kiểu qua giao lộ mặc định trong order."""
import sys
import types

import pytest


class _Fut:
    def __init__(self):
        self.cbs, self.val = [], None

    def add_done_callback(self, cb):
        self.cbs.append(cb)

    def result(self):
        return self.val

    def done(self, val):
        self.val = val
        for cb in self.cbs:
            cb(self)


class _GH:
    def __init__(self):
        self.accepted, self.cancelled, self.res = True, 0, _Fut()

    def cancel_goal_async(self):
        self.cancelled += 1

    def get_result_async(self):
        return self.res


@pytest.fixture()
def nc(monkeypatch):
    class AC:
        def __init__(self, *a, **k):
            self.sent = []

        def wait_for_server(self, timeout_sec=0):
            return True

        def send_goal_async(self, goal, feedback_callback=None):
            f = _Fut()
            self.sent.append(f)
            return f

    def mod(name, **kw):
        m = types.ModuleType(name)
        m.__dict__.update(kw)
        monkeypatch.setitem(sys.modules, name, m)

    mod("action_msgs"); mod("action_msgs.msg", GoalStatus=types.SimpleNamespace(STATUS_SUCCEEDED=4))
    P = lambda: types.SimpleNamespace(header=types.SimpleNamespace(), pose=types.SimpleNamespace(
        position=types.SimpleNamespace(), orientation=types.SimpleNamespace()))
    mod("geometry_msgs"); mod("geometry_msgs.msg", PoseStamped=P)
    mod("nav2_msgs"); mod("nav2_msgs.action", NavigateToPose=types.SimpleNamespace(Goal=lambda: types.SimpleNamespace()))
    mod("rclpy"); mod("rclpy.action", ActionClient=AC); mod("rclpy.node", Node=object)
    monkeypatch.delitem(sys.modules, "agv_hmi.ros.nav_client", raising=False)
    from agv_hmi.ros.nav_client import NavClient
    node = types.SimpleNamespace(get_logger=lambda: types.SimpleNamespace(error=print, warn=print),
                                 get_clock=lambda: types.SimpleNamespace(now=lambda: types.SimpleNamespace(to_msg=lambda: 0)))
    return NavClient(node)


def test_old_result_does_not_clear_current_goal(nc):
    r = []
    nc.send_goal(0, 0, on_result=r.append)
    g1 = _GH(); nc._client.sent[0].done(g1)
    nc.send_goal(5, 0, on_result=r.append)          # goal kế (đi qua giao lộ)
    g2 = _GH(); nc._client.sent[1].done(g2)
    g1.res.done(types.SimpleNamespace(status=6))     # goal cũ báo "bị thay" SAU khi goal mới đã chạy
    assert nc._current_goal_handle is g2, "trước 4.27.3: bị xoá -> Tạm dừng không huỷ được gì"
    assert nc.cancel_goal() and g2.cancelled == 1


def test_goal_accepted_after_pause_is_cancelled(nc):
    r = []
    nc.send_goal(0, 0, on_result=r.append)
    assert nc.cancel_goal(), "goal đang chờ Nav2 chấp nhận cũng tính là đã huỷ"
    g = _GH(); nc._client.sent[0].done(g)            # Nav2 chấp nhận muộn
    assert g.cancelled == 1 and r == [False] and nc._current_goal_handle is None


def test_order_junction_default_and_option(tmp_path, monkeypatch):
    from agv_hmi.core import order_builder as OB, prefs
    wps = [{"x": 0.0, "y": 0.0, "name": "J", "type": "junction", "tasks": []},
           {"x": 0.0, "y": 5.0, "name": "W", "type": "work", "tasks": [{"type": "wait", "duration": 1}]}]
    prefs.set("route_junction_pass", False)
    st = OB.route_to_order(wps, order_id="A")["steps"]
    assert not st[0].get("params", {}).get("pass_through"), "mặc định: đi tới tâm giao lộ"
    prefs.set("route_junction_pass", True)
    st = OB.route_to_order(wps, order_id="B")["steps"]
    assert st[0]["params"]["pass_through"] is True
    prefs.set("route_junction_pass", False)
