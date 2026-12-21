"""4.23 — node conveyor_dock với ROS giả: lệnh dock/undock/teach/cancel, trạng thái, chờ PIO sẵn sàng."""
import json, math, os, sys
HERE = os.path.dirname(__file__)
sys.path.insert(0, HERE); sys.path.insert(0, os.path.join(HERE, ".."))
import mock_ros as M
M.install()
from agv_docking import conveyor_dock_node as N
from sim_util import World, drive


class T:
    t = 100.0


N.time.monotonic = lambda: T.t


def make(**over):
    M.Node.overrides = dict(over)
    return N.ConveyorDockNode()


def odom(n, pose):
    m = M.Odometry()
    m.pose.pose.position.x, m.pose.pose.position.y = pose[0], pose[1]
    m.pose.pose.orientation.z, m.pose.pose.orientation.w = math.sin(pose[2] / 2), math.cos(pose[2] / 2)
    n.subs["/odom"](m)


def scan(n, world, pose):
    import math as _m
    k = 1440
    m = M.LaserScan(angle_min=-_m.pi, angle_increment=2 * _m.pi / k)
    pts = world.scan(pose)
    # đưa điểm (khung robot) về lại tia: đủ cho test — dùng trực tiếp danh sách điểm
    n._pts, n._scan_t = pts, T.t


def status(n):
    return [json.loads(s.data) for s in n.pubs["/agv/dock/status"].sent]


def run(n, world, pose, steps=4000):
    for _ in range(steps):
        odom(n, pose)
        scan(n, world, pose)
        n.timers[0][1]()
        tw = n.pubs["/cmd_vel"].sent[-1] if n.pubs["/cmd_vel"].sent else M.Twist()
        pose = drive(pose, tw.linear.x, tw.angular.z, 0.05)
        T.t += 0.05
        if n._ctl is None:
            break
    return pose


def test_dock_then_undock_with_pio_ready():
    n = make(profile_json=json.dumps({"target_lateral_m": 0.8, "approach_dist_m": 1.0}))
    w, pose = World(face_y=0.8), (0.0, 0.03, 0.02)
    odom(n, pose)
    n.subs["/agv/dock/command"](M.String(data=json.dumps({"id": "O1:3", "cmd": "dock"})))
    pose = run(n, w, pose, 40)
    assert status(n)[-1]["phase"] == "WAIT_READY"
    io = M.PlcIoState(pio_in_mask=0b10)                 # HO_AVBL
    n.subs["/agv/plc/io_state"](io)
    pose = run(n, w, pose)
    st = status(n)[-1]
    assert st["state"] == "DONE" and st["id"] == "O1:3", st
    assert abs(st["result"]["lateral_err_m"]) <= 0.02 and abs(pose[0] + 1.0) < 0.03
    byp = [json.loads(m.data) for m in n.pubs["/safety_bypass"].sent]
    assert byp and byp[0]["active"] is True and byp[-1]["active"] is False and byp[0]["max_linear"] <= 0.10
    assert byp[0]["rects"][0][2] > 0.3, "chỉ dải bên trái (phía băng tải)"
    n.subs["/agv/dock/command"](M.String(data=json.dumps({"id": "O1:5", "cmd": "undock"})))
    pose = run(n, w, pose)
    assert status(n)[-1]["state"] == "DONE" and abs(pose[0]) < 0.03


def test_teach_and_cancel():
    n = make()
    w, pose = World(face_y=0.75), (0.0, 0.0, 0.0)
    odom(n, pose)
    scan(n, w, pose)
    n.subs["/agv/dock/command"](M.String(data=json.dumps({"id": "t", "cmd": "teach"})))
    st = status(n)[-1]
    assert st["state"] == "TAUGHT" and abs(st["result"]["target_lateral_m"] - 0.75) < 0.01
    n.subs["/agv/dock/command"](M.String(data=json.dumps({"id": "d", "cmd": "dock", "profile": {"require_ready": False}})))
    run(n, w, pose, 5)
    n.subs["/agv/dock/command"](M.String(data=json.dumps({"cmd": "cancel"})))
    assert status(n)[-1]["state"] == "CANCELLED" and n._ctl is None
    assert n.pubs["/cmd_vel"].sent[-1].linear.x == 0.0


def test_sim_mode_blind_ok():
    n = make(sim_mode=True)
    pose = (0.0, 0.0, 0.0)
    odom(n, pose)
    n.subs["/agv/dock/command"](M.String(data=json.dumps({"id": "s", "cmd": "dock"})))
    pose = run(n, World(face_y=20.0), pose)
    assert status(n)[-1]["state"] == "DONE" and abs(pose[0] + 1.0) < 0.03
