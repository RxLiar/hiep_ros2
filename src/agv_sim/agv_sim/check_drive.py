"""check_drive — bài kiểm tra chạy xe trên xe giả: bám làn, dừng đúng điểm, cua, vật cản, tạm dừng, cập 4 băng tải.

    ros2 run agv_sim check_drive [--nhanh]
Mỗi dòng in số đo thật (so với vị trí thật của xe giả) và ĐẠT / KHÔNG. Mã thoát 0 khi đạt hết."""
import json
import math
import sys
import threading
import time

import rclpy
from agv_interfaces.msg import MissionState, ModeState
from agv_interfaces.srv import SetAuthority, SetMode
from geometry_msgs.msg import PoseWithCovarianceStamped
from rclpy.executors import SingleThreadedExecutor
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile
from std_msgs.msg import String
from std_srvs.srv import SetBool

from agv_sim.world import CONV, NODES

PROFILE = {"side": "right", "approach": "reverse", "approach_dist_m": 1.0, "target_lateral_m": 0.80, "target_angle_rad": 0.0}
END = (MissionState.STATE_COMPLETED, MissionState.STATE_FAILED, MissionState.STATE_CANCELLED)


def wrap(a):
    return math.atan2(math.sin(a), math.cos(a))


class Tester(Node):
    def __init__(self):
        super().__init__("check_drive")
        self.truth, self.amcl, self.ms, self.mode, self.safety = [], [], None, None, {}
        latched = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL)
        self.create_subscription(String, "/sim/truth", lambda m: self.truth.append(json.loads(m.data)), 100)
        self.create_subscription(PoseWithCovarianceStamped, "/amcl_pose", self._amcl, 10)
        self.create_subscription(MissionState, "/agv/mission/state", lambda m: setattr(self, "ms", m), 10)
        self.create_subscription(ModeState, "/agv/mode", lambda m: setattr(self, "mode", m), latched)
        self.create_subscription(String, "/safety_state", lambda m: setattr(self, "safety", json.loads(m.data)), 10)
        self.ctl_pub = self.create_publisher(String, "/sim/ctl", 10)
        self.order_pub = self.create_publisher(String, "/agv/hmi/order_raw", 10)
        self.act_pub = self.create_publisher(String, "/agv/hmi/instant_action_raw", 10)
        self.mode_cli = self.create_client(SetMode, "/agv/mode/set")
        self.auth_cli = self.create_client(SetAuthority, "/agv/authority/set")

    def _amcl(self, m):
        if self.truth:
            self.amcl.append((m.pose.pose.position.x - self.truth[-1][1], m.pose.pose.position.y - self.truth[-1][2]))

    def ctl(self, **d):
        self.ctl_pub.publish(String(data=json.dumps(d)))

    def action(self, a):
        self.act_pub.publish(String(data=json.dumps({"action_type": a, "requested_by": "check_drive"})))

    def pose(self):
        return self.truth[-1][1:4]

    def speed(self):
        return abs(self.truth[-1][4])

    def call(self, cli, req):
        if not cli.wait_for_service(timeout_sec=5.0):
            return None
        f, t = cli.call_async(req), time.time()
        while not f.done() and time.time() - t < 5:
            time.sleep(0.02)
        return f.result() if f.done() else None

    def place(self, x, y, yaw):
        """đặt xe, cho AMCL biết vị trí, vào AUTO"""
        t = time.time()
        while (not self.truth or self.ctl_pub.get_subscription_count() < 1) and time.time() - t < 10:
            time.sleep(0.1)
        if not self.truth:
            raise SystemExit("Không thấy xe giả: chạy  ros2 launch agv_sim xe_gia.launch.py  trước")
        self.ctl(obst=[])
        self.ctl(pose=[x, y, yaw])
        time.sleep(0.6)
        for _ in range(12):
            k = len(self.amcl)
            self.ctl(init=1)
            time.sleep(1.5)
            if len(self.amcl) > k and math.hypot(*self.amcl[-1]) < 0.3:
                break
        t = time.time()
        while self.safety.get("localization") not in ("ok", "degraded") and time.time() - t < 15:
            time.sleep(0.2)
        if self.mode is None or self.mode.dispatch_authority != ModeState.AUTHORITY_LOCAL_HMI:
            self.call(self.auth_cli, SetAuthority.Request(authority=ModeState.AUTHORITY_LOCAL_HMI, requested_by="check_drive"))
        for _ in range(10):
            r = self.call(self.mode_cli, SetMode.Request(mode=ModeState.MODE_AUTO, requested_by="check_drive"))
            if r is not None and r.accepted:
                return
            time.sleep(0.5)
        raise SystemExit(f"Không vào được AUTO: {getattr(r, 'reason', 'mode_manager không trả lời')}")


def nav(names):
    """các bước NAVIGATE như ACS 4.31 gửi: hướng theo chiều đi, đi qua không dừng"""
    P, out = [NODES[n] for n in names], []
    for i, n in enumerate(names):
        a, b = (P[i], P[i + 1]) if i + 1 < len(P) else (P[i - 1], P[i])
        out.append({"action": "NAVIGATE", "station_id": n, "pose": {"x": P[i][0], "y": P[i][1], "yaw": math.atan2(b[1] - a[1], b[0] - a[0])},
                    "params": {"lane": True, **({"pass_through": True} if i + 1 < len(P) else {})}})
    return out


def drive(n, steps, tmax=150.0, each=None, ahead=8.0):
    """gửi order, mở dần các bước như ACS"""
    oid, i0, t0, idx, sent, res = f"KT{int(time.time() * 1000)}", len(n.truth), time.time(), 0, None, "QUÁ GIỜ"
    for k, s in enumerate(steps):
        s["step_id"], s["released"] = f"S{k + 1}", False
    while time.time() - t0 < tmax:
        m = n.ms
        if m is not None and m.order_id == oid:
            idx = max(idx, int(m.current_step_index))
            if m.state in END:
                res = "xong" if m.state == MissionState.STATE_COMPLETED else m.detail
                break
        d, p = 0.0, n.pose()
        for k in range(idx, len(steps)):
            if steps[k]["action"] == "NAVIGATE":
                q = steps[k]["pose"]
                d += math.hypot(q["x"] - p[0], q["y"] - p[1])
                p = (q["x"], q["y"])
                if d > ahead and k > idx + 1:
                    break
            steps[k]["released"] = True
        view = [dict(s, params={a: b for a, b in s["params"].items() if a != "pass_through" or
                                (k + 1 < len(steps) and steps[k + 1]["released"])}) for k, s in enumerate(steps)]
        js = json.dumps({"order_id": oid, "order_type": "MOVE", "steps": view})
        if js != sent:
            n.order_pub.publish(String(data=js))
            sent = js
        if each:
            each(time.time() - t0)
        time.sleep(0.25)
    if res != "xong":
        n.action("CANCEL")
    time.sleep(1.0)
    return res, n.truth[i0:]


def lane_dev(tr, names, skip=1.0):
    P = [NODES[k] for k in names]
    corners = [P[i] for i in range(1, len(P) - 1) if abs((P[i][0] - P[i - 1][0]) * (P[i + 1][1] - P[i][1])
                                                        - (P[i][1] - P[i - 1][1]) * (P[i + 1][0] - P[i][0])) > 0.1]
    worst = 0.0
    for q in tr:
        x, y = q[1], q[2]
        if any(math.hypot(x - c[0], y - c[1]) < skip for c in corners):
            continue
        best = 9.0
        for (ax, ay), (bx, by) in zip(P, P[1:]):
            L = math.hypot(bx - ax, by - ay)
            u = max(0.0, min(1.0, ((x - ax) * (bx - ax) + (y - ay) * (by - ay)) / L / L))
            best = min(best, math.hypot(x - ax - u * (bx - ax), y - ay - u * (by - ay)))
        worst = max(worst, best)
    return worst


def stops(tr):
    """số lần dừng giữa đường (bỏ đầu / cuối)"""
    mv = [i for i, q in enumerate(tr) if abs(q[4]) > 0.05]
    k, still = 0, False
    for q in tr[mv[0]:mv[-1]] if mv else []:
        s = abs(q[4]) < 0.02 and abs(q[5]) < 0.05
        k += s and not still
        still = s
    return k


def main(args=None):
    rclpy.init(args=args)
    n = Tester()
    ex = SingleThreadedExecutor()
    ex.add_node(n)
    threading.Thread(target=ex.spin, daemon=True).start()
    rows = []
    motor = n.create_client(SetBool, "/motor_enable")          # chỉ có khi chạy với keya:=true
    if motor.wait_for_service(timeout_sec=3.0):
        r = n.call(motor, SetBool.Request(data=True))
        print(f"\nNode KEYA: {r.message if r else 'không trả lời'}")

    def row(name, checks):
        """checks: [(tên, giá trị, đạt?)]"""
        ok = all(c[2] for c in checks)
        rows.append(ok)
        print(("  ĐẠT    " if ok else "  KHÔNG  ") + f"{name:<34}" + " · ".join(
            f"{a} {b}" + ("" if c else " (!)") for a, b, c in checks), flush=True)

    fast = "--nhanh" in sys.argv
    R = [f"R{i:02d}" for i in range(28)]
    print("\nKiểm tra chạy xe trên xe giả (số đo so với vị trí thật)\n")

    # 1. đường dài có cua
    names = R[0:15] if not fast else R[8:13]
    x, y = NODES[names[0]]
    n.place(x, y, 0.0)
    res, tr = drive(n, nav(names))
    time.sleep(3.0)
    p, g, vmax = n.pose(), NODES[names[-1]], max(abs(q[4]) for q in tr)
    creep = math.hypot(p[0] - tr[-1][1], p[1] - tr[-1][2])
    row("Đường dài, qua góc cua", [("kết quả", res, res == "xong"), ("lệch làn", f"{lane_dev(tr, names):.2f} m", lane_dev(tr, names) <= 0.15),
                                  ("dừng giữa đường", stops(tr), stops(tr) == 0), ("tốc độ cao nhất", f"{vmax:.2f} m/s", vmax <= 0.86),
                                  ("lệch đích", f"{math.hypot(p[0] - g[0], p[1] - g[1]):.2f} m", math.hypot(p[0] - g[0], p[1] - g[1]) <= 0.12),
                                  ("tự trôi sau khi tới", f"{creep:.2f} m", creep <= 0.05)])

    # 2. vật cản bất ngờ
    S = {}

    def obst(t):
        x = n.pose()[0]
        if "on" not in S and x > 4.0:
            S["on"], S["ox"] = t, x + 4.5
            n.ctl(obst=[[x + 4.5, 0.0, 0.3]])
        elif "on" in S and "off" not in S and t - S["on"] > 15:
            S["off"], S["gap"] = t, S["ox"] - 0.3 - x - 0.9
            n.ctl(obst=[])
        elif "off" in S and "go" not in S and n.speed() > 0.2:
            S["go"] = t
    n.place(0.0, 0.0, 0.0)
    res, tr = drive(n, nav(R[0:6]), 90, obst)
    gap, back = S.get("gap", -1.0), S.get("go", 99.0) - S.get("off", 0.0)
    row("Vật cản trên làn, rồi bỏ đi", [("kết quả", res, res == "xong"), ("khe dừng", f"{gap:.2f} m", 0.10 <= gap <= 1.5),
                                       ("chạy lại sau", f"{back:.1f} s", back <= 6.0)])

    # 3. tạm dừng / tiếp tục
    P = {}

    def pause(t):
        if "a" not in P and n.pose()[0] > 4.0:
            P["a"] = t
            n.action("PAUSE")
        elif "a" in P and "b" not in P and t - P["a"] > 5:
            P["b"], P["v"] = t, n.speed()
            n.action("RESUME")
    n.place(0.0, 0.0, 0.0)
    res, tr = drive(n, nav(R[0:4]), 60, pause)
    row("Tạm dừng 5 s rồi tiếp tục", [("kết quả", res, res == "xong"), ("tốc độ khi tạm dừng", f"{P.get('v', 9):.2f} m/s", P.get("v", 9) < 0.02)])

    # 4. băng tải
    for st, a, b in (("SA", "R00", "R02"), ("SB", "R02", "R04"), ("SC", "R14", "R16"), ("SD", "R16", "R18"))[:2 if fast else 4]:
        cx, fy, d = CONV[st]
        D = {}

        def watch(t):
            m = n.ms
            if m is not None and "WAIT @" in m.detail:
                D["p"] = n.pose()
        into, out = nav([a, st + "i", st]), nav([st, st + "o", b])[1:]
        dock = lambda act: {"action": act, "station_id": st, "params": {"profile": PROFILE}}      # noqa: E731
        steps = into + [dock("DOCK_CONVEYOR"), {"action": "WAIT", "station_id": st, "params": {"seconds": 2}}, dock("UNDOCK_CONVEYOR")] + out
        yaw0 = 0.0 if d > 0 else math.pi
        n.place(*NODES[a], -math.pi / 2 if d > 0 else math.pi / 2)
        res, tr = drive(n, steps, 120, watch)
        if "p" in D:
            px, py, pw = D["p"]
            lat, lon, ang = abs(py - fy) - 0.80, px - cx, math.degrees(wrap(pw - yaw0))
            row(f"Cập băng tải {st}", [("kết quả", res, res == "xong"), ("ngang", f"{lat * 100:+.1f} cm", abs(lat) <= 0.02),
                                      ("dọc", f"{lon * 100:+.1f} cm", abs(lon) <= 0.03), ("góc", f"{ang:+.2f}°", abs(ang) <= 0.6)])
        else:
            row(f"Cập băng tải {st}", [("kết quả", res, False)])

    print(f"\n{sum(rows)}/{len(rows)} bài đạt.\n")
    sys.stdout.flush()
    import os
    os._exit(0 if all(rows) else 1)


if __name__ == "__main__":
    main()
