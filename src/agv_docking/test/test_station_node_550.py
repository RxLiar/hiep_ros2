"""5.5.0 — node conveyor_dock với hồ sơ điểm nhận hàng: quét gương, xem trực tiếp, vào rồi ra, nhắc lại lệnh, huỷ. Tin xem trực tiếp không chen vào /agv/dock/status."""
import json, math, os, sys
HERE = os.path.dirname(os.path.abspath(__file__)); sys.path[:0] = [os.path.join(HERE, ".."), HERE]
import test_dock_node as D
from test_station_550 import Rig, station
from agv_docking import station_geom as G
M, N, T = D.M, D.N, D.T
F = (12.0, 4.0, 2.0)                                       # khung trạm trên bản đồ
sent = lambda n, t: [json.loads(s.data) for s in n.pubs[t].sent]  # noqa: E731


class Sim:
    def __init__(self, st, start):
        self.n = D.make(); self.r = Rig(st, start); self.k = 0; self.seen = 0
        self.n._map_pose = lambda: G.compose(F, self.r.p)

    def cmd(self, **d): self.n.subs["/agv/dock/command"](M.String(data=json.dumps(d)))

    def go(self, sec, until=lambda: False):
        n, r = self.n, self.r
        for _ in range(int(sec * 20)):
            D.odom(n, r.o); self.k += 1
            if self.k % 2:
                n._raw["/front_lidar/scan"] = (T.t, r.scan(), True) ; n._raw_n += 1
                n._pts, n._scan_t = [q[:3] for q in n._raw["/front_lidar/scan"][1]], T.t
            n.timers[0][1](); q = n.pubs["/cmd_vel"].sent; tw = q[-1] if len(q) > self.seen else M.Twist(); self.seen = len(q)
            r.move(tw.linear.x, tw.angular.z, 0.05); T.t += 0.05
            if until(): return True
        return False


def test_scan_watch_dock_undock_cancel():
    st = station("left", xs=(-1.15, -0.95, 0.85, 1.05), x_m=0.05, dist_m=0.7); st["map"] = list(F); st["body"] = [0.9, 0.35]
    s = Sim(st, G.stop_pose(st)); n = s.n
    s.cmd(id="q", cmd="scan_mirrors", side="left", ratio=3.0); assert s.go(5, lambda: any(d["id"] == "q" for d in sent(n, "/agv/dock/watch")))
    r = next(d for d in sent(n, "/agv/dock/watch") if d["id"] == "q"); assert r["state"] == "TAUGHT" and len(r["result"]["points"]) >= 2 and r["result"]["map_pose"]
    assert abs(r["result"]["stop"]["dist_m"] - 0.7) < 0.01
    s.cmd(cmd="watch", station=st, ttl=2.0); s.go(1); w = sent(n, "/agv/dock/watch")[-1]; assert w["state"] == "WATCH" and w["measured"] and math.hypot(w["pose"][0] - .05, w["pose"][1] + .7) < 0.02
    assert not n.pubs["/agv/dock/status"].sent                              # executive không thấy các tin trên
    s.r.p = G.compose(G.entry_start(st), (0.04, -0.03, 0.02))
    s.cmd(id="A", cmd="dock", profile={"station": st}); s.go(1); c = n._ctl
    s.cmd(id="A", cmd="dock", profile={"station": st}); assert n._ctl is c      # nhắc lại cùng mã lệnh: không chạy lại từ đầu
    done = lambda i: any(d["id"] == i and d["state"] != "RUNNING" for d in sent(n, "/agv/dock/status"))  # noqa: E731
    assert s.go(90, lambda: done("A")); d = sent(n, "/agv/dock/status")[-1]; assert d["state"] == "DONE" and abs(d["result"]["x_mm"]) <= 10, d
    e = G.compose(G.inverse(G.stop_pose(st)), s.r.p); assert math.hypot(e[0], e[1]) < 0.013
    for _ in range(3): s.cmd(cmd="watch", station=st, ttl=2.0); s.go(.5)
    assert sent(n, "/agv/dock/status")[-1]["state"] == "DONE"               # tin cuối cùng vẫn là kết quả
    byp = sent(n, "/safety_bypass"); assert byp[-1]["active"] is False and max(b["max_linear"] for b in byp) <= 0.30
    s.cmd(id="B", cmd="undock", profile={"station": st}); s.go(3); s.cmd(id="C", cmd="cancel"); assert n._ctl is None
    tw = n.pubs["/cmd_vel"].sent[-1]; assert tw.linear.x == 0 and tw.angular.z == 0 and sent(n, "/agv/dock/status")[-1]["state"] == "CANCELLED"


def test_no_intensity_is_reported():
    st = station("left"); s = Sim(st, G.stop_pose(st)); full = s.r.scan; s.r.scan = lambda: [q[:2] + (0.0,) for q in full()]
    s.n._raw.clear(); s.cmd(id="q", cmd="scan_mirrors", side="left")
    ok = lambda: any(d["id"] == "q" for d in sent(s.n, "/agv/dock/watch"))  # noqa: E731
    for _ in range(120):
        D.odom(s.n, s.r.o); s.n._raw["/front_lidar/scan"] = (T.t, s.r.scan(), False); s.n._raw_n += 1; s.n._pts = [q[:2] + (0.0,) for q in s.r.scan()]; s.n._scan_t = T.t; s.n.timers[0][1](); T.t += .05
        if ok(): break
    d = sent(s.n, "/agv/dock/watch")[-1]; assert d["state"] == "FAILED" and d["result"].get("no_intensity")


def test_switching_from_merged_to_raw_scans_keeps_data_flowing():
    s = Sim(station("left"), G.stop_pose(station("left"))); n = s.n; T.t = 9000.0
    D.odom(n, s.r.o); n._pts, n._scan_t = [(1, 1, 5.0)], T.t; assert n._landmark_pts() == [(1, 1, 5.0)]                # scan gộp trước
    for k in range(3):
        T.t += .1; n._raw["/front_lidar/scan"] = (T.t, [(k, 0, 9.0)], True); n._raw_n += 1; assert n._landmark_pts() == [(k, 0, 9.0)]; assert n._landmark_pts() is None
    T.t += 1; n._pts, n._scan_t = [(2, 2, 5.0)], T.t; assert n._landmark_pts() == [(2, 2, 5.0)]                       # mất scan gốc thì về scan gộp


def test_leave_only_when_inside_and_uses_last_landmark_fix():
    st = station("left", xs=(-1.15, -0.95, 0.85, 1.05), x_m=0.05, dist_m=0.7); st["map"] = list(F); st["body"] = [0.9, 0.35]; st = G.fit_paths(st, .9, .35)
    s = Sim(st, G.entry_start(st)); n = s.n; last = lambda: sent(n, "/agv/dock/status")[-1]  # noqa: E731
    s.go(.2); s.cmd(id="L0", cmd="leave", profile={"station": st}); assert last()["state"] == "DONE" and n._ctl is None           # ở ngoài: xong ngay
    s.cmd(id="A", cmd="dock", profile={"station": st}); assert s.go(90, lambda: last()["id"] == "A" and last()["state"] == "DONE")
    n._map_pose = lambda: G.compose(F, G.compose(s.r.p, (0.06, -0.05, 0.02)))                                        # bản đồ lệch 8 cm
    assert abs(n._undock_pose(G.normalize(st))[1] - s.r.p[1]) < .012                                                  # vẫn dùng vị trí đo theo tấm phản quang
    s.cmd(id="L1", cmd="leave", profile={"station": st}); assert s.go(60, lambda: last()["id"] == "L1" and last()["state"] != "RUNNING") and last()["state"] == "DONE"
    g = G.chain(st["exit"], G.stop_pose(st)); assert math.hypot(s.r.p[0] - g[0], s.r.p[1] - g[1]) < .08
    n._last_T = None; n._map_pose = lambda: None; s.cmd(id="L2", cmd="leave", profile={"station": st}); assert last()["state"] == "FAILED"
