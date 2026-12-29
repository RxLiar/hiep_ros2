"""5.5.0 — màn hình cài đặt điểm nhận hàng: hồ sơ, đổi sang order, màn hình, quét gương, chạy thử, bộ chạy dự phòng của HMI."""
import json, math, os, sys
os.environ.setdefault("QT_QPA_PLATFORM", "offscreen")
HERE = os.path.dirname(os.path.abspath(__file__)); sys.path[:0] = [os.path.join(HERE, ".."), HERE]
import pytest
from test_battery_430 import qapp  # noqa: F401
from agv_hmi.core import order_builder as OB, prefs, route_checks as RC, station_geom as G, station_model as SM, waypoint_model as WM

P = {"length_m": 1.8, "width_m": 0.7, "name": "xe", "robot_type": "agv", "lidar_mode": "dual", "lidar_x_m": .9, "lidar_y_m": .35, "lidar_yaw_deg": 45, "lidar2_x_m": -.9, "lidar2_y_m": -.35, "lidar2_yaw_deg": -135,
     "transfer": {"devices": [{"id": 1, "name": "BT1", "flow": "y"}, {"id": 2, "name": "BT2", "flow": "y"}]}}
PTS = [{"id": f"M{i + 1}", "x": x, "y": 0.0, "i": 800.0} for i, x in enumerate((-1.125, -.925, .825, 1.125))]
near = lambda a, b, e=1e-3: all(abs(G.wrap(x - y) if i == 2 else x - y) < e for i, (x, y) in enumerate(zip(a, b)))  # noqa: E731


def scanned(wp=None, pose=(10.9, -3.1, math.pi)):
    wp = wp or {"label": "2", "x": pose[0], "y": pose[1], "type": "work", "node": "n2", "tasks": []}
    st = SM.load(wp, 0.3, P); assert SM.apply_scan(st, {"ok": True, "points": PTS, "stop": {"x_m": .05, "dist_m": .7, "yaw_deg": 0.0}, "map_pose": list(pose)})
    return wp, G.fit_paths(st, .9, .35)


def test_geometry_file_is_the_same_as_on_robot():
    a, b = os.path.join(HERE, "..", "agv_hmi", "core", "station_geom.py"), os.path.join(HERE, "..", "..", "agv_docking", "agv_docking", "station_geom.py")
    if not os.path.exists(b): pytest.skip("không có agv_docking cạnh bên")
    assert open(a, "rb").read() == open(b, "rb").read()


def test_store_and_pose_on_map():
    wp, st = scanned(); assert not SM.errors(st, P) and SM.store(wp, st, P)
    assert near((wp["x"], wp["y"], math.radians(wp["heading"])), (10.9, -3.1, math.pi)) and near(SM.stop_on_map(wp["station"]), (10.9, -3.1, math.pi))
    w = SM.wait_on_map(wp["station"]); assert w[0] > 13 and abs(w[1] + 3.1) < 1e-6                        # chờ phía sau, cùng đường thẳng
    m0 = SM.on_map(st, (PTS[0]["x"], 0, 0)); SM.shift_stop(st, .02, .01); assert near(SM.on_map(st, (PTS[0]["x"], 0, 0)), m0) and st["stop"]["x_m"] == .07        # dời chỗ dừng, gương đứng yên
    x = SM.stop_on_map(st); assert abs(math.hypot(x[0] - 10.9, x[1] + 3.1) - math.hypot(.02, .01)) < 1e-6
    st2 = SM.set_side(st, "right", P); assert near(SM.stop_on_map(st2), SM.stop_on_map(st)) and st2["side"] == "right" and len(st2["landmark"]["points"]) == 4
    bad = SM.load({"x": 1, "y": 2, "tasks": []}, 0, P); w2 = {"x": 1, "y": 2, "tasks": []}; assert not SM.store(w2, bad, P) and SM.of(w2) is None
    st["use"] = False; assert not SM.store(wp, st, P) and SM.of(wp) is None


def test_scan_without_map_pose_uses_hmi_pose():
    st = SM.load({"x": 0, "y": 0, "tasks": []}, 0, P); SM.apply_scan(st, {"ok": True, "points": PTS, "stop": {"x_m": 0, "dist_m": .7, "yaw_deg": 0}, "map_pose": None}, (5, 6, 1.0))
    assert near(SM.stop_on_map(st), (5, 6, 1.0))


def test_order_goes_to_wait_point_then_docks():
    wp, st = scanned(); SM.store(wp, st, P); wp["tasks"] = [{"type": "conveyor", "conveyor_ids": [1], "conveyor_mode": "receive", "side": "left", "dock": {"enabled": True, "side": "left"}}]
    wps = [{"label": "1", "x": 14.0, "y": 0.0, "type": "junction", "node": "n1", "tasks": []}, wp, {"label": "3", "x": 4.0, "y": 0.0, "type": "home", "node": "n3", "tasks": []}]
    o = OB.route_to_order(wps); a = [s["action"] for s in o["steps"]]; assert a == ["NAVIGATE", "NAVIGATE", "DOCK_CONVEYOR", "LOCAL_TASK", "UNDOCK_CONVEYOR", "NAVIGATE"]
    q = o["steps"][1]["pose"]; assert near((q["x"], q["y"], q["yaw"]), SM.wait_on_map(st)) and WM.stops_at(wps, 1)
    d = o["steps"][2]["params"]["profile"]; assert set(d) == {"station"} and d["station"]["map"] == st["map"] and "use" not in d["station"]; json.dumps(o)
    wp["station"]["enabled"] = False; o = OB.route_to_order(wps); assert o["steps"][1]["pose"]["x"] == wp["x"] and "station" not in o["steps"][2]["params"]["profile"]      # tắt: như bản cũ
    wp["station"]["enabled"] = True
    o = OB.route_to_order(wps, leave=SM.standing_in(wps, (10.93, -3.09, 3.12))); assert o["steps"][0]["action"] == "UNDOCK_CONVEYOR" and SM.standing_in(wps, (13.2, -3.1, 3.14)) is None and SM.standing_in(wps, (12.0, -3.05, 3.1)) is not None
    assert len({s["step_id"] for s in o["steps"]}) == len(o["steps"])
    assert not RC.transfer_issues([wp], P); wp["tasks"][0].update(side="right", dock={}); assert any("nhận hàng" in q for q in RC.transfer_issues([wp], P))


def test_revisit_and_sync_keep_station():
    wp, st = scanned(); SM.store(wp, st, P); v = WM.make_visit(wp, "5"); assert SM.of(v) and v["station"] is not wp["station"]
    wps = [wp, v]; wp["station"] = {**wp["station"], "side": "left", "tag": 1}; WM.sync_node(wps, 0); assert wps[1]["station"]["tag"] == 1


def test_trial_summary():
    t = {"x_mm": 10, "y_mm": 10, "yaw_deg": .5}; r = lambda x, y, a=0.0: {"x_mm": x, "y_mm": y, "yaw_deg": a}  # noqa: E731
    s = SM.trial_summary([r(4, -1), r(5, 1), r(4.5, 0)], t); assert s["pass"] and s["bias"] == {"x_mm": -4.5}
    assert SM.trial_summary([r(4, 0), r(-4, 0), r(1, 0)], t)["bias"] is None and not SM.trial_summary([r(1, 0), None], t)["pass"] and SM.trial_summary([None], t)["ok"] == 0
    assert not SM.trial_summary([r(12, 0)], t)["pass"]


@pytest.fixture()
def nav(qapp, tmp_path):  # noqa: F811
    from agv_hmi.ui.navigation_page import NavigationPage
    prefs.set("ui_animations", False); prefs.set("station_auto_open", True)
    n = NavigationPage(role="engineer"); n.profile_fn = lambda: P; n.resize(1180, 700); n.show(); qapp.processEvents(); yield n; n.close()


def spin(app, n=6):
    for _ in range(n): app.processEvents()


def test_opens_after_placing_a_work_point_and_saves(nav, qapp):  # noqa: F811
    from agv_hmi.ui.station_page import TREE
    out = []; nav.dock_teach_signal.connect(lambda s: out.append(json.loads(s)))
    nav._on_map_click(10.9, -3.1); spin(qapp); s = nav.station; assert s.is_open() and nav._body_w.isHidden() and s.key == "mirrors"
    assert out[-1]["cmd"] == "watch" and out[-1]["station"]["side"] == "left"
    s._ask = lambda t: True; assert not s.can_run(); nav.set_map_pose(10.9, -3.1, math.pi); s.scan(); q = out[-1]; assert q["cmd"] == "scan_mirrors"
    nav.on_dock_status(json.dumps({"id": q["id"], "cmd": "scan_mirrors", "state": "TAUGHT", "result": {"ok": True, "points": PTS, "stop": {"x_m": .05, "dist_m": .7, "yaw_deg": 0}, "map_pose": [10.9, -3.1, math.pi]}}))
    assert s.can_run() and s.states()["mirrors"] == "ok" and s.states()["qr"] == "off"
    for k, _ in TREE:                                                       # mục nào cũng mở được, không tràn ngang
        s.open_section(k); spin(qapp); assert s._scroll.widget().minimumSizeHint().width() <= s._scroll.viewport().width() + 2, k
        s.view.grab()
    s.open_section("stop"); s._sx._p.click(); spin(qapp); assert abs(s.st["stop"]["x_m"] - .051) < 1e-9
    s._on_drag(.1, .75); assert s._sx.value() == 100 and s._sy.value() == 750
    p = G.compose(G.stop_pose(s.st), (.003, .004, .001)); nav.on_dock_status(json.dumps({"cmd": "watch", "state": "WATCH", "pose": list(p), "seen": ["M1", "M4"], "found": [], "measured": True}))
    s._here_live(); spin(qapp); assert abs(s.st["stop"]["dist_m"] - .746) < 2e-3
    s.open_section("entry"); s._add_seg("entry", "wait"); spin(qapp); assert [x["kind"] for x in s.st["entry"]] == ["straight", "wait", "track"]
    s._preset("curve"); spin(qapp); assert s.st["entry"][0]["kind"] == "shift" and s.can_run()
    s.save(); spin(qapp); w = nav._waypoints[0]; assert SM.of(w) and not s.is_open() and not nav._body_w.isHidden() and nav.map_widget._stn_shapes
    assert out[-1] == {"cmd": "watch", "station": None}
    assert not nav._task_editor._dock_cb.isVisibleTo(nav._task_editor)      # docking cũ ẩn khi dùng cài đặt mới
    nav.open_station(0); assert s.key == "stop" and s.st["entry"][0]["kind"] == "shift"; s.leave(); assert not s.is_open()


def test_auto_open_can_be_turned_off_and_cancel_keeps_point(nav, qapp):  # noqa: F811
    prefs.set("station_auto_open", False); nav._on_map_click(3, 3); spin(qapp); assert nav.station is None
    nav.open_station(0); s = nav.station; s._ask = lambda t: False; s._add_mirror(); s.leave(); assert s.is_open(); s._ask = lambda t: True; s.leave()
    assert "station" not in nav._waypoints[0]; prefs.set("station_auto_open", True)


def test_trial_collects_results(nav, qapp):  # noqa: F811
    prefs.set("station_auto_open", False); nav._on_map_click(10.9, -3.1); wp, st = scanned(nav._waypoints[0]); SM.store(wp, st, P); nav._has_valid_map = lambda: True
    runs = []; nav.run_mission_signal.connect(runs.append); nav.open_station(0); s = nav.station; s._ask = lambda t: True; s.trial_n = 3; s._start_trial(); nav.set_mission_running(True)
    assert len(runs[0]) == 3 and all(SM.of(w) and not w["tasks"] for w in runs[0]) and s.trial_on and not s._save.isEnabled()
    for i in range(3):
        for _ in range(2): nav.on_dock_status(json.dumps({"id": f"o:{i}", "cmd": "dock", "state": "DONE", "result": {"x_mm": 4.0 + i * .2, "y_mm": 0.5, "yaw_deg": .1}}))        # tin lặp chỉ tính một lần
        nav.on_dock_status(json.dumps({"id": f"o:{i}u", "cmd": "undock", "state": "DONE", "result": {}}))
    nav.set_mission_running(False); spin(qapp); assert not s.trial_on and s.states()["trial"] == "ok"
    x = s.st["stop"]["x_m"]; s._apply_bias(SM.trial_summary(s.rows, s.st["tol"])["bias"]); assert abs(s.st["stop"]["x_m"] - (x - .0042)) < 1e-6; prefs.set("station_auto_open", True)


def test_local_runner_docks_and_leaves(qapp):  # noqa: F811
    from agv_hmi.ui.main_window import MainWindow
    w = MainWindow(role="engineer")

    class Nav:
        goals = []
        def send_goal(self, x, y, yaw, on_result=None, on_feedback=None): self.goals.append((x, y, yaw)); self.done = on_result
        def cancel_goal(self): pass
        def is_ready(self, *_): return True
    w.nav_client = c = Nav(); cmds = []; w.dock_cmd_signal.connect(lambda s: cmds.append(json.loads(s))); w.dock_prog.tick = lambda: None
    wp, st = scanned(); SM.store(wp, st, P); nxt = {"label": "3", "x": 4.0, "y": 0.0, "type": "home", "node": "n3", "tasks": []}
    ans = lambda s, **k: w.on_dock_status(json.dumps({"id": cmds[-1]["id"], "cmd": cmds[-1]["cmd"], "state": s, **k}))  # noqa: E731
    w._mission_source = "navigation"; w._start_mission([wp, nxt]); assert near(c.goals[-1], SM.wait_on_map(st)) and len(c.goals) == 1
    c.done(True); spin(qapp); assert cmds[-1]["cmd"] == "dock" and cmds[-1]["profile"]["station"]["map"] == wp["station"]["map"] and len(c.goals) == 1
    ans("RUNNING"); ans("DONE", result={}); spin(qapp); assert cmds[-1]["cmd"] == "undock" and len(c.goals) == 1            # chưa ra khỏi giá thì chưa đi tiếp
    ans("DONE"); spin(qapp); assert c.goals[-1][:2] == (4.0, 0.0); c.done(True); spin(qapp); assert not w._mission_running
    w._start_mission([wp, nxt]); c.done(True); spin(qapp); n = len(c.goals); ans("RUNNING"); w._stop_mission(); assert cmds[-1]["cmd"] == "cancel" and not w._stn_run.busy()
    w._nav.set_map_pose(10.92, -3.1, 3.13); w._start_mission([wp, nxt]); assert cmds[-1]["cmd"] == "leave" and len(c.goals) == n          # đang nằm trong giá: ra trước
    ans("DONE"); spin(qapp); assert len(c.goals) == n + 1; c.done(True); spin(qapp); assert cmds[-1]["cmd"] == "dock"
    ans("FAILED", detail="không thấy mốc"); spin(qapp); assert not w._mission_running; w.close()


def test_station_run_timeouts(qapp):  # noqa: F811
    from agv_hmi.ui.station_run import StationRun
    _, st = scanned(); t = [0.0]; sent, res = [], []; prob = [""]
    r = StationRun(lambda s: sent.append(json.loads(s)), lambda: prob[0], clock=lambda: t[0]); r.start("dock", st, lambda ok, m: res.append((ok, m)))
    t[0] = 2; r._tick(); assert len(sent) == 2 and sent[0]["id"] == sent[1]["id"]; r.on_status({"id": "khác", "state": "DONE"}); assert r.busy()
    t[0] = 9; r._tick(); assert res and not res[0][0]
    r.start("undock", st, lambda ok, m: res.append((ok, m))); r.on_status({"id": sent[-1]["id"], "state": "RUNNING"}); t[0] = 14; r._tick(); assert not res[1][0] and sent[-1]["cmd"] == "cancel"
    prob[0] = "missing"; r.start("dock", st, lambda ok, m: res.append((ok, m))); r._tick(); assert not res[2][0]


def test_dock_program_only_when_wanted():
    from agv_hmi.core.dock_proc import DockProgram
    t, ps, n = [0.0], [], [0]

    class Pr:
        def __init__(self, a, **k): self.a, self.env, self.dead = a, k["env"], False; ps.append(self)
        def poll(self): return 0 if self.dead else None
        def terminate(self): self.dead = True
        def wait(self, *_): return 0
    d = DockProgram(params=lambda: "/x.yaml", clock=lambda: t[0], popen=Pr, find=lambda m: object(), log="/tmp/dock_test/x.log"); d.enable(lambda: n[0]); t[0] = 50; d.tick(); assert not ps
    d.want(); t[0] = 52; d.tick(); assert len(ps) == 1 and "agv_docking.conveyor_dock_node" in ps[0].a and ps[0].env["AGV_DOCK_CHILD"] == "1"
    n[0] = 2; d.tick(); assert ps[0].dead and not d.running()               # robot_edge_bringup đã mở bản khác: nhường


# ------------------------------------------------------------------------------------------------ 5.5.1
def test_missing_reflector_is_shown_and_added(nav, qapp):  # noqa: F811
    prefs.set("station_auto_open", False); nav._on_map_click(10.9, -3.1); nav.open_station(0); s = nav.station; s._ask = lambda t: True
    s.scan(); nav.on_dock_status(json.dumps({"id": s._scan_id, "cmd": "scan_mirrors", "state": "TAUGHT", "result": {"ok": True, "points": [PTS[0], PTS[2], PTS[3]], "stop": {"x_m": .05, "dist_m": .7, "yaw_deg": 0}, "map_pose": [10.9, -3.1, math.pi]}}))
    s.st["landmark"]["count"] = 4; s.open_section("mirrors"); assert any(i[1] == "missing" for i in s.issues()["mirrors"]) and s.can_run()
    s.trial_on = True; nav.on_dock_status(json.dumps({"id": "t1", "cmd": "dock", "state": "DONE", "result": {"x_mm": 1, "y_mm": 1, "yaw_deg": 0, "extra": [[-.925, .003, 40], [-1.12, 0, 30]]}})); s.trial_on = False; spin(qapp)
    assert s.extra == [[-.925, .003]]; s._add_extra(); spin(qapp); P4 = s.st["landmark"]["points"]; assert [m["id"] for m in P4] == ["M1", "M2", "M3", "M4"] and P4[1]["x"] == -.925 and not s.extra and not s.issues()["mirrors"]
    prefs.set("station_auto_open", True)


def test_leave_button(nav, qapp):  # noqa: F811
    prefs.set("station_auto_open", False); nav._on_map_click(10.9, -3.1); wp, st = scanned(nav._waypoints[0]); SM.store(wp, st, P); out = []; nav.leave_rack.connect(out.append)
    def at(x, y=-3.1, a=math.pi): nav._leave_t = 0; nav.set_map_pose(x, y, a)
    at(13.3); assert nav._leave_btn.isHidden(); at(12.1); assert not nav._leave_btn.isHidden()          # còn cách chỗ dừng 1,2 m vẫn ra được
    nav._leave_btn.click(); assert out and out[0]["map"] == st["map"]; nav.set_leaving(True); assert nav._leave_btn.text() == "Dừng ra khỏi giá"; nav.set_leaving(False)
    nav.set_mission_running(True); at(12.1); assert nav._leave_btn.isHidden(); nav.set_mission_running(False); at(12.1, a=2.4); assert nav._leave_btn.isHidden()      # lệch góc quá: phải lái tay
    nav.open_station(0); s = nav.station; at(11.0); s._say_live(); assert not s._out.isHidden(); s._out.click(); assert len(out) == 2; at(14.5); s._say_live(); assert s._out.isHidden()
    s.leave(); prefs.set("station_auto_open", True)


def test_main_window_leaves_and_retries_from_wait_point(qapp):  # noqa: F811
    from agv_hmi.ui.main_window import MainWindow
    w = MainWindow(role="engineer")

    class Nav:
        goals = []
        def send_goal(self, x, y, yaw, on_result=None, on_feedback=None): self.goals.append((x, y)); self.done = on_result
        def cancel_goal(self): pass
        def is_ready(self, *_): return True
    w.nav_client = c = Nav(); cmds = []; w.dock_cmd_signal.connect(lambda s: cmds.append(json.loads(s))); w.dock_prog.tick = lambda: None
    ans = lambda s, **k: w.on_dock_status(json.dumps({"id": cmds[-1]["id"], "cmd": cmds[-1]["cmd"], "state": s, **k}))  # noqa: E731
    wp, st = scanned(); SM.store(wp, st, P); w._leave_rack(st); assert cmds[-1]["cmd"] == "leave" and w._stn_run.busy(); ans("DONE"); assert not w._stn_run.busy()
    w._leave_rack(st); w._leave_rack(st); assert cmds[-1]["cmd"] == "cancel"                      # bấm lần nữa = dừng
    w._mission_source = "routes"; w._start_mission([wp]); c.done(True); spin(qapp); assert cmds[-1]["cmd"] == "dock"; ans("FAILED", error_code="D02", detail="x"); spin(qapp); assert w._mission_stuck
    n = len(c.goals); w._on_retry_wp(); assert cmds[-1]["cmd"] == "leave" and len(c.goals) == n; ans("DONE"); spin(qapp); assert len(c.goals) == n + 1        # ra, về điểm chờ, vào lại
    c.done(True); spin(qapp); assert cmds[-1]["cmd"] == "dock"; w._stop_mission(); w.close()


def test_acs_proposal_carries_the_setup():
    from agv_hmi.core import acs_graph as AG
    wp, st = scanned(); SM.store(wp, st, P); wp["name"] = "Giá 1"; wp["tasks"] = [{"type": "conveyor", "conveyor_ids": [2], "conveyor_mode": "receive", "side": "left"}]
    a = {"label": "1", "x": 14.0, "y": 0.0, "type": "junction", "node": "n1", "tasks": []}; c = {"label": "3", "x": 4.0, "y": 0.0, "type": "home", "node": "n3", "tasks": []}
    V = AG.build_proposal("AGV001_20261227_X", [a, wp, c])["visits"]; assert [v["node"] for v in V] == ["n1", "n2", "n2x", "n3"] and [bool(v.get("gap")) for v in V] == [False, False, True, False]
    assert near((V[1]["x"], V[1]["y"], V[1]["yaw"]), SM.wait_on_map(st)) and near((V[2]["x"], V[2]["y"], V[2]["yaw"]), SM.exit_on_map(st))
    s = V[1]["station"]; assert s["conveyor_ids"] == [2] and s["profile"]["entry"] and not {"body", "use", "enabled", "trial"} & set(s["profile"]) and "station" not in V[0]; json.dumps(V)
    assert AG.apply_ack_mapping([a, wp, c], {"mapping": {"n1": "N1", "n2": "N2", "n2x": "N9", "n3": "N3"}}) == 3 and wp["acs_exit"] == "N9" and wp["acs_node"] == "N2"
    assert AG.build_proposal("AGV001_20261227_X", [a, wp, c])["visits"][2]["acs_node"] == "N9"
    assert "1" in AG.describe_ack({"status": "published", "version": 3, "stations": 1, "stations_done": True})
    wp["station"]["enabled"] = False; V = AG.build_proposal("AGV001_20261227_X", [a, wp, c])["visits"]; assert len(V) == 3 and V[1]["x"] == round(wp["x"], 3) and "station" not in V[1]
