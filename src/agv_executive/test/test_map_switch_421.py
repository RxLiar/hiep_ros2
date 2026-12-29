"""4.21 — bước SWITCH_MAP (đổi map trong cabin thang), lùi ra khỏi cabin, chặn sạc/GO_HOME khi đang ở thang."""
import json, math, os, sys, tempfile
from pathlib import Path
HERE = os.path.dirname(__file__)
sys.path.insert(0, HERE); sys.path.insert(0, os.path.join(HERE, ".."))
import mock_exec_ros as M
M.install()
from agv_executive import map_switch_core as msc
from agv_executive import order_schema as osch
from test_executive_node import Clock, make_node, mode, msgs, run, last_state, acs_action

MS = M.MissionState
F2 = "AGV001_20261219_TANG-2"


def lift_order(oid="L1", released=(True, True, True, True)):
    st = [
        {"action": "NAVIGATE", "station_id": "D1", "pose": {"x": 10, "y": 0, "yaw": 0}},
        {"action": "NAVIGATE", "station_id": "ELV_A@T1", "pose": {"x": 11.5, "y": 0, "yaw": 0},
         "params": {"elevator": {"elevator_id": "ELV_A", "phase": "ENTER"}}},
        {"action": "SWITCH_MAP", "station_id": "ELV_A@T2", "pose": {"x": 11.5, "y": 0, "yaw": 0},
         "params": {"elevator": {"elevator_id": "ELV_A", "phase": "RIDE"}, "map_id": F2, "floor_id": "T2"}},
        {"action": "NAVIGATE", "station_id": "D2", "pose": {"x": 10, "y": 0, "yaw": 0},
         "params": {"elevator": {"elevator_id": "ELV_A", "phase": "EXIT"}, "reverse": True, "backup_m": 1.5}},
        {"action": "NAVIGATE", "station_id": "S2", "pose": {"x": 0, "y": 0, "yaw": 0}},
    ]
    for s, r in zip(st, released):
        s["released"] = r
    for s in st[len(released):]:
        s["released"] = False
    return json.dumps({"order_id": oid, "order_type": "MOVE", "steps": st})


# ------------------------------------------------------------------------------------- schema
def test_schema_switch_map():
    o = osch.parse_order(lift_order())
    assert [osch.elevator_phase(s) for s in o["steps"]] == ["", "ENTER", "RIDE", "EXIT", ""]
    bad = json.loads(lift_order())
    bad["steps"][2]["params"]["map_id"] = "../etc"
    try:
        osch.parse_order(bad)
        assert False
    except osch.OrderError as exc:
        assert "map_id" in str(exc)
    bad["steps"][2]["params"]["map_id"] = F2
    bad["steps"][2]["pose"] = {"x": "a"}
    try:
        osch.parse_order(bad)
        assert False
    except osch.OrderError as exc:
        assert "pose" in str(exc)


# ------------------------------------------------------------------------------------- lõi đổi map
def _maproot():
    d = Path(tempfile.mkdtemp())
    (d / F2).mkdir()
    (d / F2 / "active.yaml").write_text("image: map.pgm\nresolution: 0.05\n")
    return d


def test_core_happy_path_and_convergence_rules():
    root = _maproot()
    ms = msc.MapSwitch([Path("/khong/co"), root], timeout_s=15)
    step = {"pose": {"x": 11.5, "y": 0.0, "yaw": 0.0}, "params": {"map_id": F2, "floor_id": "T2"}}
    cmds = ms.start(step, 0.0, "R1")
    assert cmds == [("load_map", str(root / F2 / "active.yaml"))] and ms.state == msc.LOADING
    cmds = ms.on_load_result(True, "", 0.5)
    assert cmds[0] == ("initial_pose", 11.5, 0.0, 0.0)
    assert cmds[1][0] == "map_context" and cmds[1][1]["map_id"] == F2 and cmds[1][1]["floor_id"] == "T2"
    ms.on_pose(11.5, 0.0, 0.0, 0.01, 0.01, 0.01, 0.6)
    assert ms.state == msc.LOCALIZING, "pose ngay sau initialpose (<0.2 s) bị bỏ qua"
    assert ("nomotion_update",) in ms.tick(1.1)
    ms.on_pose(11.5, 0.0, 0.0, 0.5, 0.5, 0.01, 1.2)
    assert ms.state == msc.LOCALIZING, "hiệp phương sai còn lớn"
    ms.on_pose(13.0, 0.0, 0.0, 0.01, 0.01, 0.01, 1.3)
    assert ms.state == msc.LOCALIZING, "lệch xa vị trí cabin"
    ms.on_pose(11.6, 0.05, 0.1, 0.02, 0.02, 0.02, 1.4)
    assert ms.state == msc.DONE


def test_core_failures():
    ms = msc.MapSwitch([_maproot()], timeout_s=15)
    ms.start({"pose": {"x": 0, "y": 0}, "params": {"map_id": "KHONG_CO_20261219_X"}}, 0.0)
    assert ms.state == msc.FAILED and ms.error_code == "E030"
    ms.start({"pose": {"x": 0, "y": 0}, "params": {"map_id": F2}}, 0.0)
    ms.on_load_result(False, "result=1", 0.3)
    assert ms.state == msc.FAILED and ms.error_code == "E030"
    ms.start({"pose": {"x": 0, "y": 0}, "params": {"map_id": F2}}, 0.0)
    ms.on_load_result(True, "", 0.3)
    resent = [c for t in range(1, 40) for c in ms.tick(t * 0.5) if c[0] == "initial_pose"]
    assert len(resent) == 1, "gửi lại initialpose một lần giữa thời hạn"
    assert ms.state == msc.FAILED and ms.error_code == "E031" and "định vị" in ms.detail


# ------------------------------------------------------------------------------------- trên executive (sim)
def test_executive_rides_elevator_and_waits_for_acs():
    root = _maproot()
    n, _ = make_node(fleet_map_root=str(root))
    mode(n, 2)
    n.subs["/agv/acs/link"](M.String(data=json.dumps({"state": "online"})))
    n.subs["/agv/acs/order_raw"](M.String(data=lift_order(released=(True, True))))
    run(n, 6)
    assert last_state(n).current_step_index == 2 and "waiting ACS" in n._detail, "chờ thang tới tầng đến"
    assert n._in_elevator(), "đã vào cabin"
    # trong thang: không nhận GO_HOME, không bỏ order đi sạc
    acs_action(n, "GO_HOME")
    assert msgs(n, "/agv/mission/ack")[-1]["reason"] == "in_elevator"
    assert n._at_boundary() is False
    # ACS mở khoá RIDE + EXIT khi thang tới tầng 2, cửa mở
    n.subs["/agv/acs/order_raw"](M.String(data=lift_order(released=(True, True, True, True, True))))
    run(n, 12)
    assert last_state(n).state == MS.STATE_COMPLETED
    ctx = msgs(n, "/fleet/map_context")[-1]
    assert ctx["map_id"] == F2 and ctx["map_path"].endswith("active.yaml") and "robot_id" not in ctx
    ip = n.pubs["/initialpose"].sent[-1]
    assert ip.pose.pose.position.x == 11.5 and ip.header.frame_id == "map"


def test_executive_fails_cleanly_when_map_missing():
    n, _ = make_node(fleet_map_root="/khong/co", map_library_dir="/khong/co", sim_mode=False)
    n._mode = 0
    mode(n, 2)
    n.subs["/agv/acs/link"](M.String(data=json.dumps({"state": "online"})))
    o = json.loads(lift_order())
    o["steps"] = o["steps"][2:3]
    n.subs["/agv/acs/order_raw"](M.String(data=json.dumps(o)))
    run(n, 1)
    s = last_state(n)
    assert s.state == MS.STATE_FAILED and s.error_code == "E030"


# ------------------------------------------------------------------------------------- 5.5.5
class _Cli:
    """action BackUp giả: ghi goal, trả kết quả khi được bảo"""
    def __init__(self): self.goals = []; self.fb = []; self.gh = []
    def server_is_ready(self): return True
    def send_goal_async(self, goal, feedback_callback=None):
        c = self
        class F:
            def __init__(s, v=None): s.v, s.cb = v, []
            def add_done_callback(s, f): s.cb.append(f); (s.v is not None) and f(s)
            def result(s): return s.v
        class GH:
            accepted = True
            def __init__(s): s.res = F()
            def get_result_async(s): return s.res
            def cancel_goal_async(s): s.cancelled = True
        g = GH(); self.goals.append(float(goal.target.x)); self.fb.append(feedback_callback); self.gh.append(g)
        return F(g)
    def finish(self, status):
        from types import SimpleNamespace as NS
        r = self.gh[-1].res; r.v = NS(status=status)
        for f in list(r.cb): f(r)


def _exit_node(monkeypatch):
    from types import SimpleNamespace as NS
    from agv_executive import executive_node as E
    class G:
        def __init__(s): s.target = NS(x=0.0); s.speed = 0.0; s.time_allowance = NS(sec=0)
    monkeypatch.setattr(E, "BackUp", NS(Goal=G))
    ck = Clock; n, _ = make_node(sim_mode=False); n.backup_cli = _Cli()
    sent = []; monkeypatch.setattr(n, "_lane_enabled", lambda s: sent.append(s) or False)
    n._order = osch.parse_order(lift_order()); n._order_source = "ACS"; n._step_idx = 3; n._state = MS.STATE_EXECUTING; n._pose = (11.6, 0.0, 0.0)
    return n, ck, sent


def test_backing_out_waits_and_never_turns_in_the_cabin(monkeypatch):
    from types import SimpleNamespace as NS
    n, ck, sent = _exit_node(monkeypatch); st, cli = n._order["steps"][3], n.backup_cli
    n._start_step(st); assert cli.goals == [1.6] or abs(cli.goals[0] - 1.6) < 1e-6                 # theo chỗ xe đang đứng thật, không phải 1,5 của ACS
    cli.fb[-1](NS(feedback=NS(distance_traveled=0.4))); cli.finish(6); assert n._nav_status == "FAILED"
    n._lane_wait.on_fail(0.0); n._nav_status = "BLOCKED"; n._lane_blocked_tick(st, 100.0)            # có người đứng trước cửa: chờ rồi LÙI tiếp phần còn lại
    assert abs(cli.goals[-1] - 1.2) < 1e-6 and not sent
    cli.fb[-1](NS(feedback=NS(distance_traveled=0.7))); cli.finish(6)
    n._step_started = False; n._start_step(st); assert abs(cli.goals[-1] - 0.5) < 1e-6               # tạm dừng rồi chạy tiếp cũng vậy
    n._lane_wait.bypass_after_s = 0.001; n._lane_wait.on_fail(0.0); n._nav_status = "BLOCKED"; n._lane_blocked_tick(st, 200.0)
    assert not n._lane_bypass and not sent                                                           # bấm Cho đi vòng trong thang: không lách
    cli.fb[-1](NS(feedback=NS(distance_traveled=0.5))); n._send_nav2_goal(st); assert n._nav_status == "DONE"


def test_order_is_refused_without_the_target_floor_map(monkeypatch):
    n, _ = make_node(sim_mode=False); n._map_switch.roots = [_maproot()]
    said = []; monkeypatch.setattr(n, "_ack", lambda oid, ok, why, src: said.append((ok, why)))
    n._mode = 0; mode(n, 2)
    n._accept_order(lift_order("L9"), "ACS"); assert said[-1] == (True, "accepted")
    n._map_switch.roots = [Path(tempfile.mkdtemp())]; n._order = None
    n._accept_order(lift_order("L10"), "ACS"); assert said[-1][0] is False and said[-1][1].startswith("no_map") and n._order is None
