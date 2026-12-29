import math
"""order_builder / exec_mirror / authority_policy + hợp đồng với agv_executive (nếu có mặt trong cây mã)."""
import importlib.util, json, os, sys

HERE = os.path.dirname(__file__)
CORE = os.path.join(HERE, "..", "agv_hmi", "core")
EXEC = os.path.join(HERE, "..", "..", "agv_executive")


def load(name, path):
    spec = importlib.util.spec_from_file_location(name, path)
    m = importlib.util.module_from_spec(spec); sys.modules[name] = m; spec.loader.exec_module(m); return m


OB = load("order_builder", os.path.join(CORE, "order_builder.py"))
EM = load("exec_mirror", os.path.join(CORE, "exec_mirror.py"))
AP = load("authority_policy", os.path.join(CORE, "authority_policy.py"))

WPS = [
    {"label": "1", "name": "Trạm sạc", "x": 1.0, "y": 1.0, "tasks": []},
    {"label": "2", "name": "Kho A", "x": 3.0, "y": 2.0, "tasks": [
        {"type": "conveyor", "order": "parallel", "conveyor_ids": [1], "conveyor_mode": "receive", "duration": 4},
        {"type": "buzzer", "order": "parallel"},
        {"type": "confirm", "order": "sequential"},
        {"type": "fork_lift", "order": "sequential", "height_mm": 300},
        {"type": "wait", "order": "sequential", "delay": 2}]},
    {"label": "E", "x": 3.0, "y": 2.0, "tasks": []},
]


def kinds(o): return [(s["action"], s["meta"]["wp"], s["meta"]["kind"]) for s in o["steps"]]


def test_builder_matches_legacy_task_semantics():
    o = OB.route_to_order(WPS, name="Tuyến 1")
    assert kinds(o) == [
        ("NAVIGATE", 0, "move"),
        ("NAVIGATE", 1, "move"), ("LOCAL_TASK_GROUP", 1, "group"), ("CONFIRM", 1, "confirm"),
        ("FORK_LIFT", 1, "fork"), ("LOCAL_TASK", 1, "task"),
        ("NAVIGATE", 2, "move")]
    g = o["steps"][2]["params"]["tasks"]
    assert [t["type"] for t in g] == ["conveyor", "buzzer"] and all("order" not in t for t in g)
    assert o["steps"][4]["params"] == {"height_mm": 300}
    assert o["steps"][1]["station_id"] == "Kho A" and o["steps"][-1]["station_id"] == "E"      # tên điểm -> station_id
    # 4.23: hướng không còn luôn 0 — điểm 1 (đi qua) nhìn theo đoạn đi tiếp tới điểm 2
    p0, p1 = WPS[0], WPS[1]
    assert o["steps"][0]["pose"] == {"x": 1.0, "y": 1.0,
                                     "yaw": round(math.atan2(p1["y"] - p0["y"], p1["x"] - p0["x"]), 4)}


def test_builder_manual_mode_inserts_confirms_like_legacy():
    o = OB.route_to_order(WPS, manual=True)
    k = kinds(o)
    assert k[0] == ("NAVIGATE", 0, "move") and k[1] == ("CONFIRM", 0, "manual_arrive")           # điểm không task: chỉ 1 lần xác nhận
    assert ("CONFIRM", 1, "manual_leave") in k and k.index(("CONFIRM", 1, "manual_leave")) < k.index(("NAVIGATE", 2, "move"))
    assert sum(1 for a in k if a[2] == "manual_leave") == 1


def test_builder_skips_unknown_task_and_validates_input():
    o = OB.route_to_order([{"label": "1", "x": 0, "y": 0, "tasks": [{"type": "teleport"}]}])
    assert [s["action"] for s in o["steps"]] == ["NAVIGATE"]
    try: OB.route_to_order([]); raise AssertionError
    except ValueError: pass
    assert OB.count_wp_steps(OB.route_to_order(WPS), 1, 1) == 5


def test_program_from_route_drops_confirm_and_is_unattended():
    p = OB.program_from_route({"name": "Vòng A", "id": "r1", "waypoints": WPS}, speed_pct=50)
    acts = [s["action"] for s in p["order"]["steps"]]
    assert "CONFIRM" not in acts and p["order"]["order_type"] == "STANDALONE" and p["speed_pct"] == 50.0 and p["repeat"]


def test_contract_with_executive_schema():
    if not os.path.isdir(EXEC):
        return
    sys.path.insert(0, EXEC)
    from agv_executive.order_schema import parse_order
    for manual in (False, True):
        o = parse_order(json.dumps(OB.route_to_order(WPS, manual=manual)))
        assert len(o["steps"]) >= 7
    parse_order(json.dumps(OB.program_from_route({"name": "x", "waypoints": WPS})["order"]))


def ms(order, state, idx, detail="", oid=None, total=None):
    return {"order_id": oid or order["order_id"], "state": state, "step": idx, "total": total or len(order["steps"]),
            "detail": detail, "source": "LOCAL_HMI"}


def test_mirror_tracks_waypoints_confirm_stuck_and_done():
    o = OB.route_to_order(WPS); m = EM.ExecMirror(o)
    e = m.feed(ms(o, EM.EXECUTING, 0)); assert ("wp_status", 0, "moving") in e
    e = m.feed(ms(o, EM.EXECUTING, 1)); assert ("wp_status", 0, "done") in e and ("wp_status", 1, "moving") in e
    e = m.feed(ms(o, EM.EXECUTING, 2)); assert ("wp_status", 1, "task") in e
    e = m.feed(ms(o, EM.CONFIRM, 3, "confirm: Xác nhận tại điểm 2"))
    assert ("confirm", 1, "confirm", "Xác nhận tại điểm 2") in e
    assert not [x for x in m.feed(ms(o, EM.CONFIRM, 3, "confirm: Xác nhận tại điểm 2")) if x[0] == "confirm"]   # không lặp
    m.feed(ms(o, EM.EXECUTING, 6))
    e = m.feed(ms(o, EM.FAILED, 6, "Nav2 kết thúc với status=6"))
    assert ("stuck", 2) in e and ("wp_status", 2, "stuck") in e
    assert not [x for x in m.feed(ms(o, EM.FAILED, 6)) if x[0] == "stuck"]
    e = m.feed(ms(o, EM.EXECUTING, 6)); assert ("wp_status", 2, "moving") in e
    e = m.feed(ms(o, EM.COMPLETED, 7)); assert ("done",) in e and ("wp_status", 2, "done") in e
    assert m.feed(ms(o, EM.COMPLETED, 7)) == []


def test_mirror_pause_resume_cancel_foreign_and_restore():
    o = OB.route_to_order(WPS); m = EM.ExecMirror(o)
    m.feed(ms(o, EM.EXECUTING, 0))
    assert ("paused",) in m.feed(ms(o, EM.PAUSED, 0, "paused by hmi:local"))
    assert ("resumed",) in m.feed(ms(o, EM.EXECUTING, 0))
    e = m.feed(ms(o, EM.CANCELLED, 0, "cancelled by hmi:local")); assert ("cancelled", "cancelled by hmi:local") in e
    f = m.feed({"order_id": "ACS-7", "state": EM.EXECUTING, "step": 1, "total": 4, "detail": "x", "source": "ACS"})
    assert f == [("foreign", "ACS-7", "ACS", "EXECUTING", 1, 4, "x")]
    r = EM.ExecMirror(o); e = r.feed(ms(o, EM.PAUSED, 2, "restored after restart"))
    assert ("restored",) in e


def test_authority_policy_never_locks_hmi_when_acs_is_dead():
    g = AP.start_gate
    assert g(exec_alive=False, authority="ACS_AUTO", acs="online") == (True, "")                  # chưa có executive: như cũ
    assert g(exec_alive=True, authority="LOCAL_HMI", acs="online") == (True, "")
    assert g(exec_alive=True, authority="ACS_AUTO", acs="online") == (False, AP.BLOCKED_ACS_ACTIVE)
    assert g(exec_alive=True, authority="ACS_AUTO", acs="lost") == (False, AP.NEED_TAKE_LOCAL)    # chỉ cần 1 cú bấm
    assert g(exec_alive=True, authority="ACS_AUTO", acs="online", isolated=True) == (False, AP.NEED_TAKE_LOCAL)
    u = AP.use_executive
    assert u(setting="auto", exec_alive=True, authority="LOCAL_HMI", mode="AUTO")
    assert not u(setting="auto", exec_alive=True, authority="LOCAL_HMI", mode="MANUAL")           # executive sẽ từ chối -> bộ chạy cũ
    assert not u(setting="off", exec_alive=True, authority="LOCAL_HMI", mode="AUTO")
    assert u(setting="on", exec_alive=True, authority="LOCAL_HMI", mode="MANUAL")
    assert not u(setting="on", exec_alive=False, authority="LOCAL_HMI", mode="AUTO")


def test_banner_model():
    b = AP.banner_state
    assert not b(exec_alive=False, authority="ACS_AUTO", mode="AUTO", acs="online", status=None)["visible"]
    x = b(exec_alive=True, authority="ACS_AUTO", mode="AUTO", acs="online", status={})
    assert x["key"] == "bn_acs_active" and x["buttons"]["take_local"] and x["buttons"]["isolate"]
    x = b(exec_alive=True, authority="ACS_AUTO", mode="AUTO", acs="lost", status={})
    assert x["level"] == "warn" and x["buttons"]["take_local"]
    x = b(exec_alive=True, authority="LOCAL_HMI", mode="AUTO", acs="lost", status={"failover": "AUTONOMOUS", "running": True})
    assert x["key"] == "bn_autonomous_running" and x["level"] == "warn"
    x = b(exec_alive=True, authority="LOCAL_HMI", mode="AUTO", acs="online", status={"failover": "RESTORING", "handback_ready": True})
    assert x["buttons"]["handback"]
    x = b(exec_alive=True, authority="LOCAL_HMI", mode="MANUAL", acs="online", status={"isolated": True})
    assert x["level"] == "error" and x["buttons"]["unisolate"] and x["buttons"]["set_auto"]
    x = b(exec_alive=True, authority="LOCAL_HMI", mode="MANUAL", acs="online", status={})
    assert x["key"] == "bn_local_manual" and x["buttons"]["set_auto"]
    assert b(exec_alive=True, authority="LOCAL_HMI", mode="AUTO", acs="online", status={})["key"] == "bn_local_acs"      # 5.5.6: nói rõ vì sao ACS chưa giao việc được


if __name__ == "__main__":
    for n, f in list(globals().items()):
        if n.startswith("test_"):
            f(); print("ok  ", n)
