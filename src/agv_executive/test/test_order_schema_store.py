import json, os, sys, tempfile
sys.path.insert(0, os.path.join(os.path.dirname(__file__), ".."))
from agv_executive.order_schema import (parse_order, OrderError, local_task_delay_s, conveyor_payloads, fork_command, ACTIONS)
from agv_executive.order_store import OrderStore


def _ok(**kw):
    o = {"order_id": "A1", "steps": [{"action": "NAVIGATE", "pose": {"x": 1, "y": 2, "yaw": 0.5}}]}
    o.update(kw); return o


def _bad(order, frag):
    try:
        parse_order(order)
    except OrderError as e:
        assert frag in str(e), str(e); return
    raise AssertionError("expected OrderError: " + frag)


def test_valid_and_defaults():
    o = parse_order(json.dumps(_ok()))
    s = o["steps"][0]
    assert s["step_id"] == "S1" and s["released"] is True and s["params"] == {}


def test_rejects_garbage():
    _bad("{nope", "JSON"); _bad([], "object"); _bad(_ok(order_id=""), "order_id"); _bad(_ok(steps=[]), "steps")
    _bad(_ok(steps=[{"action": "FLY"}]), "không hỗ trợ")
    _bad(_ok(steps=[{"action": "NAVIGATE", "pose": {"x": "a", "y": 1}}]), "pose")
    _bad(_ok(steps=[{"action": "NAVIGATE", "pose": {"x": float("nan"), "y": 1}}]), "pose")
    _bad(_ok(steps=[{"action": "LOCAL_TASK", "params": {"task": {"type": "rm -rf"}}}]), "không hỗ trợ")
    _bad(_ok(steps=[{"action": "LOCAL_TASK_GROUP", "params": {"tasks": []}}]), "tasks")
    _bad(_ok(steps=[{"action": "WAIT", "params": {"seconds": "x"}}]), "seconds")
    _bad(_ok(steps=[{"action": "NAVIGATE", "x": 1, "y": 1}] * 501), "quá")


def test_acs_style_legacy_orders_still_valid():
    o = parse_order({"order_id": "ACS-1", "order_type": "TRANSFER", "pallet_id": "P1", "steps": [
        {"step_id": "S1", "action": "NAVIGATE", "station_id": "ST1", "pose": {"x": 1, "y": 1, "yaw": 0}, "released": True},
        {"step_id": "S2", "action": "CONVEYOR_LOAD", "station_id": "ST1", "released": False}]})
    assert [s["action"] for s in o["steps"]] == ["NAVIGATE", "CONVEYOR_LOAD"] and o["steps"][1]["released"] is False


def test_task_helpers_match_old_hmi_runner():
    assert local_task_delay_s({"type": "conveyor"}) == 5.0
    assert local_task_delay_s({"type": "conveyor", "duration": 8}) == 8.0
    assert local_task_delay_s({"type": "wait"}) == 3.0 and local_task_delay_s({"type": "wait", "delay": 2}) == 2.0
    assert local_task_delay_s({"type": "buzzer"}) == 0.5 and local_task_delay_s({"type": "io"}) == 0.2
    assert local_task_delay_s({"type": "wait", "delay": 1e9}) == 3600.0
    p = conveyor_payloads({"type": "conveyor", "conveyor_ids": [1, 2], "conveyor_mode": "send", "speed": 50, "duration": 4})
    assert p == [{"conveyor_id": 1, "mode": "send", "speed": 50, "duration": 4},
                 {"conveyor_id": 2, "mode": "send", "speed": 50, "duration": 4}]
    assert conveyor_payloads({"type": "buzzer"}) == [{"type": "buzzer"}]
    assert conveyor_payloads({"type": "wait"}) == []
    c = fork_command({"action": "FORK_LIFT", "params": {"height_mm": 300}}, "id1")
    assert c == {"height_mm": 300, "cmd": "lift", "id": "id1"}
    assert {"FORK_PICK", "FORK_DROP", "FORK_LIFT", "FORK_LOWER", "FORK_INSERT", "FORK_RETRACT", "CONFIRM"} <= ACTIONS


def test_store_roundtrip_history_and_flags():
    with tempfile.TemporaryDirectory() as d:
        st = OrderStore(os.path.join(d, "x", "exec"))
        assert st.load_active() is None and st.load_program() is None and st.load_history() == []
        o = parse_order(_ok())
        assert st.save_active(o, 2, "LOCAL_HMI", "EXECUTING")
        a = st.load_active(); assert a["step_idx"] == 2 and a["order"]["order_id"] == "A1"
        st.clear_active(); assert st.load_active() is None
        st.save_program({"name": "p"}); assert st.load_program() == {"name": "p"}
        for i in range(30):
            h = st.append_history({"order_id": f"O{i}", "state": "COMPLETED"})
        assert len(h) == 20 and h[-1]["order_id"] == "O29" and "finished_at" in h[-1]
        st.set_flag("acs_isolated", True); assert st.load_flags() == {"acs_isolated": True}
        with open(os.path.join(st.dir, "active_order.json"), "w") as f:
            f.write("{corrupt")
        assert st.load_active() is None                                   # file hỏng không làm sập


if __name__ == "__main__":
    for n, f in list(globals().items()):
        if n.startswith("test_"):
            f(); print("ok", n)
