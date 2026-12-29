"""5.5.1 — vào giá hỏng: thử lại / bỏ qua / order mới đều cho xe ra khỏi giá trước rồi mới gọi Nav2."""
import json, os, sys
HERE = os.path.dirname(__file__); sys.path.insert(0, HERE); sys.path.insert(0, os.path.join(HERE, ".."))
from test_dock_pass_423 import M, MS, make_node, mode, msgs, run, last_state, send, nav
PROF = {"profile": {"station": {"side": "left", "map": [1, 2, 0]}}}
steps = lambda: [nav(1), {"step_id": "S2", "action": "DOCK_CONVEYOR", "station_id": "ST1", "params": PROF}, {"step_id": "S3", "action": "UNDOCK_CONVEYOR", "station_id": "ST1", "params": PROF}, nav(4)]  # noqa: E731


def boot():
    n, _ = make_node(sim_mode=False); n.goals = []
    n._send_nav2_goal = lambda st: (n.goals.append(st["step_id"]), setattr(n, "_nav_status", "RUNNING")); mode(n, 2); return n


def ans(n, state, **k): n.subs["/agv/dock/status"](M.String(data=json.dumps({"id": msgs(n, "/agv/dock/command")[-1]["id"], "state": state, **k}))); run(n, 1)
def act(n, t, **p): n.subs["/agv/acs/instant_action_raw"](M.String(data=json.dumps({"action_type": t, "params": p}))); run(n, 1)
def arrive(n): n._nav_status = "DONE"; run(n, 1)
cmds = lambda n: [c["cmd"] for c in msgs(n, "/agv/dock/command")]  # noqa: E731


def to_failed(n):
    send(n, steps()); run(n, 1); assert n.goals and cmds(n) == []; arrive(n); assert cmds(n) == ["dock"]
    ans(n, "FAILED", error_code="D02", detail="không thấy mốc"); assert last_state(n).state == MS.STATE_FAILED


def test_retry_leaves_goes_back_to_wait_point_and_docks_again():
    n = boot(); to_failed(n); g = len(n.goals); act(n, "RETRY_STEP"); assert cmds(n)[-1] == "leave" and len(n.goals) == g and last_state(n).current_step_index == 0
    ans(n, "DONE"); run(n, 1); assert n.goals[-1] == n.goals[0] and len(n.goals) == g + 1; arrive(n); assert cmds(n)[-1] == "dock"
    ans(n, "DONE"); assert cmds(n)[-1] == "undock"; ans(n, "DONE"); run(n, 1); assert len(n.goals) == g + 2 and cmds(n)[-1] == "undock"      # đã ra bình thường: không "leave" nữa


def test_skip_and_new_order_leave_first():
    n = boot(); to_failed(n); act(n, "SKIP_STEP", count=2); assert cmds(n)[-1] == "leave"; ans(n, "FAILED", error_code="D06", detail="lệch"); assert last_state(n).state == MS.STATE_FAILED and "ra khỏi giá" in n._detail
    act(n, "RETRY_STEP"); assert cmds(n)[-1] == "leave"; act(n, "CANCEL"); assert cmds(n)[-1] == "cancel"
    send(n, [nav(1)], oid="D2"); run(n, 1); assert cmds(n)[-1] == "leave"; g = len(n.goals); ans(n, "DONE"); run(n, 1); assert len(n.goals) == g + 1


def test_old_docking_unchanged():
    n = boot(); s = steps(); [x.update(params={"profile": {"side": "left"}}) for x in s[1:3]]; send(n, s); run(n, 1); arrive(n); ans(n, "FAILED"); act(n, "RETRY_STEP"); assert cmds(n) == ["dock", "dock"] and last_state(n).current_step_index == 1


def test_no_lane_through_the_rack():
    from agv_executive import lane_core as L
    nav = lambda x: {"action": "NAVIGATE", "pose": {"x": x, "y": 0.0}}  # noqa: E731
    un = lambda prof: {"action": "UNDOCK_CONVEYOR", "params": {"profile": prof}}  # noqa: E731
    assert L.lane_start([nav(1), un({"station": {"side": "left"}}), nav(5)], 2, {"NAVIGATE"}) is None
    assert L.lane_start([nav(1), un({"side": "left"}), nav(5)], 2, {"NAVIGATE"}) == (1.0, 0.0)
    assert L.lane_start([nav(1), un({"station": {}}), nav(5), nav(9)], 3, {"NAVIGATE"}) == (5.0, 0.0)
