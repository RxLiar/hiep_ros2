"""Chạy ExecutiveNode thật với rclpy giả: order, action mới, instant action HMI, lưu đĩa, failover, tự chủ, cô lập."""
import json, os, sys, tempfile, time
HERE = os.path.dirname(__file__)
sys.path.insert(0, HERE); sys.path.insert(0, os.path.join(HERE, ".."))
import mock_exec_ros as M
M.install()
from agv_executive import executive_node as X
import agv_executive.executive_node as XN

MS = M.MissionState


class Clock:
    """Giả lập time.monotonic để chạy nhanh."""
    t = 1000.0


def make_node(**params):
    d = tempfile.mkdtemp()
    M.Node.overrides = {"sim_mode": True, "state_dir": d, "robot_id": "R1", **params}
    XN.time = type("T", (), {"monotonic": staticmethod(lambda: Clock.t), "time": time.time})
    return X.ExecutiveNode(), d


def mode(n, auth, mode_=0):
    n.subs["/agv/mode"](M.ModeState(mode=mode_, dispatch_authority=auth))


def msgs(n, topic):
    return [json.loads(m.data) for m in n.pubs[topic].sent]


def run(n, seconds, dt=0.2, fo_each=1.0):
    steps = int(seconds / dt); acc = 0.0
    for _ in range(steps):
        Clock.t += dt; n._tick(); acc += dt
        if acc >= fo_each:
            acc = 0.0; n._failover_tick()


def nav(i, x=1.0, **kw):
    return {"step_id": f"S{i}", "action": "NAVIGATE", "station_id": f"ST{i}", "pose": {"x": x, "y": 0, "yaw": 0}, **kw}


def order(oid, steps): return json.dumps({"order_id": oid, "order_type": "TEST", "steps": steps})


def hmi_action(n, typ, **p): n.subs["/agv/hmi/instant_action_raw"](M.String(data=json.dumps({"action_type": typ, "params": p})))
def acs_action(n, typ, **p): n.subs["/agv/acs/instant_action_raw"](M.String(data=json.dumps({"action_type": typ, "params": p})))
def link(n, state): n.subs["/agv/acs/link"](M.String(data=json.dumps({"state": state})))
def last_state(n): return n.pubs["/agv/mission/state"].sent[-1]


def test_hmi_order_runs_all_new_actions_and_completes():
    n, _ = make_node(); mode(n, 1)
    steps = [nav(1),
             {"action": "LOCAL_TASK_GROUP", "params": {"tasks": [{"type": "conveyor", "conveyor_ids": [1, 2], "duration": 2},
                                                                  {"type": "buzzer"}]}},
             {"action": "FORK_LIFT", "params": {"height_mm": 300}},
             {"action": "WAIT", "params": {"seconds": 1}}]
    n.subs["/agv/hmi/order_raw"](M.String(data=order("H1", steps)))
    assert msgs(n, "/agv/mission/ack")[-1] == {"order_id": "H1", "accepted": True, "reason": "accepted", "source": "LOCAL_HMI", "robot_id": "R1"}
    run(n, 20)
    assert last_state(n).state == MS.STATE_COMPLETED
    conv = [json.loads(m.data) for m in n.pubs["/conveyor_cmd"].sent]
    assert {"conveyor_id": 1, "mode": "receive", "speed": 75, "duration": 2} in conv and {"type": "buzzer"} in conv
    fk = json.loads(n.pubs["/forklift/command"].sent[0].data)
    assert fk["cmd"] == "lift" and fk["height_mm"] == 300 and fk["id"].startswith("H1-S2-")
    assert msgs(n, "/agv/mission/history")[-1]["orders"][-1]["state"] == "COMPLETED"


def test_authority_gating_and_rejects_are_acknowledged():
    n, _ = make_node(); mode(n, 2)                                    # ACS_AUTO
    n.subs["/agv/hmi/order_raw"](M.String(data=order("H2", [nav(1)])))
    a = msgs(n, "/agv/mission/ack")[-1]; assert a["accepted"] is False and "authority" in a["reason"]
    n.subs["/agv/acs/order_raw"](M.String(data=order("A1", [{"action": "FLY"}])))
    assert "invalid_order" in msgs(n, "/agv/mission/ack")[-1]["reason"]
    n.subs["/agv/acs/order_raw"](M.String(data="{not json"))
    assert msgs(n, "/agv/mission/ack")[-1]["accepted"] is False
    mode(n, 1)
    n.subs["/agv/acs/order_raw"](M.String(data=order("A2", [nav(1)])))
    assert msgs(n, "/agv/mission/ack")[-1]["reason"] == "authority=LOCAL_HMI"
    assert n._order is None


def test_hmi_instant_actions_need_local_authority_except_safety():
    n, _ = make_node(); mode(n, 2)
    n.subs["/agv/acs/order_raw"](M.String(data=order("A3", [nav(1), nav(2)])))
    assert n._order is not None
    hmi_action(n, "SKIP_STEP"); hmi_action(n, "GO_HOME"); assert n._step_idx == 0 and n._order["order_id"] == "A3"      # giao việc khác: phải lấy quyền trước
    hmi_action(n, "PAUSE"); assert n._state == MS.STATE_PAUSED
    hmi_action(n, "CANCEL"); assert n._order is None and n._state == MS.STATE_CANCELLED      # 5.5.6: người ở xe cao hơn ACS


def test_operator_takes_control_in_the_middle_of_an_acs_job_556():
    n, _ = make_node(); mode(n, 2)
    n.subs["/agv/acs/order_raw"](M.String(data=order("A4", [nav(1, x=30.0), nav(2, x=60.0)]))); run(n, 0.4)
    hmi_action(n, "SET_AUTHORITY", authority="LOCAL_HMI")
    assert n._order is None and n._state == MS.STATE_CANCELLED and "local_takeover" in n._detail
    calls = n.clients["/agv/authority/set"].calls; k = len(calls); assert calls[-1].authority == 1
    n.subs["/agv/acs/order_raw"](M.String(data=order("A5", [nav(1)]))); assert n._order is None          # đang lấy quyền: không nhận việc mới
    run(n, 1.2); assert len(calls) >= k + 2                              # xe còn trôi thì mode_manager từ chối: hỏi lại
    mode(n, 1); run(n, 0.4); k = len(calls); run(n, 2); assert len(calls) == k and n._takeover is None


def test_acs_cannot_touch_what_the_operator_holds_556():
    n, _ = make_node(); mode(n, 1)
    n.subs["/agv/hmi/order_raw"](M.String(data=order("L1", [nav(1, x=30.0), nav(2, x=60.0)]))); run(n, 0.4)
    for a in ("CANCEL", "SKIP_STEP", "GO_HOME", "GO_CHARGE"):
        acs_action(n, a); assert n._order and n._order["order_id"] == "L1" and n._step_idx == 0, a
    acs_action(n, "PAUSE"); assert n._state == MS.STATE_PAUSED           # chiều an toàn thì được
    acs_action(n, "RESUME"); assert n._state == MS.STATE_PAUSED
    hmi_action(n, "RESUME"); assert n._state == MS.STATE_EXECUTING
    acs_action(n, "SOFT_ESTOP"); assert n.clients["/agv/estop/soft"].calls[-1].requested_by.startswith("acs:")
    hmi_action(n, "RELEASE_ESTOP"); assert not n.clients["/agv/estop/soft"].calls[-1].requested_by.startswith("acs:")


def test_confirm_step_waits_for_operator():
    n, _ = make_node(); mode(n, 1)
    n.subs["/agv/hmi/order_raw"](M.String(data=order("C1", [{"action": "CONFIRM", "params": {"prompt": "Đặt hàng lên xe"}}, nav(2)])))
    run(n, 3)
    assert last_state(n).state == MS.STATE_WAITING_CONFIRM and last_state(n).detail == "confirm: Đặt hàng lên xe"
    run(n, 10); assert last_state(n).state == MS.STATE_WAITING_CONFIRM       # không tự đi tiếp
    hmi_action(n, "CONFIRM"); run(n, 5)
    assert last_state(n).state == MS.STATE_COMPLETED


def test_retry_and_skip_after_failure():
    n, _ = make_node(); mode(n, 1)
    n.subs["/agv/hmi/order_raw"](M.String(data=order("F1", [nav(1), {"action": "FORK_PICK"}, nav(3)])))
    run(n, 3.0)
    n._state = MS.STATE_FAILED; n._error_code = "E023"; n._detail = "forklift error: x"     # mô phỏng lỗi xe nâng
    run(n, 1.0)
    h = msgs(n, "/agv/mission/history")[-1]["orders"]; assert h[-1]["state"] == "FAILED" and h[-1]["error_code"] == "E023"
    assert last_state(n).state == MS.STATE_FAILED and n._order is not None       # giữ order để thử lại
    hmi_action(n, "RETRY_STEP"); assert n._state == MS.STATE_EXECUTING and n._error_code == ""
    n._state = MS.STATE_FAILED
    idx = n._step_idx; hmi_action(n, "SKIP_STEP"); assert n._step_idx == idx + 1 and n._state == MS.STATE_EXECUTING
    run(n, 6); assert last_state(n).state == MS.STATE_COMPLETED


def test_skip_step_count_skips_whole_waypoint():
    n, _ = make_node(); mode(n, 1)
    steps = [nav(1), {"action": "LOCAL_TASK", "params": {"task": {"type": "wait", "delay": 1}}},
             {"action": "FORK_PICK"}, nav(4), {"action": "WAIT", "params": {"seconds": 1}}]
    n.subs["/agv/hmi/order_raw"](M.String(data=order("K1", steps)))
    run(n, 0.4); n._state = MS.STATE_FAILED; n._error_code = "E004"; n._step_idx = 0
    hmi_action(n, "SKIP_STEP", count=3)
    assert n._step_idx == 3 and n._state == MS.STATE_EXECUTING
    n._state = MS.STATE_FAILED; hmi_action(n, "SKIP_STEP", count=50)                 # quá số step còn lại -> kết thúc order
    assert n._order is None and n._state == MS.STATE_COMPLETED


def test_persistence_restores_paused_after_restart():
    n, d = make_node(); mode(n, 1)
    n.subs["/agv/hmi/order_raw"](M.String(data=order("P1", [nav(1), nav(2), nav(3)])))
    run(n, 3.0)
    idx = n._step_idx; assert idx >= 1
    M.Node.overrides = {"sim_mode": True, "state_dir": d, "robot_id": "R1"}
    n2 = X.ExecutiveNode()
    assert n2._order["order_id"] == "P1" and n2._state == MS.STATE_PAUSED and n2._step_idx == idx
    assert "restored" in n2._detail
    mode(n2, 1); hmi_action(n2, "RESUME"); run(n2, 8)
    assert last_state(n2).state == MS.STATE_COMPLETED
    n3 = X.ExecutiveNode(); assert n3._order is None                          # xong -> không khôi phục nữa


def test_unreleased_step_times_out_only_when_acs_lost():
    n, _ = make_node(unreleased_timeout_s=5.0); mode(n, 2)
    link(n, "online")
    n.subs["/agv/acs/order_raw"](M.String(data=order("U1", [nav(1), nav(2, released=False)])))
    for _ in range(15):                                                         # ACS còn sống (link được làm mới mỗi giây)
        link(n, "online"); run(n, 1.0)
    assert n._order is not None and "waiting ACS horizon" in n._detail          # chờ bình thường, không huỷ
    for _ in range(12):
        link(n, "lost"); run(n, 1.0)
    assert n._order is None and last_state(n).state == MS.STATE_CANCELLED
    assert "acs_lost" in last_state(n).detail and last_state(n).error_code == "E015"


def test_horizon_update_releases_waiting_step():
    n, _ = make_node(); mode(n, 2); link(n, "online")
    n.subs["/agv/acs/order_raw"](M.String(data=order("U2", [nav(1), nav(2, released=False)])))
    run(n, 6); assert n._order is not None
    n.subs["/agv/acs/order_raw"](M.String(data=order("U2", [nav(1), nav(2, released=True)])))
    assert msgs(n, "/agv/mission/ack")[-1]["reason"] == "horizon_updated"
    run(n, 6); assert last_state(n).state == MS.STATE_COMPLETED


PROGRAM = {"name": "Vòng A", "repeat": True, "interval_s": 2, "speed_pct": 60,
           "order": {"order_id": "tpl", "steps": [nav(1), {"action": "WAIT", "params": {"seconds": 1}}]}}


def test_full_failover_cycle_with_standalone_program():
    n, _ = make_node(acs_lost_after_s=10.0, acs_restore_hold_s=10.0)
    mode(n, 2, 0); link(n, "online")                                           # ACS_AUTO + AUTO
    n.subs["/agv/standalone/program"](M.String(data=json.dumps(PROGRAM)))
    assert n._program.has_program()
    # ACS còn sống: không có gì xảy ra
    for _ in range(20):
        Clock.t += 1; link(n, "online"); n._tick(); n._failover_tick()
    assert n._failover.state == "ONLINE" and not n._program.running
    # ACS mất 5 s -> chưa làm gì (không dừng đột ngột)
    n.subs["/agv/acs/order_raw"](M.String(data=order("A9", [nav(1), nav(2), nav(3), nav(4), nav(5), nav(6), nav(7), nav(8)])))
    for _ in range(5):
        Clock.t += 1; link(n, "lost"); n._tick(); n._failover_tick()
    assert n._order is not None and n._failover.state == "SUSPECT" and not n.clients["/agv/authority/set"].calls
    # mất đủ 10 s -> xin quyền LOCAL_HMI, nhưng KHÔNG cắt order đang chạy
    for _ in range(8):
        Clock.t += 1; link(n, "lost"); n._tick(); n._failover_tick()
    assert n._failover.state == "AUTONOMOUS"
    assert n.clients["/agv/authority/set"].calls[0].authority == 1
    assert n.clients["/agv/authority/set"].calls[0].requested_by == "failover:acs_lost"
    # service đổi quyền -> mode manager phát lại ModeState LOCAL_HMI; order ACS đang dở vẫn chạy tiếp, chạy hết rồi mới tự chủ
    mode(n, 1, 0)
    assert n._order is not None and n._order_source == "ACS"
    for _ in range(40):
        Clock.t += 1; link(n, "lost"); n._tick(); n._failover_tick()
        if n._program.running: break
    assert n._program.running and n._order_source == "STANDALONE"
    assert n.pubs["/speed_limit"].sent[-1].speed_limit == 60.0 and n.pubs["/speed_limit"].sent[-1].percentage
    st = msgs(n, "/agv/standalone/status")[-1]; assert st["failover"] == "AUTONOMOUS" and st["running"] and st["acs"] == "lost"
    # chạy lặp nhiều vòng
    for _ in range(40):
        Clock.t += 1; link(n, "lost"); n._tick(); n._failover_tick()
    assert n._program.cycles >= 2
    # ACS về, ổn định 10 s -> dừng sau vòng hiện tại, trả quyền khi rảnh
    calls_before = len(n.clients["/agv/authority/set"].calls)
    for _ in range(40):
        Clock.t += 1; link(n, "online"); n._tick(); n._failover_tick()
        if len(n.clients["/agv/authority/set"].calls) > calls_before: break
    last = n.clients["/agv/authority/set"].calls[-1]
    assert last.authority == 2 and last.requested_by == "failover:acs_restored"
    assert not n._program.running and n._order is None                          # không giật quyền giữa vòng
    assert n.pubs["/speed_limit"].sent[-1].speed_limit == 100.0                 # khôi phục tốc độ
    mode(n, 2, 0)
    for _ in range(3):
        Clock.t += 1; link(n, "online"); n._tick(); n._failover_tick()
    assert n._failover.state == "ONLINE"
    hist = msgs(n, "/agv/mission/history")[-1]["orders"]
    assert any(h["order_id"] == "A9" for h in hist) and any(h["source"] == "STANDALONE" for h in hist)


def test_bridge_dying_counts_as_acs_lost():
    n, _ = make_node(acs_link_stale_s=5.0, acs_lost_after_s=10.0); mode(n, 2, 0); link(n, "online")
    for _ in range(3): Clock.t += 1; n._failover_tick()
    assert n._failover.state == "ONLINE"
    for _ in range(25): Clock.t += 1; n._tick(); n._failover_tick()           # không còn /agv/acs/link nào
    assert n._failover.state == "AUTONOMOUS"


def test_isolation_blocks_acs_and_never_hands_back():
    n, d = make_node(); mode(n, 2, 0); link(n, "online")
    n.subs["/agv/acs/order_raw"](M.String(data=order("I1", [nav(1), nav(2), nav(3)])))
    assert n._order is not None
    n.subs["/agv/standalone/ctl"](M.String(data=json.dumps({"cmd": "isolate", "on": True})))
    n._tick()
    assert n._order is None and n._isolated
    assert last_state(n).state == MS.STATE_CANCELLED and "isolated" in last_state(n).detail
    n.subs["/agv/acs/order_raw"](M.String(data=order("I2", [nav(1)])))
    assert msgs(n, "/agv/mission/ack")[-1]["reason"] == "acs_isolated"
    acs_action(n, "SET_AUTHORITY", authority="ACS_AUTO"); assert not any(c.authority == 2 for c in n.clients["/agv/authority/set"].calls)
    for _ in range(60): Clock.t += 1; link(n, "online"); n._tick(); n._failover_tick()
    assert not any(c.authority == 2 for c in n.clients["/agv/authority/set"].calls)    # không tự trả quyền
    assert msgs(n, "/agv/standalone/status")[-1]["failover"] == "ISOLATED"
    M.Node.overrides = {"sim_mode": True, "state_dir": d}
    assert X.ExecutiveNode()._isolated is True                                          # cờ bền qua khởi động lại
    n.subs["/agv/standalone/ctl"](M.String(data=json.dumps({"cmd": "isolate", "on": False})))
    assert not n._isolated


def test_acs_actions_unchanged_for_normal_operation():
    n, _ = make_node(); mode(n, 2, 0)
    acs_action(n, "GO_HOME")
    assert n._order is not None and n._order["order_type"] == "MOVE"
    acs_action(n, "PAUSE"); assert n._state == MS.STATE_PAUSED
    acs_action(n, "RESUME"); assert n._state == MS.STATE_EXECUTING
    acs_action(n, "CANCEL"); assert n._order is None


def test_manual_start_stop_of_program_and_invalid_program_rejected():
    n, _ = make_node(); mode(n, 1, 0)
    n.subs["/agv/standalone/program"](M.String(data=json.dumps({"name": "bad", "order": {"order_id": "x", "steps": [{"action": "FLY"}]}})))
    assert not n._program.has_program()
    n.subs["/agv/standalone/program"](M.String(data=json.dumps(PROGRAM)))
    n.subs["/agv/standalone/ctl"](M.String(data=json.dumps({"cmd": "start"})))
    assert n._program.running and n._order_source == "STANDALONE"
    n.subs["/agv/standalone/ctl"](M.String(data=json.dumps({"cmd": "stop"})))
    assert not n._program.running and n._order is None


def test_acs_taking_authority_stops_standalone():
    n, _ = make_node(); mode(n, 1, 0)
    n.subs["/agv/standalone/program"](M.String(data=json.dumps(PROGRAM)))
    n.subs["/agv/standalone/ctl"](M.String(data=json.dumps({"cmd": "start"})))
    assert n._program.running
    mode(n, 2, 0)
    assert not n._program.running and n._order is None


if __name__ == "__main__":
    fails = 0
    for name, fn in list(globals().items()):
        if name.startswith("test_"):
            try:
                fn(); print("ok  ", name)
            except Exception as e:                      # noqa: BLE001
                import traceback; fails += 1; print("FAIL", name, repr(e)); traceback.print_exc(limit=3)
    sys.exit(1 if fails else 0)


def test_localization_lost_pauses_running_mission_425():
    n, _ = make_node(); mode(n, 1)
    n.subs["/agv/hmi/order_raw"](M.String(data=order("L1", [nav(1, x=5.0), nav(2, x=9.0)])))
    run(n, 0.4)
    assert last_state(n).state == MS.STATE_EXECUTING
    loc = lambda s: n.subs["/localization/quality"](M.String(data=json.dumps({"state": s})))
    loc("degraded"); run(n, 0.4)
    assert last_state(n).state == MS.STATE_EXECUTING, "định vị kém: chỉ giảm tốc, không dừng nhiệm vụ"
    loc("lost"); run(n, 0.4)
    assert last_state(n).state == MS.STATE_PAUSED and "localization" in n._detail
    loc("ok"); run(n, 0.4)
    assert last_state(n).state == MS.STATE_PAUSED, "không tự chạy lại: người vận hành kiểm tra rồi RESUME"
    hmi_action(n, "RESUME"); run(n, 0.4)
    assert last_state(n).state == MS.STATE_EXECUTING


def test_operator_at_robot_can_confirm_and_resume_own_pause_under_acs_426():
    n, _ = make_node(); mode(n, 2)                                     # ACS_AUTO
    n.subs["/agv/acs/order_raw"](M.String(data=order("A9", [nav(1, x=30.0), nav(2, x=60.0)])))
    run(n, 0.4)
    hmi_action(n, "RESUME"); assert n._state == MS.STATE_EXECUTING   # không có gì để tiếp tục
    hmi_action(n, "PAUSE"); assert n._state == MS.STATE_PAUSED
    hmi_action(n, "RESUME"); assert n._state == MS.STATE_EXECUTING, "HMI tự tạm dừng thì tự tiếp tục được"
    acs_action(n, "PAUSE"); assert n._state == MS.STATE_PAUSED
    hmi_action(n, "RESUME"); assert n._state == MS.STATE_EXECUTING, "5.5.6: người ở xe cho chạy tiếp được cả khi ACS tạm dừng"
    hmi_action(n, "PAUSE"); acs_action(n, "RESUME"); assert n._state == MS.STATE_PAUSED, "người ở xe tạm dừng thì ACS không cho chạy lại được"
    hmi_action(n, "RESUME"); acs_action(n, "PAUSE"); acs_action(n, "RESUME"); assert n._state == MS.STATE_EXECUTING
    n.subs["/localization/quality"](M.String(data=json.dumps({"state": "lost"})))
    assert n._state == MS.STATE_PAUSED
    n.subs["/localization/quality"](M.String(data=json.dumps({"state": "ok"})))
    hmi_action(n, "RESUME"); assert n._state == MS.STATE_EXECUTING, "sau khi đặt lại vị trí, người tại xe cho chạy tiếp"
    hmi_action(n, "CONFIRM"); assert n._step_idx == 0, "không ở bước xác nhận: không nhận"
    hmi_action(n, "CANCEL"); assert n._order is None, "5.5.6: người ở xe huỷ được việc của ACS"

    m, _ = make_node(); mode(m, 2)
    m.subs["/agv/acs/order_raw"](M.String(data=order("A10", [{"action": "CONFIRM", "params": {"prompt": "Dỡ hàng"}},
                                                             nav(2)])))
    run(m, 3)
    assert last_state(m).state == MS.STATE_WAITING_CONFIRM
    hmi_action(m, "CONFIRM"); run(m, 5)
    assert last_state(m).state == MS.STATE_COMPLETED, "người tại xe xác nhận dỡ hàng dưới quyền ACS"
