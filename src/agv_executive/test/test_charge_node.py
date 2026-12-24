"""ExecutiveNode thật (rclpy giả) + tự về sạc 4.17: pin thấp, khẩn cấp, chính sách nhiệm vụ/sau sạc, tự chủ, tiếp xúc PLC."""
import json, os, sys
HERE = os.path.dirname(__file__)
sys.path.insert(0, HERE); sys.path.insert(0, os.path.join(HERE, ".."))
import mock_exec_ros as M
M.install()
from test_executive_node import (Clock, make_node, mode, msgs, nav, order, hmi_action, link, last_state, MS)  # noqa: E402

ST = [{"id": "CHG_A", "x": 0.0, "y": 0.0, "yaw": 0.0}, {"id": "CHG_B", "x": 20.0, "y": 0.0, "yaw": 1.57}]


def cfg(n, **kw): n.subs["/agv/charge/config"](M.String(data=json.dumps(kw)))
def stations(n, sts=ST): n.subs["/agv/charge/stations"](M.String(data=json.dumps(sts)))
def pose(n, x, y):
    p = M.PoseWithCovarianceStamped(); p.pose.pose.position.x, p.pose.pose.position.y = x, y
    n.subs["/amcl_pose"](p)
def batt(n, pct, cur=float("nan")): n.subs["/agv/battery"](M.BatteryState(percentage=pct / 100.0, current=cur))
def plc(n, sensor_mask=0, pio_in=0, online=True):
    n.subs["/agv/plc/io_state"](M.PlcIoState(online=online, sensor_mask=sensor_mask, pio_in_mask=pio_in))
def cstat(n): return msgs(n, "/agv/charge/status")[-1]
def ctl(n, **d): n.subs["/agv/charge/ctl"](M.String(data=json.dumps(d)))


def drive(n, seconds, pct=80.0, cur=float("nan"), **plc_kw):
    """Chạy tick, mỗi giây cấp lại dữ liệu pin (và PLC nếu có)."""
    for _ in range(int(seconds)):
        batt(n, pct, cur)
        if plc_kw:
            plc(n, **plc_kw)
        for _ in range(5):
            Clock.t += 0.2
            n._tick()
        n._failover_tick()


def route(oid, nwp=3, tasks_in=None):
    """Order như HMI: mỗi waypoint một NAVIGATE + một WAIT, gắn meta.wp."""
    steps = []
    for w in range(nwp):
        steps.append(nav(len(steps), x=float(w + 1), meta={"wp": w, "kind": "move"}))
        steps.append({"step_id": f"T{w}", "action": "WAIT", "station_id": f"ST{w}", "params": {"seconds": 1},
                      "meta": {"wp": w, "kind": "task"}})
    return order(oid, steps)


def setup(**kw):
    n, d = make_node(**kw)
    mode(n, 1)                      # AUTO + LOCAL_HMI
    stations(n)
    return n, d


def cur_order(n): return n._order


# ── cấu hình ────────────────────────────────────────────────
def test_config_roundtrip_and_persist_across_restart():
    n, d = setup()
    cfg(n, low_pct=30, emergency_pct=15, full_pct=95, mission_policy="finish_route", resume_policy="idle",
        contact_source="sensor_mask", contact_bit=9)
    s = cstat(n)
    assert (s["cfg"]["low_pct"], s["cfg"]["emergency_pct"], s["cfg"]["full_pct"]) == (30, 15, 95)
    assert s["cfg"]["mission_policy"] == "finish_route" and s["cfg"]["contact_bit"] == 9
    n2, _ = make_node(state_dir=d)                         # khởi động lại, không có HMI
    c = n2._charge.cfg
    assert (c.low_pct, c.mission_policy, c.resume_policy, c.contact_source, c.contact_bit) == (30, "finish_route", "idle", "sensor_mask", 9)
    assert [s["id"] for s in n2._charge_stations] == ["CHG_A", "CHG_B"]       # trạm cũng được nhớ


def test_config_warning_published():
    n, _ = setup()
    cfg(n, emergency_pct=8)
    assert any(w.startswith("emergency_below_e302") for w in cstat(n)["warnings"])


# ── pin thấp, rảnh ───────────────────────────────────────────
def test_idle_low_battery_goes_to_nearest_station_and_charges_until_full():
    n, _ = setup()
    pose(n, 18.0, 1.0)
    drive(n, 2, pct=22)
    o = cur_order(n)
    assert o["order_type"] == "CHARGE" and n._order_source == "CHARGE"
    assert o["steps"][0]["station_id"] == "CHG_B" and abs(o["steps"][0]["pose"]["yaw"] - 1.57) < 1e-9
    drive(n, 6, pct=22)
    assert last_state(n).state == MS.STATE_CHARGING and cstat(n)["state"] == "CHARGING" and cstat(n)["target"] == "CHG_B"
    drive(n, 5, pct=60, cur=5.0)
    assert last_state(n).state == MS.STATE_CHARGING
    drive(n, 2, pct=91, cur=5.0)
    assert cur_order(n) is None and last_state(n).state == MS.STATE_COMPLETED
    assert cstat(n)["state"] == "NORMAL"
    assert msgs(n, "/agv/mission/history")[-1]["orders"][-1]["order_type"] == "CHARGE"


def test_default_policies_visible_in_status():
    n, _ = setup()
    drive(n, 1, pct=80)
    c = cstat(n)["cfg"]
    assert (c["low_pct"], c["emergency_pct"], c["full_pct"]) == (25.0, 12.0, 90.0)


def test_no_action_when_battery_ok_or_unknown():
    n, _ = setup()
    drive(n, 5, pct=60)
    assert cur_order(n) is None
    n2, _ = setup()
    for _ in range(50):
        Clock.t += 0.2; n2._tick()                       # chưa từng có dữ liệu pin
    assert cur_order(n2) is None and cstat(n2)["pct"] is None


def test_stale_battery_is_treated_as_unknown():
    n, _ = setup()
    drive(n, 1, pct=10)                                  # đã thấp -> đang đi sạc
    assert cur_order(n) is not None
    n2, _ = setup()
    batt(n2, 10)
    for _ in range(80):                                  # 16 s không cập nhật
        Clock.t += 0.2; n2._tick()
    assert cur_order(n2) is None or cur_order(n2)["order_type"] == "CHARGE"
    assert cstat(n2)["pct"] is None


# ── nhiệm vụ dở ──────────────────────────────────────────────
def test_finish_waypoint_then_abandon_then_resume_after_full():
    n, _ = setup()
    n.subs["/agv/hmi/order_raw"](M.String(data=route("R1")))
    drive(n, 1, pct=40)                                  # đang ở waypoint 0
    assert n._order["order_id"] == "R1"
    drive(n, 1, pct=24)                                  # pin tụt giữa waypoint 0
    assert n._order["order_id"] == "R1" and cstat(n)["state"] == "PENDING"
    drive(n, 6, pct=24)                                  # xong wp0 (NAV 2s + WAIT 1s) -> bỏ trước wp1
    o = cur_order(n)
    assert o["order_type"] == "CHARGE", "phải bỏ phần còn lại sau khi xong điểm hiện tại"
    h = msgs(n, "/agv/mission/history")[-1]["orders"]
    r1 = [e for e in h if e["order_id"] == "R1"][-1]
    assert r1["state"] == "CANCELLED" and "battery_low" in r1["detail"] and r1["step_index"] == 2
    assert cstat(n)["saved"]["from_step"] == 2
    drive(n, 6, pct=24)
    assert last_state(n).state == MS.STATE_CHARGING
    drive(n, 2, pct=92, cur=4.0)
    o = cur_order(n)
    assert o is not None and o["order_id"].startswith("R1-R") and len(o["steps"]) == 4       # wp1 + wp2
    assert n._order_source == "LOCAL_HMI" and o["steps"][0]["meta"]["wp"] == 1
    drive(n, 12, pct=92)
    assert cur_order(n) is None and last_state(n).state == MS.STATE_COMPLETED
    assert cstat(n)["saved"] is None


def test_finish_route_waits_whole_route():
    n, _ = setup()
    cfg(n, mission_policy="finish_route")
    n.subs["/agv/hmi/order_raw"](M.String(data=route("R2", nwp=2)))
    drive(n, 1, pct=24)
    drive(n, 4, pct=24)                                  # qua hết wp0 nhưng chưa hết route
    assert n._order["order_id"] == "R2"
    drive(n, 6, pct=24)                                  # hết route -> về sạc, không có phần nào bị bỏ
    assert cur_order(n)["order_type"] == "CHARGE"
    assert [e for e in msgs(n, "/agv/mission/history")[-1]["orders"] if e["order_id"] == "R2"][-1]["state"] == "COMPLETED"
    assert cstat(n)["saved"] is None


def test_emergency_abandons_mid_step_slows_down_and_resumes_same_step():
    n, _ = setup()
    n.subs["/agv/hmi/order_raw"](M.String(data=route("R3", nwp=3)))
    drive(n, 1, pct=50)
    n.subs["/agv/battery"](M.BatteryState(percentage=0.11, current=float("nan")))
    Clock.t += 0.2; n._tick()
    assert cur_order(n)["order_type"] == "CHARGE"
    sl = [m for m in n.pubs["/speed_limit"].sent]
    assert sl and sl[-1].speed_limit == 50.0 and sl[-1].percentage is True
    sv = cstat(n)["saved"]
    assert sv["kind"] == "route" and sv["from_step"] == 0 and sv["order_id"] == "R3"
    drive(n, 8, pct=11)
    assert last_state(n).state == MS.STATE_CHARGING
    assert n._speed_limited is False and n.pubs["/speed_limit"].sent[-1].speed_limit == 100.0   # đã vào trạm: bỏ giới hạn
    drive(n, 1, pct=95, cur=3.0)
    assert cur_order(n)["order_id"].startswith("R3-R") and len(cur_order(n)["steps"]) == 6


def test_resume_policy_idle_does_not_rerun():
    n, _ = setup()
    cfg(n, resume_policy="idle")
    n.subs["/agv/hmi/order_raw"](M.String(data=route("R4")))
    drive(n, 1, pct=24)
    drive(n, 8, pct=24)
    assert cur_order(n)["order_type"] == "CHARGE"
    drive(n, 3, pct=24)
    drive(n, 2, pct=95, cur=3.0)
    assert cur_order(n) is None and last_state(n).state == MS.STATE_COMPLETED
    drive(n, 10, pct=95)
    assert cur_order(n) is None and cstat(n)["saved"] is None


def test_acs_order_is_abandoned_but_not_resumed():
    n, _ = setup()
    mode(n, 2)                                           # ACS_AUTO
    n.subs["/agv/acs/order_raw"](M.String(data=route("A1")))
    assert n._order["order_id"] == "A1"
    drive(n, 1, pct=10)
    assert cur_order(n)["order_type"] == "CHARGE" and n._order_source == "CHARGE"
    assert cstat(n)["saved"] is None
    drive(n, 8, pct=10)
    drive(n, 2, pct=95, cur=3.0)
    assert cur_order(n) is None                          # ACS tự giao lại


def test_new_work_rejected_while_going_or_charging_cancel_allows_it():
    n, _ = setup()
    drive(n, 1, pct=20)
    assert cur_order(n)["order_type"] == "CHARGE"
    n.subs["/agv/hmi/order_raw"](M.String(data=route("X1")))
    ack = msgs(n, "/agv/mission/ack")[-1]
    assert ack["accepted"] is False and ack["reason"].startswith("charging")
    drive(n, 8, pct=20)
    assert last_state(n).state == MS.STATE_CHARGING
    hmi_action(n, "CANCEL")
    assert cur_order(n) is None and cstat(n)["state"] == "SUPPRESSED"
    drive(n, 3, pct=20)
    assert cur_order(n) is None                          # không tự về sạc lại sau khi người dùng huỷ
    n.subs["/agv/hmi/order_raw"](M.String(data=route("X2")))
    assert n._order["order_id"] == "X2"


def test_cancel_via_ctl_topic_during_going():
    n, _ = setup()
    drive(n, 1, pct=20)
    ctl(n, cmd="cancel")
    assert cur_order(n) is None and cstat(n)["state"] == "SUPPRESSED"
    drive(n, 1, pct=60)
    assert cstat(n)["state"] == "NORMAL"


def test_charge_orders_still_accepted_while_charging_manual_go_charge():
    n, _ = setup()
    hmi_action(n, "GO_CHARGE", station_id="CHG_B")
    o = cur_order(n)
    assert o["order_type"] == "CHARGE" and o["steps"][0]["pose"]["x"] == 20.0 and o["steps"][0]["station_id"] == "CHG_B"
    drive(n, 1, pct=70)
    assert cstat(n)["state"] == "GOING"


# ── tín hiệu tiếp xúc PLC ────────────────────────────────────
def test_contact_signal_confirms_charging_and_loss_triggers_redock():
    n, _ = setup()
    cfg(n, contact_source="sensor_mask", contact_bit=8, lost_timeout_s=5)
    drive(n, 1, pct=20, sensor_mask=0)
    drive(n, 6, pct=20, sensor_mask=0)
    assert last_state(n).state == MS.STATE_CHARGING
    drive(n, 3, pct=30, sensor_mask=1 << 8)
    s = cstat(n)
    assert s["contact"] is True and s["charging"] is True and s["state"] == "CHARGING"
    first_id = cur_order(n)["order_id"]
    drive(n, 9, pct=30, sensor_mask=0)                   # mất tiếp xúc quá lâu
    assert cstat(n)["state"] in ("GOING", "CHARGING") and cur_order(n)["order_id"] != first_id
    assert cstat(n)["attempts"] == 2


def test_contact_active_low_and_pio_in_source():
    n, _ = setup()
    cfg(n, contact_source="pio_in", contact_bit=5, contact_active_high=False)
    drive(n, 8, pct=20, sensor_mask=0, pio_in=0)
    assert cstat(n)["contact"] is True                   # active-low: bit=0 -> tiếp xúc
    drive(n, 1, pct=20, sensor_mask=0, pio_in=1 << 5)
    assert cstat(n)["contact"] is False


def test_plc_offline_or_stale_gives_no_contact():
    n, _ = setup()
    cfg(n, contact_source="sensor_mask", contact_bit=8)
    drive(n, 1, pct=60, sensor_mask=1 << 8, online=False)
    assert cstat(n)["contact"] is None
    plc(n, sensor_mask=1 << 8)
    for _ in range(25):                                  # 5 s không cập nhật PLC
        Clock.t += 0.2; n._tick()
        batt(n, 60)
    assert cstat(n)["contact"] is None


def test_no_charging_detected_ends_in_fault_not_endless_loop():
    n, _ = setup()
    cfg(n, verify_timeout_s=10, max_attempts=2)
    drive(n, 60, pct=20, cur=0.0)                        # BMS báo dòng 0 => không sạc
    s = cstat(n)
    assert s["state"] == "FAULT" and cur_order(n) is None
    ctl(n, cmd="reset")
    assert cstat(n)["state"] == "NORMAL"


# ── điều kiện chặn ──────────────────────────────────────────
def test_not_auto_mode_is_reported_not_forced():
    n, _ = setup()
    n.sim_mode = False                                   # sim_mode bỏ qua kiểm tra AUTO; thử đúng như robot thật
    mode(n, 1, mode_=1)                                  # MANUAL
    drive(n, 3, pct=10)
    assert cur_order(n) is None and cstat(n)["blocked"] == "not_auto"
    mode(n, 1, mode_=0)
    drive(n, 1, pct=10)
    assert cur_order(n)["order_type"] == "CHARGE"


def test_no_station_known_blocks_unless_fallback():
    n, _ = make_node(); mode(n, 1)
    drive(n, 3, pct=10)
    assert cur_order(n) is None and cstat(n)["blocked"] == "no_station"
    n2, _ = make_node(charger_fallback=True, charger_x=3.0, charger_y=4.0); mode(n2, 1)
    drive(n2, 1, pct=10)
    o = cur_order(n2)
    assert o["steps"][0]["pose"]["x"] == 3.0 and o["steps"][0]["pose"]["y"] == 4.0


def test_disabled_never_acts():
    n, _ = setup()
    cfg(n, enabled=False)
    drive(n, 3, pct=3)
    assert cur_order(n) is None


# ── chương trình tự chủ ──────────────────────────────────────
def _program(n):
    n.subs["/agv/standalone/program"](M.String(data=json.dumps(
        {"name": "P", "repeat": True, "speed_pct": 60, "interval_s": 1, "order": json.loads(route("PROG", nwp=2))})))


def _standalone_running(n):
    link(n, "online"); drive(n, 1, pct=80)
    link(n, "lost")
    for _ in range(40):
        Clock.t += 1.0; link(n, "lost"); batt(n, 80); n._failover_tick()
        for _ in range(5):
            Clock.t += 0.2; n._tick()
    assert n._program.running and n._order_source in ("STANDALONE", "")


def test_standalone_parks_for_charge_and_restarts_after_full():
    n, _ = setup()
    _program(n)
    _standalone_running(n)
    assert n._program.running
    drive(n, 1, pct=24)
    drive(n, 10, pct=24)
    assert cur_order(n) is not None and cur_order(n)["order_type"] == "CHARGE"
    assert not n._program.running and cstat(n)["standalone_hold"] is True
    drive(n, 6, pct=24)
    for _ in range(15):                                 # failover tiếp tục đòi START_STANDALONE: bị chặn khi đang sạc
        Clock.t += 1.0; link(n, "lost"); n._failover_tick()
    assert cur_order(n)["order_type"] == "CHARGE"
    drive(n, 2, pct=95, cur=3.0)
    assert n._program.running and n._order_source == "STANDALONE"


def test_standalone_idle_policy_stays_idle_until_manual_start():
    n, _ = setup()
    cfg(n, resume_policy="idle")
    _program(n)
    _standalone_running(n)
    drive(n, 1, pct=24)
    drive(n, 12, pct=24)
    drive(n, 2, pct=95, cur=3.0)
    for _ in range(15):
        Clock.t += 1.0; link(n, "lost"); n._failover_tick()
        Clock.t += 0.2; n._tick()
    assert cur_order(n) is None and not n._program.running
    n.subs["/agv/standalone/ctl"](M.String(data=json.dumps({"cmd": "start"})))
    assert n._program.running and n._order_source == "STANDALONE"


def test_standalone_finish_route_policy_charges_after_cycle():
    n, _ = setup()
    cfg(n, mission_policy="finish_route")
    _program(n)
    _standalone_running(n)
    drive(n, 1, pct=24)
    for _ in range(30):
        drive(n, 1, pct=24)
        if cur_order(n) and cur_order(n)["order_type"] == "CHARGE":
            break
    assert cur_order(n)["order_type"] == "CHARGE" and not n._program.running
    drive(n, 8, pct=24)
    drive(n, 2, pct=95, cur=3.0)
    assert n._program.running


def test_cleanup_speed_limit_after_charge_done():
    n, _ = setup()
    drive(n, 1, pct=10)
    assert n._speed_limited is True
    drive(n, 8, pct=10)
    drive(n, 2, pct=95, cur=3.0)
    assert n._speed_limited is False


def test_status_published_latched_with_expected_fields():
    n, _ = setup()
    drive(n, 1, pct=60)
    s = cstat(n)
    for k in ("state", "level", "pct", "charging", "contact", "blocked", "saved", "stations", "cfg", "warnings", "robot_id"):
        assert k in s
    assert s["robot_id"] == "R1" and s["stations"] == 2


def test_430_regenerative_current_is_not_charging():
    n, _ = setup()
    m = M.BatteryState(percentage=0.5, current=25.0); m.power_supply_status = 2      # đang hãm, node pin báo KHÔNG sạc
    n.subs["/agv/battery"](m); assert n._batt[1] == 0.0
    m = M.BatteryState(percentage=0.5, current=25.0); m.power_supply_status = 1
    n.subs["/agv/battery"](m); assert n._batt[1] == 25.0
    batt(n, 50, 25.0); assert n._batt[1] == 25.0                                    # node pin cũ không báo trạng thái


# ── 5.1: ACS giữ quyền thì ACS gọi xe đi sạc ─────────────────
def test_low_battery_under_acs_waits_for_acs_but_emergency_still_goes():
    n, d = make_node()
    from agv_interfaces.msg import ModeState
    mode(n, 1); stations(n); n._authority = ModeState.AUTHORITY_ACS_AUTO
    drive(n, 5, pct=20.0)
    assert cur_order(n) is None and cstat(n)["state"] == "NORMAL" and cstat(n)["blocked"] == "acs", "ACS theo khoá đường, xe không tự đi"
    n._authority = ModeState.AUTHORITY_LOCAL_HMI; drive(n, 3, pct=20.0)
    assert cstat(n)["state"] in ("GOING", "CHARGING"), "mất ACS / quyền tại xe: tự về sạc như cũ"
    n2, _ = make_node(); mode(n2, 1); stations(n2); n2._authority = ModeState.AUTHORITY_ACS_AUTO
    drive(n2, 3, pct=11.0); assert cur_order(n2)["order_type"] == "CHARGE", "khẩn cấp: không chờ ACS nữa"


def test_go_charge_action_reports_the_station_name():
    n, d = setup(); stations(n, [dict(ST[0], name="Sạc A")])
    hmi_action(n, "GO_CHARGE"); drive(n, 2, pct=60.0)
    assert cur_order(n)["order_type"] == "CHARGE" and cstat(n)["state"] in ("GOING", "CHARGING") and cstat(n)["target"] == "Sạc A"


def test_hien_ten_tram_khi_lenh_sac_do_hmi_gui():
    """5.1: lệnh sạc gửi từ HMI (không qua bộ tự về sạc) vẫn báo đúng tên trạm, không hiện tên trạm của lần trước."""
    n, _ = setup()
    n._charge_target = "Trạm cũ"
    o = {"order_id": "HMI-1", "order_type": "CHARGE", "steps": [
        {"step_id": "S1", "action": "NAVIGATE", "station_id": "Sạc tay", "pose": {"x": 1.0, "y": 0.0, "yaw": 0.0}, "released": True},
        {"step_id": "S2", "action": "CHARGE_START", "station_id": "Sạc tay", "released": True}]}
    n.subs["/agv/hmi/order_raw"](M.String(data=json.dumps(o)))
    drive(n, 1, pct=60)
    s = cstat(n)
    assert (s["state"], s["target"]) == ("GOING", "Sạc tay")


def test_lai_tay_giua_chung_thi_tam_dung_va_chi_chay_tiep_khi_ve_auto():
    """5.1.2: chuyển MANUAL giữa chuyến -> PAUSED; RESUME khi còn MANUAL bị từ chối kèm lý do."""
    n, _ = make_node(); n.sim_mode = False; mode(n, 1)
    n._loc_state = "ok"; n.subs["/agv/hmi/order_raw"](M.String(data=order("O1", [nav(1)])))
    n._state = MS.STATE_EXECUTING
    mode(n, 1, mode_=1); assert n._state == MS.STATE_PAUSED and "manual" in n._detail
    hmi_action(n, "RESUME"); assert n._state == MS.STATE_PAUSED
    mode(n, 1, mode_=0); hmi_action(n, "RESUME"); assert n._state == MS.STATE_EXECUTING
