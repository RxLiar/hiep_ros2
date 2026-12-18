"""Tests of the pure logic of agv_diagnostics (no ROS):  python3 test/test_diagnostics.py  or  pytest test/"""
import copy
import os
import sys
import tempfile
import time

import yaml

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, os.path.dirname(HERE))
from agv_diagnostics import battery_core as B, catalog as C, comm_core as K, error_core as E, watchdog_core as W   # noqa: E402
from agv_diagnostics.error_log import ErrorLog                                                                   # noqa: E402

CAT = C.load_catalog()


def raw_doc():
    return yaml.safe_load(open(C.default_catalog_path(), encoding="utf-8"))


# ------------------------------------------------------------------ catalog
def test_shipped_catalog_is_complete():
    assert len(CAT) == 21
    for code in [f"E{n:03d}" for n in range(1, 20)] + ["E301", "E302"]:
        assert code in CAT, code
    for e in CAT.values():
        assert e.name.get("vi") and e.name.get("en") and e.name.get("ko"), e.code
        assert e.cause["vi"] and e.fix["vi"] and e.cause["en"] and e.fix["en"], e.code


def test_the_ten_codes_of_the_requirement_keep_their_meaning():
    assert CAT["E001"].source == "front_lidar" and CAT["E002"].source == "rear_lidar"
    assert CAT["E008"].cls == C.CLASS_SAFETY and CAT["E008"].ack == "physical"
    assert CAT["E004"].cls == C.CLASS_WARNING and CAT["E004"].blocks == ()
    assert CAT["E005"].ack == "physical" and CAT["E010"].ack == "physical"
    assert CAT["E009"].ack == "operator"
    assert CAT["E007"].escalation.after_s == 120.0 and CAT["E007"].escalation.to_class == C.CLASS_STOP


def test_text_falls_back_to_english_then_vietnamese():
    e = CAT["E001"]
    assert e.text("name", "ko") != e.text("name", "vi")
    assert e.text("name", "fr") == e.text("name", "en")


def test_catalog_validation_reports_everything():
    doc = raw_doc()
    doc["errors"].append(copy.deepcopy(doc["errors"][0]))                       # duplicate E001
    doc["errors"].append({"code": "X1", "class": "stop"})                       # bad code
    doc["errors"][3]["blocks"] = ["auto"]                                       # E004 is a warning
    del doc["errors"][5]["name"]["en"]
    doc["errors"][7]["ack"] = "none"                                            # E008 safety without latch
    doc["errors"][1]["class"] = "fatal"
    try:
        C.parse(doc)
        raise AssertionError("must fail")
    except C.CatalogError as exc:
        text = "\n".join(exc.errors)
        for needle in ("trùng mã", "dạng E###", "không được chặn", "thiếu bản 'en'", "phải chốt", "class phải là"):
            assert needle in text, (needle, text)


# ------------------------------------------------------------------ error state machine
def mgr(context=None):
    return E.ErrorManager(CAT, context_fn=context)


def test_debounce_no_flicker():
    m = mgr()
    assert m.report("E001", True, 0.0) == []
    assert m.report("E001", False, 0.5) == [], "0.5 s < debounce 1.0 s: nothing raised"
    assert m.active_codes() == []
    assert m.report("E001", True, 1.0) == []
    ev = m.report("E001", True, 2.1)
    assert [e.state for e in ev] == [E.RAISED] and ev[0].code == "E001" and ev[0].occurrences == 1
    assert m.active_codes() == ["E001"]


def test_self_clearing_error_needs_clear_after():
    m = mgr()
    m.report("E001", True, 0.0); m.tick(1.0)
    assert m.is_active("E001")
    m.report("E001", False, 5.0)
    assert m.tick(7.0) == [] and m.is_active("E001"), "clear_after_s is 3 s"
    ev = m.tick(8.1)
    assert [e.state for e in ev] == [E.CLEARED] and not m.is_active("E001")
    m.report("E001", True, 20.0); ev = m.tick(21.1)
    assert ev[0].occurrences == 2


def test_latched_error_waits_for_the_right_person():
    m = mgr()
    m.report("E005", True, 0.0); m.tick(0.3)
    assert m.is_active("E005")
    ok, why, _ = m.acknowledge("E005", "operator:an", 0.4)
    assert not ok and "local" in why, "E005 needs the reset at the robot"
    m.report("E005", False, 1.0)
    ev = m.tick(3.1)
    assert [e.state for e in ev] == [E.WAITING_ACK] and m.is_active("E005"), "still active, waiting"
    ok, why, _ = m.acknowledge("E005", "engineer:hiep", 3.2)
    assert not ok, "an engineer is not the physical reset"
    ok, why, ev = m.acknowledge("E005", "local:reset_button", 3.3)
    assert ok and [e.state for e in ev] == [E.ACKNOWLEDGED] and not m.is_active("E005")


def test_cannot_acknowledge_while_the_cause_is_still_there():
    m = mgr()
    m.report("E009", True, 0.0); m.tick(0.6)
    ok, why, _ = m.acknowledge("E009", "operator:an", 0.7)
    assert not ok and "vẫn còn" in why


def test_roles():
    assert E.role_of("engineer:hiep") == "engineer" and E.role_of("local:btn") == "local"
    assert E.role_of("operator:an") == "operator" and E.role_of("an") == "operator" and E.role_of("") == ""
    assert E.may_acknowledge("operator", "engineer:x") and not E.may_acknowledge("engineer", "an")
    assert not E.may_acknowledge("operator", "")


def test_condition_returning_while_latched_keeps_it_active():
    m = mgr()
    m.report("E009", True, 0.0); m.tick(0.6)
    m.report("E009", False, 1.0); m.tick(3.1)
    assert [e.state for e in m.active_events(3.2)] == [E.WAITING_ACK]
    ev = m.report("E009", True, 4.0)
    assert [e.state for e in ev] == [E.RAISED] and [e.state for e in m.active_events(4.0)] == [E.RAISED]


def test_warning_escalates_to_stop():
    m = mgr()
    m.report("E007", True, 0.0); m.tick(1.0)
    assert m.blocking("auto") == [] and m.safety_codes() == []
    ev = m.tick(121.5)
    assert ev and ev[0].error_class == C.CLASS_STOP and "escalated" in ev[0].detail and ev[0].blocks == 1
    assert m.blocking("auto") == ["E007"] and m.blocking("manual") == []


def test_blocking_and_safety_lists():
    m = mgr()
    for code in ("E001", "E003", "E004", "E016"):
        m.report(code, True, 0.0)
    m.tick(3.0)
    assert m.blocking("auto") == ["E001", "E003"]
    assert m.blocking("manual") == ["E001", "E016"]
    assert "E004" not in m.blocking("auto") + m.blocking("manual")
    m.report("E008", True, 4.0)
    assert m.safety_codes() == ["E008"]


def test_events_carry_the_context_and_never_hide_an_error_when_it_breaks():
    m = mgr(lambda: {"mode": "AUTO", "config_hash": "abc"})
    m.report("E012", True, 0.0)
    ev = m.tick(1.1)
    assert ev[0].context == {"mode": "AUTO", "config_hash": "abc"}
    def boom(): raise RuntimeError("x")
    m2 = mgr(boom); m2.report("E012", True, 0.0)
    assert m2.tick(1.1)[0].context == {"context_error": True}


def test_unknown_code_is_refused():
    try:
        mgr().report("E999", True, 0.0)
        raise AssertionError
    except E.UnknownError:
        pass


# ------------------------------------------------------------------ error log
def test_error_log_round_trip_and_persistence():
    d = tempfile.mkdtemp(); p = os.path.join(d, "sub", "errors.db")
    log = ErrorLog(p)
    m = mgr(lambda: {"config_hash": "h123", "pose": [1.0, 2.0, 0.5], "mode": "AUTO"})
    m.report("E001", True, 0.0)
    for ev in m.tick(1.2):
        log.record(ev)
    rows = log.query()
    assert len(rows) == 1 and rows[0]["code"] == "E001" and rows[0]["config_hash"] == "h123"
    assert rows[0]["context"]["pose"] == [1.0, 2.0, 0.5] and rows[0]["ts_iso"].startswith("20")
    log.close()
    again = ErrorLog(p)
    assert again.count() == 1 and again.query(code="E001") and not again.query(code="E002")
    again.close()


def test_error_log_prunes_by_count_and_age():
    log = ErrorLog(":memory:", max_rows=10, keep_days=1.0)
    ev = E.Event(0, "E004", 0, 0, 0, "navigation", "x", "", 1)
    for i in range(30):
        log.record(ev)
    log.prune()
    assert log.count() == 10
    log.record(ev, wall_time=time.time() - 3 * 86400)
    log.prune()
    assert all(r["ts"] > time.time() - 86400 for r in log.query(limit=100))


# ------------------------------------------------------------------ watchdog
RULES = W.rules_from_list([
    {"name": "front_lidar", "code": "E001", "topic": "/front_lidar/scan", "type": "sensor_msgs/msg/LaserScan", "timeout_s": 1.0, "grace_s": 5.0},
    {"name": "mode_manager", "code": "E019", "topic": "/agv/heartbeat/mode_manager", "type": "agv_interfaces/msg/Heartbeat", "timeout_s": 2.0, "grace_s": 5.0},
    {"name": "safety_monitor", "code": "E019", "topic": "/safety_state", "type": "std_msgs/msg/String", "timeout_s": 1.0, "grace_s": 5.0}])


def test_watchdog_grace_timeout_and_recovery():
    w = W.Watchdog(RULES, start=0.0)
    assert w.failing(4.0) == {}, "inside the start-up grace"
    assert set(w.failing(5.5)) == {"front_lidar", "mode_manager", "safety_monitor"}, "never seen = failure after grace"
    for name in ("front_lidar", "mode_manager", "safety_monitor"):
        w.feed(name, 6.0)
    assert w.failing(6.5) == {}
    assert set(w.failing(7.5)) == {"front_lidar", "safety_monitor"}
    codes = w.by_code(7.5)
    assert codes["E001"][0] and codes["E019"][0] and "safety_monitor" in codes["E019"][1] and "mode_manager" not in codes["E019"][1]
    assert not w.by_code(6.5)["E001"][0]


def test_watchdog_rule_validation():
    for bad in ([{"name": "a"}], [{"name": "a", "code": "E001", "topic": "/t", "type": "x", "timeout_s": 0}]):
        try:
            W.rules_from_list(bad); raise AssertionError
        except ValueError:
            pass
    try:
        W.rules_from_list([RULES[0].__dict__ | {"type": "t"}] * 2 if False else
                          [{"name": "a", "code": "E001", "topic": "/t", "type": "x", "timeout_s": 1}] * 2)
        raise AssertionError
    except ValueError:
        pass


# ------------------------------------------------------------------ comm health
def test_link_tracker_states():
    t = K.LinkTracker("can:keya", "can", timeout_s=2.0)
    assert t.snapshot(0.0)["state"] == K.UNKNOWN
    t.rx(1.0, latency_ms=3.0); t.tx(); t.error("E011", "bus-off")
    s = t.snapshot(1.2)
    assert s["state"] == K.CONNECTED and s["rx_count"] == 1 and s["tx_count"] == 1 and s["error_count"] == 1 and s["latency_ms"] == 3.0
    assert t.snapshot(2.5)["state"] == K.DEGRADED
    assert t.snapshot(4.0)["state"] == K.DISCONNECTED
    t.rx(5.0); t.connected_hint = False
    assert t.snapshot(5.1)["state"] == K.DISCONNECTED


def test_aggregator_marks_a_silent_adapter_and_maps_errors():
    rules = K.rules_from_list([{"link": "can:keya", "code": "E009"}, {"link": "opcua:*", "code": "E013"},
                               {"link": "mqtt", "code": "E015", "when": "degraded"}])
    a = K.CommAggregator(start=0.0, stale_after_s=3.0, expected=["can:keya", "mqtt"], grace_s=10.0, rules=rules)
    good = lambda n, st=K.CONNECTED: {"name": n, "protocol": "x", "state": st, "last_rx_age_s": 0.1, "rx_count": 5,
                                      "tx_count": 5, "error_count": 0, "latency_ms": -1.0, "last_error_code": "", "detail": ""}
    a.update(good("can:keya"), 1.0); a.update(good("opcua:ST_A"), 1.0); a.update(good("mqtt", K.DEGRADED), 1.0)
    c = a.conditions(2.0)
    assert not c["E009"][0] and not c["E013"][0] and c["E015"][0], "degraded mqtt counts for a 'degraded' rule"
    c = a.conditions(5.0)
    assert c["E009"][0] and "im lặng" in c["E009"][1] and c["E013"][0], "no report for 4 s = disconnected"
    a2 = K.CommAggregator(start=0.0, expected=["can:keya"], grace_s=10.0, rules=rules)
    assert a2.links(5.0)[0]["state"] == K.UNKNOWN and not a2.conditions(5.0)["E009"][0]
    assert a2.links(11.0)[0]["state"] == K.DISCONNECTED and a2.conditions(11.0)["E009"][0], "adapter never started"


def test_comm_rule_validation():
    try:
        K.rules_from_list([{"link": "x", "code": "E1", "when": "never"}]); raise AssertionError
    except ValueError:
        pass


# ------------------------------------------------------------------ battery
def test_battery_percentage_normalisation():
    n = B.normalize_percentage
    assert n(0.5) == 50.0 and n(73.0) == 73.0 and n(1.0) == 100.0 and n(float("nan")) is None and n(-1) is None and n(None) is None


def test_voltage_estimate_is_monotonic_and_bounded():
    vals = [B.soc_from_voltage(v, 8) for v in (18, 24, 25.6, 26.4, 27.2, 28, 30)]
    assert vals == sorted(vals) and vals[0] == 0.0 and vals[-1] == 100.0
    assert 15 <= B.soc_from_voltage(25.6, 8) <= 25, "nominal 25.6 V is about 20 %"


def test_battery_thresholds_with_hysteresis():
    b = B.BatteryMonitor(start=0.0, low_pct=20, critical_pct=10, hysteresis_pct=2, comm_timeout_s=5.0)
    b.update(1.0, 26.0, 0.50)
    c = b.conditions(1.0)
    assert not c["E301"][0] and not c["E302"][0] and not c["E007"][0]
    b.update(2.0, 25.0, 0.19)
    assert b.conditions(2.0)["E301"][0] and b.source == "bms"
    b.update(3.0, 25.0, 0.21)
    assert b.conditions(3.0)["E301"][0], "21 % < 20 + 2: stays low (hysteresis)"
    b.update(4.0, 25.0, 0.23)
    assert not b.conditions(4.0)["E301"][0]
    b.update(5.0, 24.0, 0.09)
    c = b.conditions(5.0)
    assert c["E302"][0] and not c["E301"][0] and "9%" in c["E302"][1]


def test_battery_comm_lost_and_fallback_to_voltage():
    b = B.BatteryMonitor(start=0.0, comm_timeout_s=5.0)
    assert not b.conditions(4.0)["E007"][0] and b.conditions(5.5)["E007"][0], "never heard from the BMS"
    b.update(6.0, voltage_v=25.0, percentage=float("nan"))
    assert b.source == "voltage_estimate" and b.pct is not None and not b.conditions(6.5)["E007"][0]
    assert b.conditions(12.0)["E007"][0]
    assert not b.conditions(12.0)["E301"][0], "a stale reading must not raise a charge warning"


if __name__ == "__main__":
    failed = 0
    for name, fn in list(globals().items()):
        if name.startswith("test_") and callable(fn):
            try:
                fn(); print("ok  ", name)
            except Exception as exc:                                  # noqa: BLE001
                failed += 1; print("FAIL", name, "->", repr(exc)[:400])
    sys.exit(1 if failed else 0)
