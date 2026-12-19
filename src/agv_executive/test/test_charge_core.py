"""Lõi tự về sạc (thuần Python)."""

from agv_executive import charge_core as cc
from agv_executive.charge_core import ChargeConfig, ChargeController, ChargeInputs as I


def ctl(**kw):
    return ChargeController(ChargeConfig(**kw))


# ── cấu hình ────────────────────────────────────────────────
def test_defaults():
    c = ChargeConfig()
    assert (c.low_pct, c.emergency_pct, c.full_pct) == (25.0, 12.0, 90.0)
    assert c.mission_policy == "finish_waypoint" and c.resume_policy == "resume" and c.contact_source == "none"


def test_config_clamp_and_relations():
    c, w = cc.config_from_dict({"low_pct": 30, "emergency_pct": 40, "full_pct": 32})
    assert c.emergency_pct < c.low_pct < c.full_pct
    assert any(x.startswith("emergency_adjusted") for x in w) and any(x.startswith("full_adjusted") for x in w)


def test_config_warns_below_e302():
    c, w = cc.config_from_dict({"emergency_pct": 8, "low_pct": 25})
    assert c.emergency_pct == 8 and any(x.startswith("emergency_below_e302") for x in w)
    c, w = cc.config_from_dict({"emergency_pct": 12})
    assert not w


def test_config_rejects_garbage():
    c, w = cc.config_from_dict({"low_pct": "abc", "mission_policy": "x", "contact_source": "zzz", "contact_bit": "q",
                                "enabled": "off", "max_attempts": None})
    assert c.low_pct == 25.0 and c.mission_policy == "finish_waypoint" and c.contact_source == "none"
    assert c.enabled is False and c.max_attempts == 3
    assert cc.config_from_dict("not a dict")[1] == ["config_not_dict"]
    c, _ = cc.config_from_dict({"low_pct": float("nan")})
    assert c.low_pct == 25.0


def test_config_bit_range_depends_on_source():
    c, _ = cc.config_from_dict({"contact_source": "pio_in", "contact_bit": 12})
    assert c.contact_bit == 7
    c, _ = cc.config_from_dict({"contact_source": "sensor_mask", "contact_bit": 12})
    assert c.contact_bit == 12


def test_config_roundtrip():
    c, _ = cc.config_from_dict({"low_pct": 30, "full_pct": 95, "mission_policy": "finish_route", "resume_policy": "idle"})
    c2, w = cc.config_from_dict(c.to_dict())
    assert c2 == c and not w


# ── tiếp xúc ────────────────────────────────────────────────
def test_read_contact():
    c = ChargeConfig(contact_source="sensor_mask", contact_bit=8)
    assert cc.read_contact(c, 1 << 8, None) is True
    assert cc.read_contact(c, 0xFF, None) is False
    assert cc.read_contact(c, None, 0xFF) is None
    c.contact_active_high = False
    assert cc.read_contact(c, 0, None) is True and cc.read_contact(c, 1 << 8, None) is False
    c = ChargeConfig(contact_source="pio_in", contact_bit=5)
    assert cc.read_contact(c, 0xFFFF, 1 << 5) is True and cc.read_contact(c, 0xFFFF, 0) is False
    assert cc.read_contact(ChargeConfig(), 0xFFFF, 0xFF) is None


# ── chọn trạm ───────────────────────────────────────────────
def test_pick_station():
    sts = [{"id": "A", "x": 0, "y": 0}, {"id": "B", "x": 10, "y": 0}, {"id": "C", "x": "bad", "y": 1}]
    assert cc.pick_station(sts, (9, 1))["id"] == "B"
    assert cc.pick_station(sts, (1, 1))["id"] == "A"
    assert cc.pick_station(sts, None)["id"] == "A"
    assert cc.pick_station(sts, (9, 1), exclude={"B"})["id"] == "A"
    assert cc.pick_station([], (0, 0)) is None and cc.pick_station(None, (0, 0)) is None


# ── máy trạng thái ──────────────────────────────────────────
def test_normal_no_action():
    c = ctl()
    assert c.update(I(now=0, pct=80)) == [] and c.state == cc.NORMAL
    assert c.update(I(now=1, pct=None)) == []


def test_low_idle_goes_to_charge():
    c = ctl()
    assert c.update(I(now=0, pct=24)) == [cc.GO_CHARGE]
    assert c.state == cc.GOING and not c.emergency
    # order về sạc đang chạy: không gọi lại
    assert c.update(I(now=1, pct=24, has_order=True, order_is_charge=True)) == []


def test_low_with_mission_finish_waypoint():
    c = ctl()
    assert c.update(I(now=0, pct=20, has_order=True, at_boundary=False)) == [] and c.state == cc.PENDING
    assert c.update(I(now=1, pct=20, has_order=True, at_boundary=False)) == []
    assert c.update(I(now=2, pct=20, has_order=True, at_boundary=True)) == [cc.ABANDON, cc.GO_CHARGE]
    assert c.state == cc.GOING and c.has_saved


def test_low_boundary_immediate():
    c = ctl()
    assert c.update(I(now=0, pct=20, has_order=True, at_boundary=True)) == [cc.ABANDON, cc.GO_CHARGE]


def test_low_with_mission_finish_route():
    c = ctl(mission_policy="finish_route")
    assert c.update(I(now=0, pct=20, has_order=True, at_boundary=True)) == []     # ranh giới không đủ
    assert c.update(I(now=5, pct=19, has_order=True, at_boundary=True)) == []
    assert c.update(I(now=6, pct=18, has_order=False)) == [cc.GO_CHARGE]           # hết lộ trình
    assert not c.has_saved


def test_emergency_abandons_immediately_regardless_of_policy():
    for pol in cc.MISSION_POLICIES:
        c = ctl(mission_policy=pol)
        assert c.update(I(now=0, pct=11, has_order=True, at_boundary=False)) == [cc.ABANDON_EMERGENCY, cc.GO_CHARGE]
        assert c.emergency and c.has_saved


def test_pending_escalates_to_emergency():
    c = ctl(mission_policy="finish_route")
    c.update(I(now=0, pct=20, has_order=True))
    assert c.state == cc.PENDING
    assert c.update(I(now=9, pct=12, has_order=True)) == [cc.ABANDON_EMERGENCY, cc.GO_CHARGE]


def test_emergency_no_order_no_abandon():
    c = ctl()
    assert c.update(I(now=0, pct=5)) == [cc.GO_CHARGE] and c.emergency


def test_not_auto_blocks_and_reports():
    c = ctl()
    assert c.update(I(now=0, pct=10, can_act=False)) == [] and c.blocked == "not_auto" and c.state == cc.NORMAL
    assert c.update(I(now=1, pct=10, can_act=True)) == [cc.GO_CHARGE] and c.blocked == ""


def test_no_station_blocks():
    c = ctl()
    assert c.update(I(now=0, pct=10, stations_available=False)) == [] and c.blocked == "no_station"


def test_disabled():
    c = ctl(enabled=False)
    assert c.update(I(now=0, pct=1, has_order=True)) == [] and c.state == cc.NORMAL


def test_manual_go_charge_adopted():
    c = ctl()
    assert c.update(I(now=0, pct=80, has_order=True, order_is_charge=True)) == [] and c.state == cc.GOING


def test_charging_flow_resume():
    c = ctl(contact_source="sensor_mask")
    c.update(I(now=0, pct=20, has_order=True, at_boundary=True))
    assert c.state == cc.GOING
    assert c.update(I(now=10, pct=20, has_order=True, order_is_charge=True, in_charge_step=True, contact=False)) == []
    assert c.state == cc.CHARGING
    assert c.update(I(now=12, pct=21, has_order=True, order_is_charge=True, in_charge_step=True, contact=True)) == []
    assert c.update(I(now=100, pct=89, has_order=True, order_is_charge=True, in_charge_step=True, contact=True)) == []
    out = c.update(I(now=200, pct=90, has_order=True, order_is_charge=True, in_charge_step=True, contact=True))
    assert out == [cc.CHARGE_DONE, cc.RESUME_MISSION] and c.state == cc.NORMAL and not c.has_saved


def test_charging_flow_idle_policy_drops_saved():
    c = ctl(resume_policy="idle")
    c.update(I(now=0, pct=20, has_order=True, at_boundary=True))
    c.update(I(now=1, pct=20, has_order=True, order_is_charge=True, in_charge_step=True, current_a=3.0))
    out = c.update(I(now=9, pct=95, has_order=True, order_is_charge=True, in_charge_step=True, current_a=3.0))
    assert out == [cc.CHARGE_DONE, cc.DROP_MISSION]


def test_charge_done_without_saved_mission():
    c = ctl()
    c.update(I(now=0, pct=20))
    c.update(I(now=1, pct=20, order_is_charge=True, in_charge_step=True, current_a=3.0))
    assert c.update(I(now=9, pct=91, order_is_charge=True, in_charge_step=True, current_a=3.0)) == [cc.CHARGE_DONE]


def test_verify_timeout_redock_then_fault():
    c = ctl(verify_timeout_s=30, max_attempts=3)
    c.update(I(now=0, pct=20))                                        # attempts=1
    kw = dict(pct=20, order_is_charge=True, in_charge_step=True, current_a=0.0)
    c.update(I(now=1, **kw))
    assert c.state == cc.CHARGING
    assert c.update(I(now=20, **kw)) == []                            # chưa quá hạn
    assert c.update(I(now=32, **kw)) == [cc.REDOCK, cc.GO_CHARGE] and c.state == cc.GOING   # attempts=2
    c.update(I(now=33, **kw))
    assert c.update(I(now=65, **kw)) == [cc.REDOCK, cc.GO_CHARGE]                           # attempts=3
    c.update(I(now=66, **kw))
    assert c.update(I(now=100, **kw)) == [cc.CHARGE_FAULT] and c.state == cc.FAULT


def test_no_verification_without_any_signal_source():
    c = ctl(verify_timeout_s=30)
    c.update(I(now=0, pct=20))
    kw = dict(pct=20, order_is_charge=True, in_charge_step=True)       # không contact, không current
    c.update(I(now=1, **kw))
    assert c.update(I(now=500, **kw)) == [] and c.state == cc.CHARGING


def test_contact_loss_while_charging_redocks():
    c = ctl(contact_source="sensor_mask", lost_timeout_s=10)
    c.update(I(now=0, pct=20))
    kw = dict(order_is_charge=True, in_charge_step=True)
    c.update(I(now=1, pct=20, contact=True, **kw))
    assert c.update(I(now=5, pct=40, contact=True, **kw)) == []
    assert c.update(I(now=6, pct=41, contact=False, **kw)) == []
    assert c.update(I(now=12, pct=41, contact=False, **kw)) == []
    assert c.update(I(now=17, pct=41, contact=False, **kw)) == [cc.REDOCK, cc.GO_CHARGE]


def test_contact_or_current_either_counts():
    c = ctl(contact_source="sensor_mask")
    c.update(I(now=0, pct=20))
    kw = dict(order_is_charge=True, in_charge_step=True, pct=30)
    c.update(I(now=1, contact=False, current_a=2.0, **kw))             # contact chưa nối nhưng BMS thấy dòng
    assert c.update(I(now=200, contact=False, current_a=2.0, **kw)) == []


def test_user_cancel_suppresses_until_recovery():
    c = ctl()
    c.update(I(now=0, pct=20, has_order=True, at_boundary=True))
    assert c.user_cancel(1.0) == [cc.DROP_MISSION] and c.state == cc.SUPPRESSED
    assert c.update(I(now=2, pct=15)) == []                            # vẫn thấp nhưng bị huỷ: không tự về sạc
    assert c.update(I(now=3, pct=5)) == []
    c.update(I(now=4, pct=40))
    assert c.state == cc.NORMAL
    assert c.update(I(now=5, pct=20)) == [cc.GO_CHARGE]


def test_suppressed_ends_when_charging_really_happens():
    c = ctl()
    c.update(I(now=0, pct=20)); c.user_cancel(1.0)
    c.update(I(now=2, pct=20, current_a=3.0))
    assert c.state == cc.NORMAL


def test_going_retries_when_order_vanishes_then_faults():
    c = ctl(retry_s=10, max_attempts=2)
    assert c.update(I(now=0, pct=20)) == [cc.GO_CHARGE]
    assert c.update(I(now=5, pct=20)) == []                            # chưa tới giờ thử lại
    assert c.update(I(now=11, pct=20)) == [cc.GO_CHARGE]               # attempts=2
    assert c.update(I(now=30, pct=20)) == [cc.CHARGE_FAULT] and c.state == cc.FAULT


def test_manual_charging_by_hand_no_trigger():
    c = ctl()
    assert c.update(I(now=0, pct=10, current_a=4.0)) == [] and c.state == cc.NORMAL


def test_hysteresis_level_does_not_flap():
    c = ctl(hysteresis_pct=3)
    c.update(I(now=0, pct=24, can_act=False))
    assert c.level == "low"
    c.update(I(now=1, pct=26, can_act=False))
    assert c.level == "low"
    c.update(I(now=2, pct=28.5, can_act=False))
    assert c.level == "ok"


def test_blocks_new_work():
    c = ctl()
    assert not c.blocks_new_work()
    c.update(I(now=0, pct=20))
    assert c.blocks_new_work()
    assert not ctl(enabled=False).blocks_new_work()


def test_charging_lost_charge_order_without_full_goes_suppressed_and_drops():
    c = ctl()
    c.update(I(now=0, pct=20, has_order=True, at_boundary=True))
    c.update(I(now=1, pct=20, order_is_charge=True, in_charge_step=True, current_a=3))
    out = c.update(I(now=2, pct=22, has_order=True, order_is_charge=False, in_charge_step=False, current_a=3))
    assert out == [cc.DROP_MISSION] and c.state == cc.SUPPRESSED
