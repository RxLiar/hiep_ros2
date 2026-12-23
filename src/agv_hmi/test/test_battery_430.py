"""4.30.0 — HMI hiện mức pin thật (/agv/battery), trạng thái sạc, lỗi BMU, mất dữ liệu; bảng pin 3 ngôn ngữ."""
import os, sys, types
os.environ.setdefault("QT_QPA_PLATFORM", "offscreen")
HERE = os.path.dirname(os.path.abspath(__file__)); sys.path.insert(0, os.path.join(HERE, ".."))
import pytest
from agv_hmi.core import battery_view as BV


def bat(pct=83, cur=-15.3, charging=False): return {"pct": pct, "voltage_v": 26.12, "current_a": cur, "charging": charging}


def bms(**kw):
    d = dict(online=True, transport="can", detail="", age_s=0.2, rx_count=120, tx_count=60, error_count=0, voltage_v=26.12, current_a=-15.3,
             temperature_c=27.4, soc_pct=83, soh_pct=99, remaining_ah=49.8, remaining_wh=1285.0, time_to_full_min=-1, time_to_empty_min=212,
             cycles=37, charging=False, status_bits=0, part_number="LH2560X2CM", cells=7, fw_version=12)
    d.update(kw); return d


@pytest.fixture(scope="module")
def qapp():
    from PyQt6.QtWidgets import QApplication
    return QApplication.instance() or QApplication([])


def test_messages_to_dict():
    p = os.path.join(HERE, "..", "..", "agv_interfaces", "msg", "BmsState.msg")
    if os.path.exists(p):
        names = {ln.split()[1] for ln in open(p, encoding="utf-8") if ln.strip() and not ln.startswith("#")}
        assert set(BV.BMS_FIELDS) <= names
    m = types.SimpleNamespace(percentage=0.834, voltage=26.1, current=float("nan"), power_supply_status=1)
    assert BV.battery_from_msg(m) == {"pct": 83, "voltage_v": 26.1, "current_a": None, "charging": True}
    m.percentage = float("nan"); assert BV.battery_from_msg(m)["pct"] is None


def test_view_states_and_hints():
    v = BV.BatteryView()
    assert v.headline(0)[1] == "off" and not v.lost(0)
    v.feed_battery(bat(), 1.0); v.feed_bms(bms(), 1.0)
    assert v.headline(1.0)[1] == "ok" and "3" in v.headline(1.0)[0] and not v.hints(1.0)
    assert v.headline(8.0)[1] == "bad" and v.lost(8.0) and v.hints(8.0)
    v.feed_battery(bat(78, 1.2, True), 9.0); v.feed_bms(bms(charging=True, current_a=1.2, soc_pct=78), 9.0)
    assert "29 V" in v.hints(9.0)[0], "sạc bằng điện áp thấp thì pin dừng ở khoảng 80%"
    v.feed_bms(bms(online=False, detail="can0 đang tắt", soc_pct=-1), 9.5)
    assert "can0" in v.hints(9.5)[0] and v.bms_live(9.5) is None
    assert [k for k, _, _ in BV.status_items(0b1010000)] == ["over_temperature", "bmu_error"]


def test_window(qapp):
    from agv_hmi.ui import i18n
    from agv_hmi.ui.main_window import MainWindow
    w = MainWindow(role="operator"); w.show(); tb = w._titlebar
    w._battery_watch(); assert "—" in tb._bat_lbl.text() and w.health.battery_pct is None
    assert "battery.lost" not in str([a for a in w.alarms.active()] if hasattr(w.alarms, "active") else ""), "xe chưa có pin COM thì không báo động"
    w.on_battery_state(bat()); w.on_bms_state(bms())
    assert tb._bat_lbl.text() == "83%" and w.health.battery_pct == 83
    w.on_battery_state(bat(70, 20.0, True)); assert tb._bat_icon.text() == "⚡"
    tb.battery_clicked.emit(); qapp.processEvents()
    p = w._battery_dlg.panel; p.refresh()
    assert p._pct.text() == "70%" and p._cells["left"][1].text() == "49.8 Ah" and p._cells["power"][1].text() == "+522 W"
    seen = []
    w.alarms.raised.connect(lambda a: seen.append((a["level"], a["message"])))
    w.on_bms_state(bms(status_bits=1 << 4)); assert seen and seen[0][0] == "critical"
    assert p.refresh() is None and p._status.text().startswith("⚠")
    v = w._diag.battery_view; v.t_bat -= 60; v.t_bms -= 60; w._battery_watch(); p.refresh()
    assert "—" in tb._bat_lbl.text() and w.health.battery_pct is None and p._pct.text() == "—" and len(seen) == 2
    old = i18n.get_lang()
    try:
        i18n.set_lang("ko", persist=False); w._retranslate_all(); w._open_battery()
        assert p._cells["voltage"][0].text() == "전압"
    finally:
        i18n.set_lang(old, persist=False)
    w.close()
