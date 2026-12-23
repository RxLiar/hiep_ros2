"""4.30.0 — /agv/battery giữ nguyên trạng thái sạc / nhiệt độ / Ah; ước lượng SOC theo điện áp cho pin NCM 7 cell."""
import os, sys
import pytest
HERE = os.path.dirname(os.path.abspath(__file__)); sys.path[:0] = [os.path.join(HERE, ".."), HERE]
import mock_ros as R
R.install() if hasattr(R, "install") else None
from agv_diagnostics import battery_core as B, battery_monitor_node as BN


def test_monitor_keeps_charging_flag_and_temperature():
    n = BN.build_node_class()()
    m = R.BatteryState(voltage=27.9, current=20.0, percentage=0.6)
    m.power_supply_status, m.temperature, m.charge = 1, 31.0, 36.0
    n.subs["/battery_state"](m)
    out = n.pubs["/agv/battery"].sent[-1]
    assert (out.power_supply_status, out.temperature, out.charge) == (1, 31.0, 36.0) and abs(out.percentage - 0.6) < 1e-9


def test_ncm_voltage_estimate():
    b = B.BatteryMonitor(start=0.0, nominal_voltage_v=25.8, chemistry="ncm")
    assert b.cells == 7 and B.BatteryMonitor(start=0.0, nominal_voltage_v=25.6).cells == 8
    pct = []
    for v in (19.6, 23.8, 25.6, 26.6, 28.0, 29.3):
        b.update(1.0, voltage_v=v); pct.append(b.pct)
    assert pct == sorted(pct) and pct[0] == 0 and 20 < pct[2] < 50 and 70 < pct[4] < 95 and pct[-1] == 100
    with pytest.raises(ValueError):
        B.BatteryMonitor(start=0.0, chemistry="khac")


def test_robot_without_battery_comms_is_not_blocked():
    off = B.BatteryMonitor(start=0.0, expect_bms=False)
    assert not off.comm_lost(999.0) and B.BatteryMonitor(start=0.0).comm_lost(999.0)
    off.update(1000.0, percentage=0.5)
    assert off.comm_lost(1010.0), "đã từng có số liệu rồi mất thì vẫn phải báo"
