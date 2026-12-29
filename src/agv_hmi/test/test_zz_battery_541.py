"""5.4.1 — HMI tự mở node đọc pin, nhường khi có node khác, hiện pin khi không có battery_monitor."""
import os, sys
os.environ.setdefault("QT_QPA_PLATFORM", "offscreen")
HERE = os.path.dirname(os.path.abspath(__file__)); sys.path[:0] = [os.path.join(HERE, ".."), HERE]
from agv_hmi.core import battery_view as BV
from agv_hmi.core.battery_proc import BatteryProgram
from test_battery_430 import bat, bms, qapp  # noqa: F401


class P:
    def __init__(s, args, **k): s.args, s.env, s.rc = args, k["env"], None
    def poll(s): return s.rc
    def terminate(s): s.rc = 0
    def wait(s, t): return s.rc


def prog(tmp_path, cfg="/x.yaml", find=lambda n: 1):
    t, n, made = [0.0], [0], []
    b = BatteryProgram(lambda: t[0], lambda a, **k: made.append(P(a, **k)) or made[-1], find, lambda: cfg, str(tmp_path / "l" / "b.log"))
    b.enable(lambda: n[0]); return b, t, n, made


def test_starts_yields_and_restarts(tmp_path):
    b, t, n, made = prog(tmp_path)
    b.tick(); assert not made
    t[0] = 5; b.tick(); assert len(made) == 1 and made[0].env["AGV_BMS_CHILD"] == "1" and "/x.yaml" in made[0].args
    n[0] = 1; t[0] = 6; b.tick(); assert b.running()
    n[0] = 2; b.tick(); assert not b.running() and made[0].rc == 0, "bringup mở sau thì HMI nhường cổng"
    n[0] = 1; t[0] = 60; b.tick(); assert len(made) == 1
    n[0] = 0; t[0] = 62; b.tick(); assert len(made) == 1
    t[0] = 65; b.tick(); assert len(made) == 2
    made[1].rc = 1; b.tick(); assert b.problem == "crash" and not b.running()
    t[0] = 80; b.tick(); assert len(made) == 3; b.stop(); assert made[2].rc == 0
    t[0] = 200; b.tick(); assert len(made) == 3


def test_missing_package(tmp_path):
    b, t, n, made = prog(tmp_path, cfg=""); t[0] = 5; b.tick(); assert b.problem == "missing" and not made


def test_view_without_battery_monitor():
    v = BV.BatteryView(own=True)
    v.feed_bms(bms(online=False, detail="không có cổng /dev/agv_bms", soc_pct=-1), 1.0)
    assert not v.lost(1.0) and v.headline(1.0)[1] == "off" and "/dev/agv_bms" in v.hints(1.0)[0]
    v.feed_bms(bms(soc_pct=34, charging=True), 2.0); assert v.live(2.0)["pct"] == 34 and v.live(2.0)["charging"]
    v.feed_battery(bat(33), 2.0); assert v.live(2.0)["pct"] == 33
    v.feed_bms(bms(online=False, soc_pct=-1), 9.0); assert v.live(9.0) is None and v.lost(9.0)
    w = BV.BatteryView(); w.feed_bms(bms(online=False), 1.0); assert w.lost(1.0), "node của xe mà không thấy pin thì vẫn báo"


def test_window(qapp):  # noqa: F811
    from agv_hmi.ui.main_window import MainWindow
    w = MainWindow(role="operator"); w.show()
    w.on_bms_state(bms(soc_pct=34)); assert w._titlebar._bat.text() == "34%" and w.health.battery_pct == 34
    v = w._diag.battery_view; v.t_bms -= 60; w._battery_watch(); assert "—" in w._titlebar._bat.text()
    w.on_bms_state(bms(soc_pct=35)); assert w._titlebar._bat.text() == "35%"
    w.close()
