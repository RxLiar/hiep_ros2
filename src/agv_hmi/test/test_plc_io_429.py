"""4.29.0 — trang PLC I/O: đèn đầu nối, dữ liệu cũ, nhật ký, câu báo từ chối, điều kiện thử đầu ra, dừng tất cả."""
import os, sys
os.environ.setdefault("QT_QPA_PLATFORM", "offscreen")
sys.path.insert(0, os.path.join(os.path.dirname(os.path.abspath(__file__)), ".."))
import types

import pytest
from agv_hmi.core import plc_view as PV

NC = 1 << 8 | 1 << 9 | 1 << 10 | 1 << 12


def state(**kw):
    d = {f: 0 for f in PV.FIELDS}
    d.update(online=True, raw_valid=True, firmware="0.7.0", port="/dev/x", x_mask=NC, conveyor_mode=[0] * 4, rtt_ms=4.0)
    d.update(kw)
    return d


def test_from_msg_covers_every_field_used():
    msg = os.path.join(os.path.dirname(os.path.abspath(__file__)), "..", "..", "agv_interfaces", "msg", "PlcState.msg")
    if not os.path.exists(msg):
        pytest.skip("không có agv_interfaces bên cạnh")
    names = {ln.split()[1] for ln in open(msg, encoding="utf-8") if ln.strip() and not ln.startswith("#")}
    assert set(PV.FIELDS) | {"conveyor_mode"} <= names
    m = types.SimpleNamespace(**{n: 0 for n in PV.FIELDS}, conveyor_mode=b"\x00\x01\x02\x03")
    assert PV.from_msg(m)["conveyor_mode"] == [0, 1, 2, 3]


def test_log_level_and_stale():
    v = PV.PlcView()
    assert v.level(0) == "off" and not v.stale(99)
    v.feed(state(), now=1.0, wall=0.0); n = len(v.log)
    assert v.level(1.1) == "ok" and v.level(2.6) == "bad" and v.stale(2.6)
    v.feed(state(), now=1.1); assert len(v.log) == n, "không đổi thì không ghi"
    v.feed(state(x_mask=NC & ~(1 << 10) | 1, estop=True, y_mask=1 << 15), now=1.2)
    new = [(t, l) for _, t, l in list(v.log)[n:]]
    assert len(new) == 2 and new[0][0].startswith("X0 0→1") and new[1] == (new[1][0], "error") and "X10 1→0" in new[1][0]
    assert v.level(1.2) == "warn"
    for i in range(500):
        v.feed(state(x_mask=NC | (i & 1)), now=1.3)
    assert len(v.log) == 200


def test_rejected_command_text():
    v = PV.PlcView()
    r = dict(command="CV", description="conveyor 2: mode=receive, speed=50%, dur=3.0s", ok=False, reason="SAFETY_ACTIVE", latency_ms=9.0)
    t = v.feed_result(r, now=1.0)
    assert "2" in t and "SAFETY" not in t
    assert v.feed_result(r, now=2.0) is None and v.feed_result(r, now=5.0)            # không lặp lại liên tục
    assert v.feed_result(dict(r, reason="REPLACED_BY_STOP")) is None
    assert v.feed_result(dict(r, command="AUX", reason="AUX_DISABLED")) is None        # PIO chỉ ghi nhật ký
    assert v.feed_result(dict(r, ok=True)) is None and v.log[-1][1].startswith("✓")


def test_every_firmware_reject_reason_is_known_or_internal():
    ino = os.path.join(os.path.dirname(os.path.abspath(__file__)), "..", "..", "hiep_robot2", "firmware", "mega2560_plc", "mega2560_plc.ino")
    if not os.path.exists(ino):
        pytest.skip("không có firmware bên cạnh")
    import re
    codes = set(re.findall(r'sendNack\([^;]*"([A-Z_]+)"\)', open(ino, encoding="utf-8").read()))
    internal = {c for c in codes if c.startswith("BAD_") or c in ("STALE_SEQUENCE", "LINE_TOO_LONG")}
    assert not [c for c in codes - internal if PV.reason_text(c) == c]


def test_output_test_conditions():
    v = PV.PlcView(); still = (0.0, 0.0, 0.1)
    assert v.test_blocker(True, False, "", still, now=1.0)                       # chưa có PLC
    v.feed(state(), now=1.0)
    ok = lambda *a, **k: v.test_blocker(*a, now=1.0, **k) is None
    assert ok(True, False, "MANUAL", still) and ok(True, False, "", still, belt=True)
    assert not ok(False, False, "", still) and not ok(True, True, "", still) and not ok(True, False, "AUTO", still)
    assert not ok(True, False, "", None) and not ok(True, False, "", (0, 0, 2.0)) and not ok(True, False, "", (0.1, 0, 0.1))
    v.feed(state(estop=True), now=1.0)
    assert ok(True, False, "", still) and not ok(True, False, "", still, belt=True)   # E-stop: đèn/còi vẫn thử được


@pytest.fixture(scope="module")
def qapp():
    from PyQt6.QtWidgets import QApplication
    return QApplication.instance() or QApplication([])


def test_window(qapp, monkeypatch, tmp_path):
    from PyQt6.QtWidgets import QMessageBox
    from agv_hmi.ui import i18n
    from agv_hmi.ui.main_window import MainWindow
    asked = []
    monkeypatch.setattr(QMessageBox, "question", lambda *a: asked.append(a[2]) or QMessageBox.StandardButton.Yes)
    monkeypatch.setattr(QMessageBox, "warning", lambda *a: asked.append(a[2]))
    w = MainWindow(role="engineer"); w.resize(1500, 900); w.show()
    sent, stops, lights = [], [], []
    w.plc_test_signal.connect(sent.append); w.plc_stop_all_signal.connect(lambda: stops.append(1)); w.light_mask_signal.connect(lights.append)
    tab = w._diag.plc_tab
    w._open_plc(); qapp.processEvents()
    assert w._diag._tabs.currentWidget() is tab
    tab._stop.click(); assert stops == [1], "DỪNG phải bấm được cả khi chưa có dữ liệu"
    assert not tab._in.isEnabled()
    w.on_plc_connection_update("online"); w.on_plc_state(state()); w.on_odom_twist_update(0.0, 0.0)
    tab.refresh(); assert tab._in.isEnabled()
    tab._cv.setCurrentIndex(1); tab._in.click()
    assert sent == [{"conveyor_id": 2, "mode": "receive", "speed": 20, "duration": 3.0}] and len(asked) == 1
    w.on_odom_twist_update(0.3, 0.0); tab._out.click()                  # nút còn sáng nhưng xe vừa chạy
    assert len(sent) == 1
    w.on_odom_twist_update(0.0, 0.0); lights.clear(); tab._lamp_btn.click(); assert lights == [1]
    tab._stop.click(); assert lights[-1] == max(0, w._last_tower_mask or 0)
    w._plc_watch(); assert w._titlebar._plc_level == "ok"
    w._diag.plc_view.t_state -= 5; w._plc_watch()                       # node cầu PLC chết
    assert w._titlebar._plc_level == "bad" and w.health.plc_online is False
    tab.refresh(); assert not tab._horn.isEnabled()
    w.on_plc_state(state(relay_fault=True, fault_mask=2))
    keys = str(w.alarms.__dict__); assert "plc.relay_fault" in keys and "plc.conveyor_fault.2" in keys
    old = i18n.get_lang()
    try:
        i18n.set_lang("ko", persist=False); w._retranslate_all()
        assert "비상정지" in tab._x[10].name.text()
    finally:
        i18n.set_lang(old, persist=False)
    w.close()
