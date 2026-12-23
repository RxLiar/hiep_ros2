"""4.33 — lỗi KEYA hiện bằng chữ; motor tự tắt có cảnh báo riêng; motor đang tắt bình thường không bị coi là lỗi."""
import json, os, sys, tempfile
sys.path.insert(0, os.path.join(os.path.dirname(os.path.abspath(__file__)), ".."))
os.environ.setdefault("QT_QPA_PLATFORM", "offscreen")
import pytest
from agv_hmi.ui import i18n_keya as F


def test_manual_example():
    # tài liệu: 08 11 = lỗi 1, 5, 12 (đang tắt, thấp áp, Hall)
    assert F.names(0x0811) == "thấp áp, lỗi Hall / encoder"
    assert F.text([0x0811, 0x0001]) == "trái: thấp áp, lỗi Hall / encoder [5+12]"
    assert "phase loss" in F.text([0, 0x0100], "en") and "우" in F.text([0, 0x0100], "ko")


def test_alarms(monkeypatch):
    pytest.importorskip("PyQt6")
    monkeypatch.setenv("HOME", tempfile.mkdtemp())
    from PyQt6.QtWidgets import QApplication
    app = QApplication.instance() or QApplication([])
    from agv_hmi.ui.main_window import MainWindow
    w = MainWindow(role="engineer")
    al = lambda: {a["key"]: a for a in w.alarms.active()}
    st = dict(online=True, armed=False, fault=[0, 0], trip="", gear_ratio=10.0)
    w.on_driver_status_update(json.dumps(st)); assert not {k for k in al() if k.startswith("driver")}
    w.on_driver_status_update(json.dumps(dict(st, fault=[64, 0], trip="KEYA fault")))
    assert {"driver.fault", "driver.trip"} <= set(al()) and "7" in str(al()["driver.fault"])
    w.on_driver_status_update(json.dumps(dict(st, gear_ratio=0.0))); assert "driver.gear" in al() and "driver.trip" not in al()
    w.close()
