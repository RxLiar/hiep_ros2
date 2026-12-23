"""4.28.3 — E-stop phần cứng và bumper hiện trên HMI thật: banner, cảnh báo, kiểm tra trước khi chạy."""
import os, sys, tempfile
HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, os.path.join(HERE, ".."))
os.environ.setdefault("QT_QPA_PLATFORM", "offscreen")
import pytest
pytest.importorskip("PyQt6")


def test_estop_and_bumper_visible(monkeypatch):
    monkeypatch.setenv("HOME", tempfile.mkdtemp())
    from PyQt6.QtWidgets import QApplication
    app = QApplication.instance() or QApplication([])
    from agv_hmi.ui.main_window import MainWindow
    w = MainWindow(role="engineer"); w.show()
    keys = lambda: {a["key"] for a in w.alarms.active()}
    estop = lambda: next(c for c in w.health.checks() if c.key == "estop")
    w.on_plc_connection_update("online"); w.on_estop_update(False)
    assert estop().ok and not w._estop_banner.isVisible()
    w.on_estop_update(True); app.processEvents()
    assert w._estop_banner.isVisible() and "estop" in keys() and not estop().ok
    w.on_bumper_update("left", True); assert "bumper.left" in keys()
    if os.environ.get("SHOT"):
        w.resize(1400, 850); app.processEvents(); w.grab().save(os.environ["SHOT"])
    w.on_estop_update(False); w.on_bumper_update("left", False); app.processEvents()
    assert not w._estop_banner.isVisible() and not {"estop", "bumper.left"} & keys() and estop().ok
    w.close()
