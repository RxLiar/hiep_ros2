"""4.27.2 — bộ chạy cục bộ của HMI (khi không có executive): đi qua điểm giao, đổi goal theo tầm nhìn RPP,
bỏ kết quả "bị thay" của goal cũ."""
import os
os.environ.setdefault("QT_QPA_PLATFORM", "offscreen")
import pytest

_W = {}


class FakeNav:
    def __init__(self):
        self.sent = []

    def send_goal(self, x, y, yaw=0.0, on_result=None, on_feedback=None):
        self.sent.append(dict(x=x, y=y, yaw=yaw, on_result=on_result, on_feedback=on_feedback))

    def cancel_goal(self):
        return True


@pytest.fixture(scope="module")
def win():
    from PyQt6.QtWidgets import QApplication
    _W["app"] = QApplication.instance() or QApplication([])
    from agv_hmi.ui.main_window import MainWindow
    w = MainWindow(role="engineer")
    _W["w"] = w
    return w


def _start(w, wps):
    w.nav_client = FakeNav()
    w._mission_wps = wps
    w._mission_idx = 0
    w._mission_source = "routes"
    w._mission_running = True
    w._manual_mode = False
    w._mission_token = (w._mission_token or 0) + 1
    w._mission_active = lambda token=None: True
    w._run_next(token=w._mission_token)


def test_fallback_runner_never_cuts_junctions_4281(win):
    """4.28.1: bộ chạy dự phòng (không theo làn) KHÔNG cua sớm nữa, kể cả khi bật tuỳ chọn — luôn tới tâm giao lộ."""
    from PyQt6.QtWidgets import QApplication
    from agv_hmi.core import prefs
    prefs.set("route_junction_pass", True)
    try:
        wps = [{"label": "3", "x": 0.0, "y": 0.0, "type": "junction", "tasks": []},
               {"label": "4", "x": 0.0, "y": -10.0, "type": "work", "tasks": [{"type": "wait", "duration": 1}]}]
        _start(win, wps)
        win.on_odom_twist_update(1.0, 0.0)
        win.nav_client.sent[0]["on_feedback"](0.3)
        QApplication.processEvents()
        assert len(win.nav_client.sent) == 1 and win._mission_idx == 0
    finally:
        prefs.set("route_junction_pass", False)


def test_stop_point_and_manual_mode_still_stop(win):
    from PyQt6.QtWidgets import QApplication
    wps = [{"label": "1", "x": 0.0, "y": 0.0, "type": "work", "tasks": [{"type": "wait", "duration": 1}]},
           {"label": "2", "x": 5.0, "y": 0.0, "type": "junction", "tasks": []}]
    _start(win, wps)
    win.on_odom_twist_update(1.0, 0.0)
    win.nav_client.sent[0]["on_feedback"](0.3)
    QApplication.processEvents()
    assert len(win.nav_client.sent) == 1, "điểm có task: phải dừng hẳn"
    wps2 = [{"label": "3", "x": 0.0, "y": 0.0, "type": "junction", "tasks": []},
            {"label": "4", "x": 0.0, "y": -10.0, "type": "junction", "tasks": []}]
    _start(win, wps2)
    win._manual_mode = True
    win.nav_client.sent[0]["on_feedback"](0.3)
    QApplication.processEvents()
    assert len(win.nav_client.sent) == 1, "chế độ xác nhận tay: dừng ở mọi điểm"


def test_default_427_3_goes_to_junction_centre(win):
    """4.27.3: mặc định không cua sớm — đi tới tâm giao lộ (Nav2 báo xong) rồi mới gửi đoạn kế."""
    from PyQt6.QtWidgets import QApplication
    from agv_hmi.core import prefs
    prefs.set("route_junction_pass", False)
    wps = [{"label": "10", "x": 0.0, "y": 0.0, "type": "junction", "tasks": []},
           {"label": "9", "x": 0.0, "y": 11.0, "type": "work", "tasks": [{"type": "wait", "duration": 1}]}]
    _start(win, wps)
    win.on_odom_twist_update(1.0, 0.0)
    win.nav_client.sent[0]["on_feedback"](0.5)
    QApplication.processEvents()
    assert len(win.nav_client.sent) == 1, "không đổi goal sớm"
    import math
    assert abs(win.nav_client.sent[0]["yaw"] - math.pi / 2) < 1e-6, "tới giao lộ quay về hướng đoạn kế"
