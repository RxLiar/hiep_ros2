"""4.26.1 — lỗi: chạy route -> sang Mapping (chạy SLAM) -> quay lại chạy route thì Nav2 không chạy được.
Nguyên nhân: SLAM phát /map + map->odom khi Nav2 vẫn chạy -> AMCL/costmap giữ map SLAM; lúc chạy lại route HMI thấy
"Nav2 đang chạy đúng map" nên không khởi động lại. Sửa: đánh dấu và khởi động lại Nav2; Mapping không chạy ekf /
laser_merger thứ hai khi Nav2 đang có; không cho tắt NAV khi Mapping đang dùng chung các node đó."""
import os
import tempfile

import pytest


class FakeLaunch:
    def __init__(self, name):
        self.name, self.running, self.current_extra_args, self.log = name, False, [], []

    def is_running(self):
        return self.running

    def start(self, extra_args=None):
        self.log.append(("start", list(extra_args or [])))
        self.running, self.current_extra_args = True, list(extra_args or [])
        return True, f"{self.name} started"

    def stop(self):
        self.log.append(("stop",))
        self.running = False
        return True, f"{self.name} stopped"


_W = {}


@pytest.fixture
def win():
    os.environ["HOME"] = _W.setdefault("home", tempfile.mkdtemp())
    os.environ.setdefault("QT_QPA_PLATFORM", "offscreen")
    from PyQt6.QtWidgets import QApplication
    _W.setdefault("app", QApplication.instance() or QApplication([]))
    from agv_hmi.ui.main_window import MainWindow
    if "w" not in _W:                                   # một cửa sổ cho cả tệp (joystick giữ danh sách instance)
        _W["w"] = MainWindow(role="engineer")
    w = _W["w"]
    w._nav_dirty = False
    w._ops425.mapping_active = False
    w._ops425.reset_session()
    w._nav_launcher = FakeLaunch("Navigation")
    w._mapping._launcher = FakeLaunch("Mapping")
    w._mapping.nav_running_fn = w._nav_launcher.is_running
    yaml = os.path.join(os.environ["HOME"], "m.yaml")
    open(yaml, "w").write("image: m.pgm\n")
    w._normalize_map_path = lambda p: p
    yield w, yaml


def test_route_then_mapping_then_route_restarts_nav2(win):
    w, yaml = win
    ok, _ = w._ensure_nav_running(yaml)                      # chạy route lần 1
    assert ok and w._nav_launcher.log == [("start", [f"map:={yaml}"])]
    ok, msg = w._ensure_nav_running(yaml)                    # như cũ: đang chạy đúng map -> giữ nguyên
    assert ok and len(w._nav_launcher.log) == 1
    w._mapping.start_mapping()                               # sang Mapping, bấm bắt đầu SLAM
    assert w._mapping._launcher.log[-1] == ("start", ["ekf:=false", "merger:=false"]), "không chạy ekf/merger trùng"
    assert w._nav_dirty and w._ops425.mapping_active
    w._stop_nav_launch()                                     # tắt NAV khi Mapping dùng chung -> từ chối
    assert w._nav_launcher.running
    w._mapping.stop_mapping()                                # rời Mapping
    assert not w._ops425.mapping_active
    ok, _ = w._ensure_nav_running(yaml)                      # chạy lại route
    assert ok and w._nav_launcher.log[-2:] == [("stop",), ("start", [f"map:={yaml}"])], w._nav_launcher.log
    assert not w._nav_dirty and w._ops425._asked is False and w._ops425._pose_t == 0.0
    n = len(w._nav_launcher.log)
    w._ensure_nav_running(yaml)
    assert len(w._nav_launcher.log) == n, "chỉ khởi động lại một lần"


def test_mapping_without_nav_runs_its_own_ekf_and_nav_untouched(win):
    w, yaml = win
    w._mapping.start_mapping()
    assert w._mapping._launcher.log[-1] == ("start", []) and not w._nav_dirty
    w._mapping.stop_mapping()
    w._ensure_nav_running(yaml)
    assert w._nav_launcher.log == [("start", [f"map:={yaml}"])]


def test_pose_not_remembered_while_mapping(win):
    w, _ = win
    import json
    w.health.set_loc_quality(json.dumps({"state": "ok"}))
    w._ops425.mapping_active = True
    w._ops425.on_pose(5.0, 5.0, 0.0)
    assert w._ops425.mem.load() is None
