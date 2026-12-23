"""4.27.1 — task băng tải dùng băng tải mà model không có: trình sửa báo rõ, không tự đổi thành BT1; route bị chặn có hướng dẫn."""
import os
os.environ.setdefault("QT_QPA_PLATFORM", "offscreen")
import pytest


@pytest.fixture(scope="module")
def app():
    from PyQt6.QtWidgets import QApplication
    return QApplication.instance() or QApplication([])


def test_editor_flags_missing_conveyors_and_refuses_silent_bt1(app):
    from agv_hmi.ui.task_editor import TaskEditor
    from agv_hmi.core import robot_model as RM
    ed = TaskEditor()
    n = len(RM.devices(ed._profile()))
    assert n < 4, "model mặc định ít hơn 4 băng tải"
    task = {"type": "conveyor", "conveyor_ids": [3, 4], "operation": "send", "side": "left"}
    ed.load_tasks([task])
    ed._task_list.setCurrentRow(0)
    assert not ed._conv_warn.isHidden() and "3, 4" in ed._conv_warn.text()
    assert not any(cb.isChecked() for cb in ed._conv_checks)
    ed._apply_form()
    assert ed.get_tasks()[0]["conveyor_ids"] == [3, 4], "không tự đổi route thành BT1"
    ed._conv_checks[0].setChecked(True)
    ed._apply_form()
    assert ed.get_tasks()[0]["conveyor_ids"] == [1] and ed._conv_warn.isHidden()


def test_route_check_message():
    from agv_hmi.core import route_checks as RC, robot_model as RM
    prof = {"name": "AGV-1800x700"}
    wps = [{"label": "15", "tasks": [{"type": "conveyor", "conveyor_ids": [3, 4], "side": "left"}]}]
    issues = RC.transfer_issues(wps, prof)
    if len(RM.devices(prof)) >= 4:
        pytest.skip("model mặc định có đủ 4 băng tải")
    assert issues and "[3, 4]" in issues[0]
