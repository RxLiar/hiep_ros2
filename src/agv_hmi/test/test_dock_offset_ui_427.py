"""4.27.0 — trình sửa tác vụ băng tải: ô bù sai số docking (cm / °) lưu vào task.dock và đi tới bước DOCK_CONVEYOR."""
import os
os.environ.setdefault("QT_QPA_PLATFORM", "offscreen")
import pytest


@pytest.fixture(scope="module")
def app():
    from PyQt6.QtWidgets import QApplication
    return QApplication.instance() or QApplication([])


def test_offsets_saved_in_cm_and_degrees(app):
    from agv_hmi.ui.task_editor import TaskEditor, _task_label
    ed = TaskEditor()
    task = {"type": "conveyor", "conveyor_ids": [1], "operation": "receive", "side": "left",
            "dock": {"enabled": True, "side": "left", "approach_dist_m": 1.0, "target_lateral_m": 0.8,
                     "offset_lat_m": 0.015}}
    ed.load_tasks([task])
    ed._task_list.setCurrentRow(0)
    assert ed._dock_off["offset_lat_m"].value() == pytest.approx(1.5)
    ed._dock_off["offset_long_m"].setValue(-2.0)
    ed._dock_off["offset_yaw_deg"].setValue(0.3)
    prof = ed._dock_profile()
    assert prof["offset_long_m"] == pytest.approx(-0.02) and prof["offset_lat_m"] == pytest.approx(0.015)
    assert prof["offset_yaw_deg"] == pytest.approx(0.3)
    ed._apply_form()
    dk = ed.get_tasks()[0]["dock"]
    assert dk["offset_long_m"] == pytest.approx(-0.02) and dk["target_lateral_m"] == 0.8
    assert "-2.0/+1.5 cm +0.3°" in _task_label(ed.get_tasks()[0])


def test_order_builder_passes_offsets_to_docking():
    from agv_hmi.core import order_builder as OB
    wps = [{"x": 1.0, "y": 2.0, "name": "BT1", "type": "work", "tasks": [
        {"type": "conveyor", "conveyor_ids": [1], "operation": "send", "side": "left",
         "dock": {"enabled": True, "side": "left", "approach": "reverse", "approach_dist_m": 1.0,
                  "offset_long_m": 0.01, "offset_yaw_deg": -0.2}}]}]
    order = OB.route_to_order(wps, order_id="T1")
    dock = [s for s in order["steps"] if s["action"] == "DOCK_CONVEYOR"]
    assert dock and dock[0]["params"]["profile"]["offset_long_m"] == 0.01
    assert dock[0]["params"]["profile"]["offset_yaw_deg"] == -0.2
