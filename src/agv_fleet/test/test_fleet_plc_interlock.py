"""Tests for FleetAgent PLC & safety interlock reporting into RobotState & /fleet/events."""
import importlib
import json
import sys
import time
import types
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
sys.path.insert(0, str(Path(__file__).resolve().parent))
from test_nodes_with_stubs import Bus, _install_fakes, _run


def test_fleet_agent_reports_estop_bumper_cargo_and_plc_offline(monkeypatch, tmp_path):
    bus = Bus()
    Node = _install_fakes(monkeypatch, bus)
    agent_mod = importlib.import_module("agv_fleet.fleet_agent")
    states = []
    events = []
    bus.subscribe("/fleet/robot_state", lambda m: states.append(json.loads(m.data)))
    bus.subscribe("/fleet/events", lambda m: events.append(json.loads(m.data)))

    Node.overrides = {
        "robot_id": "AGV005",
        "map_sync_enabled": False,
        "map_library_dir": "none",
        "plc_timeout_sec": 1.0,
    }
    agent = agent_mod.FleetAgent()
    _run([agent], 0.3)
    assert states[-1]["error_level"] == "ok"
    assert states[-1]["emergency_stop"] is False
    assert states[-1]["cargo_count"] == 0

    # PLC online + cargo on belts 1 and 3
    bus.publish("/plc_connection_status", "online", False)
    bus.publish("/conveyor_cargo", json.dumps({"belt_id": 1, "has_cargo": True}), False)
    bus.publish("/conveyor_cargo", json.dumps({"belt_id": 3, "has_cargo": True}), False)
    _run([agent], 0.25)
    assert states[-1]["cargo_count"] == 2
    assert states[-1]["error_level"] == "ok"

    # Bumper triggered
    bus.publish("/bumper_states", json.dumps({"side": "right", "triggered": True}), False)
    _run([agent], 0.25)
    assert states[-1]["error_level"] == "error"
    assert "Bumper" in states[-1]["error_message"]
    assert any(e["event_type"] == "bumper_triggered" for e in events)

    # Clear bumper -> recovers to ok
    bus.publish("/bumper_states", json.dumps({"side": "right", "triggered": False}), False)
    _run([agent], 0.25)
    assert states[-1]["error_level"] == "ok"

    # Emergency stop active
    bus.publish("/emergency_stop", True, False)
    _run([agent], 0.25)
    assert states[-1]["emergency_stop"] is True
    assert states[-1]["error_level"] == "error"
    assert any(e["event_type"] == "estop_active" for e in events)
    bus.publish("/emergency_stop", False, False)

    # PLC goes offline
    bus.publish("/plc_connection_status", "offline", False)
    _run([agent], 0.25)
    assert states[-1]["error_level"] == "error"
    assert "PLC offline" in states[-1]["error_message"]
    assert any(e["event_type"] == "plc_offline" for e in events)

    # PLC recovers
    bus.publish("/plc_connection_status", "online", False)
    _run([agent], 0.25)
    assert states[-1]["error_level"] == "ok"
    assert any(e["event_type"] == "plc_online" for e in events)
