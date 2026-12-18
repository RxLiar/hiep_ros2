"""Executes the generic launch files against recording stand-ins for `launch`/`launch_ros` (no ROS needed)."""
import importlib.util
import sys
import types
from pathlib import Path

import pytest

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT))


class _Rec:
    def __init__(self, kind):
        self.kind = kind

    def __call__(self, *args, **kwargs):
        return types.SimpleNamespace(kind=self.kind, args=args, kwargs=kwargs)


class _LC:                                    # LaunchConfiguration: resolved from the dict set by the test
    values: dict = {}

    def __init__(self, name):
        self.name = name

    def perform(self, context):
        return str(self.values[self.name])


@pytest.fixture()
def load(monkeypatch, tmp_path):
    monkeypatch.setenv("HOME", str(tmp_path))
    actions = types.ModuleType("launch.actions")
    for kind in ("DeclareLaunchArgument", "ExecuteProcess", "OpaqueFunction", "SetEnvironmentVariable",
                 "UnsetEnvironmentVariable"):
        setattr(actions, kind, _Rec(kind))
    launch = types.ModuleType("launch")
    launch.LaunchDescription = lambda items: types.SimpleNamespace(items=items)
    subs = types.ModuleType("launch.substitutions"); subs.LaunchConfiguration = _LC
    ros = types.ModuleType("launch_ros"); ros_actions = types.ModuleType("launch_ros.actions")
    ros_actions.Node = _Rec("Node")
    for name, mod in (("launch", launch), ("launch.actions", actions), ("launch.substitutions", subs),
                      ("launch_ros", ros), ("launch_ros.actions", ros_actions)):
        monkeypatch.setitem(sys.modules, name, mod)

    def _load(filename, **values):
        _LC.values = values
        spec = importlib.util.spec_from_file_location(filename.replace(".", "_"), ROOT / "launch" / filename)
        module = importlib.util.module_from_spec(spec)
        spec.loader.exec_module(module)
        description = module.generate_launch_description()
        opaque = [i for i in description.items if i.kind == "OpaqueFunction"][0]
        return description, opaque.kwargs["function"](None)

    return _load


def _env(actions):
    return {a.args[0]: a.args[1] for a in actions if a.kind == "SetEnvironmentVariable"}, \
           [a.args[0] for a in actions if a.kind == "UnsetEnvironmentVariable"]


ROBOT = dict(robot_id="AGV002", robot_name="Busan 2", robot_domain=22, fleet_domain=20, source_namespace="",
             publish_hz=5.0, persist_map_context="true")


def test_robot_launch_with_server_ip(load):
    desc, actions = load("robot_fleet_side.launch.py", static_peers="192.168.1.10, 192.168.1.11", **ROBOT)
    env, unset = _env(actions)
    assert env["ROS_DOMAIN_ID"] == "22" and env["AGV_ROBOT_ID"] == "AGV002"
    assert env["ROS_STATIC_PEERS"] == "192.168.1.10;192.168.1.11"
    assert env["ROS_AUTOMATIC_DISCOVERY_RANGE"] == "SUBNET"                      # multicast stays enabled too
    assert "ROS_LOCALHOST_ONLY" in unset
    kinds = [a.kind for a in actions]
    assert kinds.index("UnsetEnvironmentVariable") < kinds.index("Node") < kinds.index("ExecuteProcess")
    declared = {i.args[0] for i in desc.items if i.kind == "DeclareLaunchArgument"}
    assert "static_peers" in declared
    bridge = [a for a in actions if a.kind == "ExecuteProcess"][0]
    assert bridge.kwargs["cmd"][-1].endswith("agv002_fleet_bridge.yaml")


def test_robot_launch_without_peers_does_not_touch_ros_static_peers(load):
    _, actions = load("robot_fleet_side.launch.py", static_peers="", **ROBOT)
    env, _ = _env(actions)
    assert "ROS_STATIC_PEERS" not in env


def test_robot_launch_rejects_garbage_peers(load):
    with pytest.raises(ValueError):
        load("robot_fleet_side.launch.py", static_peers="not an ip!", **ROBOT)


def test_server_launch(load):
    _, actions = load("fleet_server_domain20.launch.py", fleet_domain=20, snapshot_hz=5.0, warning_timeout_sec=1.5,
                      offline_timeout_sec=3.0, static_peers="192.168.1.21")
    env, unset = _env(actions)
    assert env["ROS_DOMAIN_ID"] == "20" and env["ROS_STATIC_PEERS"] == "192.168.1.21"
    assert "ROS_LOCALHOST_ONLY" in unset
    node = [a for a in actions if a.kind == "Node"][0]
    assert node.kwargs["executable"] == "fleet_server"
    params = node.kwargs["parameters"][0]
    assert params == {"snapshot_hz": 5.0, "warning_timeout_sec": 1.5, "offline_timeout_sec": 3.0}
