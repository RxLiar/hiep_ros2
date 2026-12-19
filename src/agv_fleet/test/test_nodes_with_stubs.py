"""Runs the REAL FleetServer and FleetAgent classes against an in-memory fake of rclpy (no ROS needed here).

It checks the glue between the nodes and map_share.py: topic names, callbacks, timers and the map-sync status
that travels Agent -> Server snapshot.  (The DDS transport itself and domain_bridge are NOT covered.)
"""
import enum
import importlib
import json
import random
import sys
import types
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))

import pytest


# ---------------------------------------------------------------- fake ROS
class Bus:
    def __init__(self):
        self.subs, self.retained, self.log = {}, {}, []

    def publish(self, topic, data, retain):
        self.log.append(topic)
        if retain:
            self.retained[topic] = data
        for callback in list(self.subs.get(topic, [])):
            callback(types.SimpleNamespace(data=data))

    def subscribe(self, topic, callback):
        self.subs.setdefault(topic, []).append(callback)
        if topic in self.retained:                 # transient_local: late joiners get the last sample
            callback(types.SimpleNamespace(data=self.retained[topic]))


def _install_fakes(monkeypatch, bus):
    class Durability(enum.Enum):
        VOLATILE = 1
        TRANSIENT_LOCAL = 2

    class Reliability(enum.Enum):
        BEST_EFFORT = 1
        RELIABLE = 2

    class History(enum.Enum):
        KEEP_LAST = 1

    class QoSProfile:
        def __init__(self, reliability=None, durability=Durability.VOLATILE, history=None, depth=10):
            self.durability, self.depth = durability, depth

    class Param:
        def __init__(self, value):
            self.value = value

    class Logger:
        def __init__(self, sink):
            self.sink = sink

        def info(self, text):
            self.sink.append(("info", text))

        def warn(self, text):
            self.sink.append(("warn", text))

    class Node:
        overrides: dict = {}

        def __init__(self, name):
            self.name, self._params, self.timers, self.logs = name, {}, [], []

        def declare_parameter(self, name, default):
            self._params[name] = Param(self.overrides.get(name, default))

        def get_parameter(self, name):
            return self._params[name]

        def get_logger(self):
            return Logger(self.logs)

        def create_publisher(self, typ, topic, qos):
            retain = isinstance(qos, QoSProfile) and qos.durability == Durability.TRANSIENT_LOCAL
            return types.SimpleNamespace(publish=lambda msg: bus.publish(topic, msg.data, retain))

        def create_subscription(self, typ, topic, callback, qos):
            bus.subscribe(topic, callback)

        def create_timer(self, period, callback):
            self.timers.append([period, 0.0, callback])

        def destroy_node(self):
            pass

    class Msg:
        def __init__(self):
            self.data = None

    mods = {
        "rclpy": types.SimpleNamespace(init=lambda *a, **k: None, spin=lambda n: None, shutdown=lambda: None),
        "rclpy.node": types.SimpleNamespace(Node=Node),
        "rclpy.qos": types.SimpleNamespace(DurabilityPolicy=Durability, HistoryPolicy=History,
                                           QoSProfile=QoSProfile, ReliabilityPolicy=Reliability),
        "std_msgs": types.ModuleType("std_msgs"),
        "std_msgs.msg": types.SimpleNamespace(String=Msg, Bool=Msg, Int32=Msg),
        "geometry_msgs": types.ModuleType("geometry_msgs"),
        "geometry_msgs.msg": types.SimpleNamespace(PoseWithCovarianceStamped=Msg),
        "nav_msgs": types.ModuleType("nav_msgs"),
        "nav_msgs.msg": types.SimpleNamespace(Odometry=Msg),
        "action_msgs": types.ModuleType("action_msgs"),
        "action_msgs.msg": types.SimpleNamespace(GoalStatusArray=Msg),
    }
    for name, module in mods.items():
        monkeypatch.setitem(sys.modules, name, module)
    for name in ("agv_fleet.fleet_server", "agv_fleet.fleet_agent"):
        monkeypatch.delitem(sys.modules, name, raising=False)
    return Node


def _run(nodes, seconds, step=0.05):
    t = 0.0
    while t < seconds:
        t += step
        for node in nodes:
            for timer in node.timers:
                timer[1] += step
                if timer[1] >= timer[0] - 1e-9:
                    timer[1] = 0.0
                    timer[2]()


def _shared_map(root: Path, map_id="AGV001_20261126_KHO-A"):
    from agv_fleet import map_share as ms
    folder = root / map_id
    folder.mkdir(parents=True)
    (folder / "map.pgm").write_bytes(b"P5\n9 9\n255\n" + random.Random(3).randbytes(150_000))
    (folder / "active.yaml").write_text("image: map.pgm\nresolution: 0.05\norigin: [0, 0, 0]\n")
    (folder / "manifest.json").write_text(json.dumps({"map_id": map_id, "checksum": "a" * 64}))
    return ms.finalize_share(folder, map_id=map_id, agv_code="AGV001", map_date="2026-11-26", description="Kho A",
                             source_name="phong_hop.yaml")


@pytest.fixture()
def env(monkeypatch, tmp_path):
    bus = Bus()
    Node = _install_fakes(monkeypatch, bus)
    server_mod = importlib.import_module("agv_fleet.fleet_server")
    agent_mod = importlib.import_module("agv_fleet.fleet_agent")
    snapshots = []
    bus.subscribe("/fleet/snapshot", lambda m: snapshots.append(json.loads(m.data)))
    yield types.SimpleNamespace(Node=Node, bus=bus, server_mod=server_mod, agent_mod=agent_mod,
                                snapshots=snapshots, tmp=tmp_path)
    for name in ("agv_fleet.fleet_server", "agv_fleet.fleet_agent"):
        sys.modules.pop(name, None)


def _make(env, mod_cls, **params):
    params.setdefault("map_library_dir", "none")          # never write into the real ~/maps from a test
    env.Node.overrides = params
    return mod_cls()


def test_robot_receives_shared_map_and_server_sees_it_synced(env):
    server_root, robot_root = env.tmp / "server", env.tmp / "robot"
    shared = _shared_map(server_root)
    server = _make(env, env.server_mod.FleetServer, map_root=str(server_root))
    agent = _make(env, env.agent_mod.FleetAgent, robot_id="AGV002", map_root=str(robot_root))

    _run([server, agent], 12)

    assert (robot_root / shared["map_id"] / "active.yaml").is_file()
    assert (robot_root / shared["map_id"] / "map.pgm").read_bytes() == (server_root / shared["map_id"] / "map.pgm").read_bytes()
    last = env.snapshots[-1]
    robot = next(r for r in last["robots"] if r["robot_id"] == "AGV002")
    assert robot["map_sync_state"] == "synced" and robot["map_sync_percent"] == 100
    assert robot["shared_maps"] == [shared["map_id"]] and robot["shared_latest"] == shared["map_id"]
    assert last["shared_latest"] == shared["map_id"] and last["shared_maps"][0]["description"] == "Kho A"
    assert "/fleet/map_request" in env.bus.log and "/fleet/map_chunk" in env.bus.log
    assert any(level == "warn" for level, _ in agent.logs) is False


def test_received_map_appears_in_the_map_library_with_the_fleet_id_as_name(env):
    server_root, robot_root, library = env.tmp / "server", env.tmp / "robot", env.tmp / "maps"
    shared = _shared_map(server_root)
    server = _make(env, env.server_mod.FleetServer, map_root=str(server_root))
    agent = _make(env, env.agent_mod.FleetAgent, robot_id="AGV002", map_root=str(robot_root),
                  map_library_dir=str(library))
    _run([server, agent], 12)
    yaml_file = library / (shared["map_id"] + ".yaml")
    assert yaml_file.is_file() and (library / (shared["map_id"] + ".pgm")).is_file()
    assert yaml_file.read_text().splitlines()[0] == f"image: {shared['map_id']}.pgm"
    manifest = json.loads((robot_root / shared["map_id"] / "manifest.json").read_text())
    assert manifest["library_yaml"] == str(yaml_file) and manifest["source_name"] == "phong_hop.yaml"


def test_map_shared_while_robot_is_running_is_pushed_automatically(env):
    server_root, robot_root = env.tmp / "server", env.tmp / "robot"
    server_root.mkdir()
    server = _make(env, env.server_mod.FleetServer, map_root=str(server_root), map_scan_sec=0.5)
    agent = _make(env, env.agent_mod.FleetAgent, robot_id="AGV002", map_root=str(robot_root))
    _run([server, agent], 3)
    robot = next(r for r in env.snapshots[-1]["robots"] if r["robot_id"] == "AGV002")
    assert robot["map_sync_state"] == "synced" and robot["shared_maps"] == []      # empty catalog -> nothing to do

    shared = _shared_map(server_root)                                              # operator presses "Share map"
    _run([server, agent], 12)
    robot = next(r for r in env.snapshots[-1]["robots"] if r["robot_id"] == "AGV002")
    assert robot["shared_maps"] == [shared["map_id"]] and robot["map_sync_state"] == "synced"


def test_robot_joining_later_still_gets_the_map(env):
    server_root = env.tmp / "server"
    shared = _shared_map(server_root)
    server = _make(env, env.server_mod.FleetServer, map_root=str(server_root))
    _run([server], 5)                                                              # server alone for a while
    late_root = env.tmp / "late"
    agent = _make(env, env.agent_mod.FleetAgent, robot_id="AGV003", map_root=str(late_root))
    _run([server, agent], 12)
    assert (late_root / shared["map_id"] / "active.yaml").is_file()


def test_map_sync_can_be_disabled(env):
    server_root = env.tmp / "server"
    _shared_map(server_root)
    server = _make(env, env.server_mod.FleetServer, map_root=str(server_root))
    agent = _make(env, env.agent_mod.FleetAgent, robot_id="AGV002", map_root=str(env.tmp / "r"), map_sync_enabled=False)
    _run([server, agent], 8)
    assert not (env.tmp / "r").exists()
    robot = next(r for r in env.snapshots[-1]["robots"] if r["robot_id"] == "AGV002")
    assert robot["map_sync_state"] == ""


def test_route_path_travels_hmi_to_agent_to_server_snapshot(env):
    """4.16: HMI gửi route_path trong /fleet/map_context -> Agent -> snapshot của Server (để Fleet vẽ lộ trình)."""
    server = _make(env, env.server_mod.FleetServer, map_root=str(env.tmp / "s"))
    agent = _make(env, env.agent_mod.FleetAgent, robot_id="AGV002", map_root=str(env.tmp / "r"),
                  persist_map_context=False)
    path = [[0, 0, "1", "Home", "home", "n1"], [4, 0, "2", "Ngã 3 A", "junction", "n2"],
            [4, 3.5, "3", "Kho B", "work", "n3"], [4, 0, "4", "Ngã 3 A", "junction", "n2"]]
    ctx = {"robot_id": "AGV002", "map_id": "AGV002_20261219_KHO-A", "map_version": 1, "route_id": "r1",
           "route_name": "CAB", "waypoint_current": 0, "waypoint_total": 4, "route_path": path}
    env.bus.publish("/fleet/map_context", json.dumps(ctx), True)
    _run([server, agent], 3)
    robot = next(r for r in env.snapshots[-1]["robots"] if r["robot_id"] == "AGV002")
    assert robot["route_path"][1] == [4.0, 0.0, "2", "Ngã 3 A", "junction", "n2"] and len(robot["route_path"]) == 4
    # tiến độ: HMI publish lại cùng route với waypoint_current mới -> giữ route_path (không gửi lại vẫn giữ)
    ctx2 = dict(ctx, waypoint_current=3); ctx2.pop("route_path")
    env.bus.publish("/fleet/map_context", json.dumps(ctx2), True)
    _run([server, agent], 2)
    robot = next(r for r in env.snapshots[-1]["robots"] if r["robot_id"] == "AGV002")
    assert robot["waypoint_current"] == 3 and len(robot["route_path"]) == 4
    # đổi sang route khác mà không có route_path -> xoá đường cũ
    env.bus.publish("/fleet/map_context", json.dumps(dict(ctx2, route_id="r2", route_name="X")), True)
    _run([server, agent], 2)
    robot = next(r for r in env.snapshots[-1]["robots"] if r["robot_id"] == "AGV002")
    assert robot["route_path"] == []


def test_route_path_is_sanitized():
    from agv_fleet.protocol import sanitize_route_path, RobotState, MAX_ROUTE_PATH_POINTS
    bad = [[1, 2], "x", [float("nan"), 0, "a"], [1e9, 0, "a"], [1, 2, "L" * 20, "N" * 40, "weird", "n" * 30],
           None, [1, "y", "a"]]
    out = sanitize_route_path(bad)
    assert out == [[1.0, 2.0, "L" * 6, "N" * 24, "", "n" * 12]]
    assert sanitize_route_path("nope") == [] and sanitize_route_path(None) == []
    many = [[i, 0, str(i)] for i in range(MAX_ROUTE_PATH_POINTS + 30)]
    assert len(sanitize_route_path(many)) == MAX_ROUTE_PATH_POINTS
    # state cũ (không có route_path) vẫn nạp được; khoá lạ bị bỏ
    st = RobotState.from_dict({"robot_id": "AGV002", "robot_name": "x", "bogus": 1})
    assert st.route_path == [] and "route_path" in st.to_dict()
