"""net_diag with a fake command runner: every network situation we want the dialog to explain."""
import sys
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))

from agv_hmi.core import fleet_config as FC
from agv_hmi.core import net_diag as nd

IP_OUT = ("1: lo    inet 127.0.0.1/8 scope host lo\n"
          "2: wlp2s0    inet 192.168.1.23/24 brd 192.168.1.255 scope global wlp2s0\n"
          "3: docker0    inet 172.17.0.1/16 brd 172.17.255.255 scope global docker0\n")


def make_runner(*, multicast_nodes, peer_nodes, ping=True, ufw="inactive", ros2=True, iface=IP_OUT):
    calls = []

    def run(cmd, env=None, timeout=15):
        calls.append((cmd, dict(env or {})))
        if cmd[:2] == ["ip", "-o"]:
            return 0, iface
        if cmd[0] == "ping":
            return (0, "ok") if ping else (1, "")
        if cmd[0] == "systemctl":
            return 0, ufw + "\n"
        if cmd[:3] == ["ros2", "node", "list"]:
            if not ros2:
                return 127, ""
            nodes = peer_nodes if env and env.get("ROS_STATIC_PEERS") else multicast_nodes
            return 0, "".join(n + "\n" for n in nodes) + "/_ros2cli_1234\n"
        raise AssertionError(cmd)

    run.calls = calls
    return run


def keys(findings):
    return [k for _, k, _ in findings]


def cfg(peers="192.168.1.10", domain=20):
    return FC.FleetConfig(fleet_domain=domain, fleet_peers=peers)


def test_dds_port_range():
    assert nd.dds_port_range(20) == (12400, 12649)
    assert nd.dds_port_range(0) == (7400, 7649)


def test_everything_fine_on_a_robot():
    run = make_runner(multicast_nodes=["/fleet_server"], peer_nodes=["/fleet_server"])
    f = nd.diagnose(cfg(), run, env={})
    assert "nd_mc_ok" in keys(f) and "nd_peer_subnet" in keys(f) and "nd_ping_ok" in keys(f)
    assert not [x for x in f if x[0] in ("bad", "warn")]


def test_multicast_blocked_but_unicast_works():
    run = make_runner(multicast_nodes=[], peer_nodes=["/fleet_server"])
    f = nd.diagnose(cfg(), run, env={})
    assert "nd_mc_blocked_peers_ok" in keys(f) and "nd_mc_ok" not in keys(f)
    probes = [c for c in run.calls if c[0][:3] == ["ros2", "node", "list"]]
    assert len(probes) == 2
    assert "ROS_STATIC_PEERS" not in probes[0][1] and probes[1][1]["ROS_STATIC_PEERS"] == "192.168.1.10"
    assert all(p[1]["ROS_DOMAIN_ID"] == "20" and "--no-daemon" in p[0] for p in probes)


def test_multicast_blocked_and_no_ip_configured():
    run = make_runner(multicast_nodes=[], peer_nodes=[])
    f = nd.diagnose(cfg(peers=""), run, env={})
    assert "nd_mc_fail_nopeers" in keys(f)
    assert len([c for c in run.calls if c[0][:3] == ["ros2", "node", "list"]]) == 1


def test_nothing_works_even_with_the_ip():
    run = make_runner(multicast_nodes=[], peer_nodes=[], ping=False)
    f = nd.diagnose(cfg(), run, env={})
    assert "nd_all_fail" in keys(f) and "nd_ping_fail" in keys(f)


def test_other_subnet_and_firewall_and_localhost_only():
    run = make_runner(multicast_nodes=[], peer_nodes=[], ufw="active")
    f = nd.diagnose(cfg(peers="10.0.0.5"), run, env={"ROS_LOCALHOST_ONLY": "1"})
    assert {"nd_peer_other_subnet", "nd_firewall", "nd_localhost_only"} <= set(keys(f))
    fw = next(x for x in f if x[1] == "nd_firewall")
    assert fw[2] == (12400, 12649)


def test_localhost_only_is_removed_from_the_probe_environment():
    run = make_runner(multicast_nodes=["/fleet_server"], peer_nodes=["/fleet_server"])
    nd.diagnose(cfg(), run, env={"ROS_LOCALHOST_ONLY": "1", "ROS_STATIC_PEERS": "9.9.9.9"})
    for cmd, env in run.calls:
        if cmd[:3] == ["ros2", "node", "list"]:
            assert "ROS_LOCALHOST_ONLY" not in env
            assert env.get("ROS_STATIC_PEERS", "192.168.1.10") == "192.168.1.10"


def test_on_the_server_computer():
    f = nd.diagnose(cfg(peers=""), make_runner(multicast_nodes=["/fleet_server"], peer_nodes=[]), env={}, server_here=True)
    assert "nd_no_robot_seen" in keys(f)
    f = nd.diagnose(cfg(peers=""), make_runner(multicast_nodes=["/fleet_server", "/agv002_fleet_bridge"], peer_nodes=[]),
                    env={}, server_here=True)
    ok = next(x for x in f if x[1] == "nd_robots_seen")
    assert ok[2] == (20, 1)
    f = nd.diagnose(cfg(peers=""), make_runner(multicast_nodes=[], peer_nodes=[]), env={}, server_here=True)
    assert "nd_server_not_seen_here" in keys(f)


def test_missing_tools_degrade_gracefully():
    f = nd.diagnose(cfg(), make_runner(multicast_nodes=[], peer_nodes=[], ros2=False), env={})
    assert keys(f)[-1] == "nd_no_ros2"
    f = nd.diagnose(cfg(), make_runner(multicast_nodes=[], peer_nodes=[], iface=""), env={})
    assert "nd_no_iface" in keys(f)


def test_bad_peers_are_reported_not_raised():
    f = nd.diagnose(cfg(peers="not an ip!"), make_runner(multicast_nodes=[], peer_nodes=[]), env={})
    assert "fc_err_peers" in keys(f)
