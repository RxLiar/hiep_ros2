"""net_diag.py - "why can't this computer see the Fleet Server?" (no Qt, unit-testable).

Every finding is ``(level, i18n key, args)`` with level in ok / warn / bad / info, exactly like
``fleet_config.domain_hints``, so the dialog can translate it.

The decisive check is the last one: it runs ``ros2 node list`` *inside the Fleet domain* twice,

1. with multicast discovery only (what happens when the Fleet IP field is empty), and
2. with the configured server IP(s) as unicast peers (``ROS_STATIC_PEERS``),

so the result tells whether multicast is being blocked (Wi-Fi access point, switch, firewall) or whether the
computers simply cannot reach each other at all.

Command line:  python3 -m agv_hmi.core.net_diag --domain 20 --peers 192.168.1.10
"""
from __future__ import annotations

import ipaddress
import os
import re
import subprocess
from typing import Callable

from agv_hmi.core import fleet_config as FC

Finding = tuple[str, str, tuple]
Runner = Callable[..., "tuple[int, str]"]

DDS_PORT_BASE = 7400
DDS_PORT_GAIN = 250
SERVER_NODE = "/fleet_server"


def run_command(cmd: list[str], env: dict | None = None, timeout: float = 15.0) -> tuple[int, str]:
    """(returncode, stdout+stderr). 127 = program not found, 124 = timeout."""
    try:
        done = subprocess.run(cmd, env=env, capture_output=True, text=True, timeout=timeout, check=False)
        return done.returncode, (done.stdout or "") + (done.stderr or "")
    except FileNotFoundError:
        return 127, ""
    except subprocess.TimeoutExpired:
        return 124, ""
    except OSError as exc:
        return 126, str(exc)


def dds_port_range(domain: int) -> tuple[int, int]:
    """UDP ports Fast DDS uses for one domain (discovery + data, up to ~100 participants)."""
    low = DDS_PORT_BASE + DDS_PORT_GAIN * int(domain)
    return low, low + DDS_PORT_GAIN - 1


def local_ipv4(run: Runner) -> list[tuple[str, ipaddress.IPv4Interface]]:
    rc, out = run(["ip", "-o", "-4", "addr", "show"])
    found: list[tuple[str, ipaddress.IPv4Interface]] = []
    for line in out.splitlines():
        match = re.match(r"^\d+:\s+(\S+)\s+inet\s+(\S+)", line)
        if not match or match.group(1) == "lo":
            continue
        try:
            found.append((match.group(1), ipaddress.IPv4Interface(match.group(2))))
        except ValueError:
            continue
    return found


def _peer_ip(peer: str) -> ipaddress.IPv4Address | None:
    try:
        return ipaddress.IPv4Address(peer)
    except ValueError:
        return None


def ping_ok(run: Runner, host: str) -> bool | None:
    """True/False, or None when `ping` is not installed."""
    rc, _ = run(["ping", "-c", "1", "-W", "2", host], timeout=6)
    if rc == 127:
        return None
    return rc == 0


def firewall_is_active(run: Runner) -> bool | None:
    rc, out = run(["systemctl", "is-active", "ufw"], timeout=5)
    if rc == 127:
        return None
    return out.strip() == "active"


def probe_env(base: dict, domain: int, peers: str) -> dict:
    env = dict(base)
    env.update({
        "ROS_DOMAIN_ID": str(domain),
        "ROS_AUTOMATIC_DISCOVERY_RANGE": "SUBNET",
        "RMW_IMPLEMENTATION": "rmw_fastrtps_cpp",
    })
    env.pop("ROS_LOCALHOST_ONLY", None)
    env.pop("ROS_STATIC_PEERS", None)
    if peers:
        env["ROS_STATIC_PEERS"] = peers
    return env


def list_nodes(run: Runner, env: dict, spin_time: float) -> list[str] | None:
    """Nodes visible in the domain of ``env`` (None = the ros2 CLI is not usable)."""
    rc, out = run(["ros2", "node", "list", "--no-daemon", "--spin-time", f"{spin_time:g}"],
                  env=env, timeout=spin_time + 25)
    if rc in (127, 124):
        return None
    nodes = []
    for line in out.splitlines():
        line = line.strip()
        if line.startswith("/") and "_ros2cli" not in line:
            nodes.append(line)
    return sorted(set(nodes))


def diagnose(
    cfg: FC.FleetConfig,
    run: Runner = run_command,
    env: dict | None = None,
    server_here: bool = False,
    spin_time: float = 4.0,
) -> list[Finding]:
    """Run every check. ``server_here`` = the Fleet Server was started from this computer."""
    env = dict(os.environ if env is None else env)
    out: list[Finding] = []
    domain = cfg.fleet_domain
    try:
        peers = FC.normalize_peers(cfg.fleet_peers)
    except ValueError:
        peers = ""
        out.append(("bad", "fc_err_peers", ()))
    peer_list = [p for p in peers.split(";") if p]

    # 1) network interfaces and where the server IPs are
    ifaces = local_ipv4(run)
    if not ifaces:
        out.append(("bad", "nd_no_iface", ()))
    for name, iface in ifaces:
        out.append(("info", "nd_iface", (name, str(iface))))
    for peer in peer_list:
        ip = _peer_ip(peer)
        if ip is not None and ifaces:
            match = next((n for n, i in ifaces if ip in i.network), None)
            if match:
                out.append(("ok", "nd_peer_subnet", (peer, match)))
            else:
                out.append(("warn", "nd_peer_other_subnet", (peer,)))
        reachable = ping_ok(run, peer)
        if reachable is True:
            out.append(("ok", "nd_ping_ok", (peer,)))
        elif reachable is False:
            out.append(("warn", "nd_ping_fail", (peer,)))

    # 2) local settings that silently break discovery
    if str(env.get("ROS_LOCALHOST_ONLY", "")).strip() in ("1", "true", "True"):
        out.append(("warn", "nd_localhost_only", ()))
    low, high = dds_port_range(domain)
    if firewall_is_active(run):
        out.append(("warn", "nd_firewall", (low, high)))

    # 3) the decisive test: can this computer discover the Fleet domain?
    multicast = list_nodes(run, probe_env(env, domain, ""), spin_time)
    if multicast is None:
        out.append(("bad", "nd_no_ros2", ()))
        return out
    with_peers = list_nodes(run, probe_env(env, domain, peers), spin_time) if peers else None
    seen_mc = SERVER_NODE in multicast
    seen_peers = with_peers is not None and SERVER_NODE in with_peers
    shown = with_peers if (with_peers and not multicast) else multicast
    out.append(("info", "nd_nodes", (domain, ", ".join(shown) or "-")))

    others = [n for n in set(multicast) | set(with_peers or []) if n != SERVER_NODE]
    if server_here:
        if SERVER_NODE not in set(multicast) | set(with_peers or []):
            out.append(("warn", "nd_server_not_seen_here", (domain,)))
        elif others:
            out.append(("ok", "nd_robots_seen", (domain, len(others))))
        else:
            out.append(("warn", "nd_no_robot_seen", (domain,)))
    elif seen_mc:
        out.append(("ok", "nd_mc_ok", (domain,)))
    elif seen_peers:
        out.append(("warn", "nd_mc_blocked_peers_ok", (domain,)))
    elif peers:
        out.append(("bad", "nd_all_fail", (domain,)))
    else:
        out.append(("bad", "nd_mc_fail_nopeers", (domain,)))
    return out


def main(argv: list[str] | None = None) -> int:  # pragma: no cover - thin CLI
    import argparse

    parser = argparse.ArgumentParser(description="Check discovery of the Fleet domain")
    parser.add_argument("--domain", type=int, default=FC.DEFAULT_FLEET_DOMAIN)
    parser.add_argument("--peers", default="", help="Fleet Server IP(s), comma separated")
    parser.add_argument("--server-here", action="store_true", help="this computer runs the Fleet Server")
    args = parser.parse_args(argv)
    cfg = FC.FleetConfig(fleet_domain=args.domain, fleet_peers=args.peers)
    icons = {"ok": "[ OK ]", "warn": "[WARN]", "bad": "[FAIL]", "info": "[ .. ]"}
    for level, key, params in diagnose(cfg, server_here=args.server_here):
        print(icons.get(level, "[ .. ]"), key, *params)
    return 0


if __name__ == "__main__":  # pragma: no cover
    raise SystemExit(main())
