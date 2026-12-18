"""Pure helpers (no ROS imports) to build the domain_bridge YAML of ANY robot.

Only the /fleet/* topics cross the domain boundary; navigation / TF / velocity topics stay in the robot domain.
The text produced for robot domain 21 -> fleet domain 20 is identical to config/agv001_fleet_bridge.yaml.

Direction of every topic is written explicitly (``from_domain`` / ``to_domain`` on the topic itself) instead of
relying on a ``reversed`` flag: robot -> server topics use the file-level pair, server -> robot topics swap it.
"""
from __future__ import annotations

import os
import re
import tempfile

ROBOT_ID_RE = re.compile(r"^[A-Z][A-Z0-9_-]{2,31}$")
MAX_DOMAIN = 232
_IPV4_RE = re.compile(r"^\d{1,3}(?:\.\d{1,3}){3}$")
_HOST_RE = re.compile(r"^[A-Za-z0-9](?:[A-Za-z0-9.-]{0,251}[A-Za-z0-9])?$")

_HEADER = """\
# Only Fleet topics cross the domain boundary.
# Navigation topics such as /cmd_vel, /amcl_pose, /odom, /scan,
# /map, /tf and /tf_static are intentionally NOT bridged.
"""

_TOPICS = """\

topics:
  # ---- robot -> Fleet Server -------------------------------------------------------------
  /fleet/robot_state:
    type: std_msgs/msg/String
    qos:
      reliability: best_effort
      durability: volatile
      history: keep_last
      depth: 50

  /fleet/events:
    type: std_msgs/msg/String
    qos:
      reliability: reliable
      durability: volatile
      history: keep_last
      depth: 20

  # Robot asks the server for a shared map it does not have yet.
  /fleet/map_request:
    type: std_msgs/msg/String
    qos:
      reliability: reliable
      durability: volatile
      history: keep_last
      depth: 20

  # ---- Fleet Server -> robot (direction written explicitly: from {fd} to {rd}) -------------
  # Fleet Server -> local AGV HMI Fleet Monitor
  /fleet/snapshot:
    type: std_msgs/msg/String
    from_domain: {fd}
    to_domain: {rd}
    qos:
      reliability: reliable
      durability: transient_local
      history: keep_last
      depth: 1

  # Optional central Fleet command -> local Fleet Agent
  /fleet/map_context:
    type: std_msgs/msg/String
    from_domain: {fd}
    to_domain: {rd}
    qos:
      reliability: reliable
      durability: transient_local
      history: keep_last
      depth: 20

  # Reserved for future pause/resume/cancel commands.
  /fleet/command:
    type: std_msgs/msg/String
    from_domain: {fd}
    to_domain: {rd}
    qos:
      reliability: reliable
      durability: volatile
      history: keep_last
      depth: 10

  # Shared maps: catalog of maps every robot must have (the latest sample is kept for late joiners) ...
  /fleet/map_catalog:
    type: std_msgs/msg/String
    from_domain: {fd}
    to_domain: {rd}
    qos:
      reliability: reliable
      durability: transient_local
      history: keep_last
      depth: 1

  # ... and the map files themselves, split in chunks.
  /fleet/map_chunk:
    type: std_msgs/msg/String
    from_domain: {fd}
    to_domain: {rd}
    qos:
      reliability: reliable
      durability: volatile
      history: keep_last
      depth: 100
"""


def normalize_peers(text: str) -> str:
    """'192.168.1.10, 192.168.1.11' -> '192.168.1.10;192.168.1.11' (the ROS_STATIC_PEERS format).

    Accepts IPv4 addresses and host names separated by comma, semicolon or whitespace; '' stays ''.
    """
    peers: list[str] = []
    for item in re.split(r"[,;\s]+", str(text or "").strip()):
        if not item:
            continue
        if _IPV4_RE.fullmatch(item):
            if any(int(part) > 255 for part in item.split(".")):
                raise ValueError(f"invalid IP address: {item}")
        elif re.fullmatch(r"[\d.]+", item) or not _HOST_RE.fullmatch(item):
            # digits and dots only but not a full IPv4 address (e.g. "1.2.3") is a typo, not a host name
            raise ValueError(f"invalid host name or IP address: {item}")
        if item not in peers:
            peers.append(item)
    return ";".join(peers)


def validate(robot_id: str, robot_domain: int, fleet_domain: int) -> tuple[str, int, int]:
    rid = str(robot_id or "").strip().upper()
    if not ROBOT_ID_RE.fullmatch(rid):
        raise ValueError("robot_id must be 3-32 uppercase letters, digits, '_' or '-'")
    rd, fd = int(robot_domain), int(fleet_domain)
    for d in (rd, fd):
        if not 0 <= d <= MAX_DOMAIN:
            raise ValueError(f"ROS domain id must be 0..{MAX_DOMAIN}")
    if rd == fd:
        raise ValueError("robot_domain and fleet_domain must differ (a bridge needs two domains)")
    return rid, rd, fd


def bridge_yaml_text(robot_id: str, robot_domain: int, fleet_domain: int) -> str:
    rid, rd, fd = validate(robot_id, robot_domain, fleet_domain)
    return (_HEADER + f"name: {rid.lower()}_fleet_bridge\nfrom_domain: {rd}\nto_domain: {fd}\n"
            + _TOPICS.format(rd=rd, fd=fd))


def write_bridge_config(robot_id: str, robot_domain: int, fleet_domain: int, directory: str | None = None) -> str:
    """Write the YAML to a per-robot file and return its path (re-written every launch)."""
    rid, _, _ = validate(robot_id, robot_domain, fleet_domain)
    directory = directory or os.path.join(os.path.expanduser("~"), ".agv_hmi", "fleet")
    os.makedirs(directory, exist_ok=True)
    path = os.path.join(directory, f"{rid.lower()}_fleet_bridge.yaml")
    fd, tmp = tempfile.mkstemp(prefix=".bridge.", suffix=".tmp", dir=directory)
    try:
        with os.fdopen(fd, "w", encoding="utf-8") as fh:
            fh.write(bridge_yaml_text(robot_id, robot_domain, fleet_domain))
        os.replace(tmp, path)
    finally:
        if os.path.exists(tmp):
            os.unlink(tmp)
    return path
