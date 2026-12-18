import os, sys, tempfile
sys.path.insert(0, os.path.join(os.path.dirname(os.path.abspath(__file__)), ".."))
from agv_fleet_domains import bridge_config as B

CFG = os.path.join(os.path.dirname(os.path.abspath(__file__)), "..", "config")


def test_generated_yaml_equals_the_shipped_files():
    for rid, dom, fn in (("AGV001", 21, "agv001_fleet_bridge.yaml"), ("AGV002", 22, "agv002_fleet_bridge.yaml")):
        assert B.bridge_yaml_text(rid, dom, 20) == open(os.path.join(CFG, fn)).read()


def test_write_bridge_config_for_a_new_robot():
    d = tempfile.mkdtemp()
    p = B.write_bridge_config("agv007", 27, 20, d)
    text = open(p).read()
    assert p.endswith("agv007_fleet_bridge.yaml") and "from_domain: 27" in text and "to_domain: 20" in text
    assert "/cmd_vel" not in text.replace("/cmd_vel,", "").split("topics:")[1], "navigation topics must never be bridged"


def test_validation():
    assert B.validate("agv003", "23", "20") == ("AGV003", 23, 20)
    for bad in (("A1", 21, 20), ("1AGV", 21, 20), ("AGV001", 20, 20), ("AGV001", 300, 20), ("AGV 01", 21, 20)):
        try:
            B.validate(*bad)
        except ValueError:
            continue
        raise AssertionError(bad)


def _topics(text):
    import yaml
    data = yaml.safe_load(text)
    return data, data["topics"]


def test_every_topic_has_the_right_direction():
    data, topics = _topics(B.bridge_yaml_text("AGV002", 22, 20))
    assert (data["from_domain"], data["to_domain"]) == (22, 20)          # file level = robot -> server
    uplink = {"/fleet/robot_state", "/fleet/events", "/fleet/map_request"}
    downlink = {"/fleet/snapshot", "/fleet/map_context", "/fleet/command", "/fleet/map_catalog", "/fleet/map_chunk"}
    assert set(topics) == uplink | downlink
    for name in uplink:                                                   # inherit the file-level pair
        assert "from_domain" not in topics[name] and "to_domain" not in topics[name]
    for name in downlink:                                                 # explicit: server domain -> robot domain
        assert (topics[name]["from_domain"], topics[name]["to_domain"]) == (20, 22), name


def test_no_reversed_flag_is_used_any_more():
    for rid, dom in (("AGV001", 21), ("AGV002", 22), ("AGV017", 37)):
        assert "reversed" not in B.bridge_yaml_text(rid, dom, 20)


def test_map_sharing_qos():
    _, topics = _topics(B.bridge_yaml_text("AGV001", 21, 20))
    assert topics["/fleet/map_catalog"]["qos"]["durability"] == "transient_local"   # late joiners get the catalog
    assert topics["/fleet/map_catalog"]["qos"]["depth"] == 1
    for name in ("/fleet/map_chunk", "/fleet/map_request"):
        assert topics[name]["qos"]["reliability"] == "reliable"
        assert topics[name]["qos"]["durability"] == "volatile"
    assert topics["/fleet/map_chunk"]["qos"]["depth"] >= 50


def test_directions_follow_a_non_default_fleet_domain():
    data, topics = _topics(B.bridge_yaml_text("AGV003", 23, 40))
    assert (data["from_domain"], data["to_domain"]) == (23, 40)
    assert (topics["/fleet/snapshot"]["from_domain"], topics["/fleet/snapshot"]["to_domain"]) == (40, 23)


def test_normalize_peers():
    assert B.normalize_peers("") == "" and B.normalize_peers(None) == ""
    assert B.normalize_peers(" 192.168.1.10 ,192.168.1.11;server-1.local 192.168.1.10") == "192.168.1.10;192.168.1.11;server-1.local"
    for bad in ("300.1.1.1", "bad host!", "1.2.3", "192.168.1", "a_b"):
        try:
            B.normalize_peers(bad)
        except ValueError:
            continue
        raise AssertionError(bad)


if __name__ == "__main__":
    for n, f in list(globals().items()):
        if n.startswith("test_"):
            f(); print("ok", n)
