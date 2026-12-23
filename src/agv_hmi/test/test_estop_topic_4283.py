"""4.28.3 — HMI nghe đúng topic E-stop theo model xe, báo ngay khi đổi trạng thái."""
import ast, os, sys, textwrap, time, types
HERE = os.path.dirname(os.path.abspath(__file__))
sys.path[:0] = [os.path.join(HERE, ".."), os.path.join(HERE, "..", "..", "agv_config")]
import pytest
from agv_hmi.core import hw_topics as H
SRC = os.path.join(HERE, "..", "agv_hmi", "ros", "ros_node.py")


def test_topic_from_robot_config():
    pytest.importorskip("agv_config.loader")
    assert H.estop_topic("TBD_AMR_01_RSA") == "/agv/estop_hw"
    assert H.estop_topic("BUSAN_AMR_01_RSA") == "/emergency_stop"      # model khác khai báo topic khác


def test_fallback_when_no_config(monkeypatch):
    monkeypatch.setattr(H, "config_robot_id", lambda: None)
    assert H.estop_topic() == "/agv/estop_hw"
    assert H.estop_topic("KHONG_CO") == "/agv/estop_hw"


def test_same_topic_as_plc_bridge_and_safety():
    yaml = pytest.importorskip("yaml")
    d = os.path.join(HERE, "..", "..", "hiep_robot2", "config")
    if not os.path.isdir(d):
        pytest.skip("không có hiep_robot2 bên cạnh")
    load = lambda f: list(yaml.safe_load(open(os.path.join(d, f), encoding="utf-8")).values())[0]["ros__parameters"]
    assert load("mega2560_plc.yaml")["emergency_stop_topic"] == H.DEFAULT_ESTOP_TOPIC
    for f in ("safety_monitor.yaml", "keya_hardware.yaml", "forklift.yaml"):
        assert load(f)["estop_topic"] == H.DEFAULT_ESTOP_TOPIC


def test_node_subscribes_resolved_topic_and_edge_is_immediate():
    src = open(SRC, encoding="utf-8").read()
    assert '"/emergency_stop"' not in src and "estop_topic()," in src
    fn = next(n for n in ast.walk(ast.parse(src)) if isinstance(n, ast.FunctionDef) and n.name == "_estop_cb")
    fn.args.args[1].annotation = None
    ns = {"time": time}
    exec(textwrap.dedent(ast.unparse(fn)), ns)
    got = []
    me = types.SimpleNamespace(emergency_stop_signal=types.SimpleNamespace(emit=got.append))
    for v in (False, False, True, True, True, False):
        ns["_estop_cb"](me, types.SimpleNamespace(data=v))
    assert got == [False, True, False]
    me._estop_last = (True, time.monotonic() - 2)
    ns["_estop_cb"](me, types.SimpleNamespace(data=True))
    assert got[-1] is True and len(got) == 4                            # nhắc lại định kỳ
