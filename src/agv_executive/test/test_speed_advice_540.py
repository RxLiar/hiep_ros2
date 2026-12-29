"""5.4 — SPEED_ADVICE từ ACS (nhường nhau ở giao lộ): chỉ làm xe chậm lại, tự hết hạn, không đè giới hạn thấp hơn đang có."""
import json, os, sys
HERE = os.path.dirname(os.path.abspath(__file__)); sys.path[:0] = [HERE, os.path.join(HERE, "..")]
import mock_exec_ros as M
M.install()
from agv_executive import executive_node as XN
import pytest


@pytest.fixture
def n(tmp_path, monkeypatch):
    class T:
        t = 100.0
        def monotonic(s): return s.t
        def time(s): return s.t
        def sleep(s, x): pass
    clk = T(); monkeypatch.setattr(XN, "time", clk); M.Node.overrides = {"sim_mode": False, "state_dir": str(tmp_path)}
    node = XN.ExecutiveNode(); node.clk = clk; node.cruise = 0.8; node.out = []; node.speed_pub.publish = lambda m: node.out.append((m.percentage, round(m.speed_limit, 2))); return node


def adv(n, src="ACS", **p):
    n._on_instant_action(M.String(data=json.dumps({"action_type": "SPEED_ADVICE", "requested_by": "acs:traffic", "params": p})), src)


def test_slows_then_restores(n):
    adv(n, v_mps=0.35, ttl_s=3, **{"for": "AMR_02"}); n._apply_cap(9.9); assert n.out[-1] == (False, 0.35)
    adv(n, v_mps=None); n._apply_cap(9.9); assert n.out[-1] == (True, 100.0)


def test_expires_when_acs_goes_silent(n):
    adv(n, v_mps=0.3, ttl_s=3); n._apply_cap(9.9); n.clk.t += 3.1; n._apply_cap(9.9); assert n.out[-1] == (True, 100.0) and n._acs_cap is None


def test_never_speeds_up(n):
    adv(n, v_mps=2.0); n._apply_cap(9.9); assert not n.out
    adv(n, v_mps=0.5); n._apply_cap(0.2); assert n.out[-1] == (False, 0.2), "sắp tới điểm dừng: giữ số thấp hơn"


def test_bad_or_foreign_messages_ignored(n):
    for v in ("x", float("nan"), {}): adv(n, v_mps=v)
    adv(n, src="LOCAL_HMI", v_mps=0.3); assert n._acs_cap is None
    adv(n, v_mps=0.0); assert n._acs_cap[0] == 0.05, "không dùng lời khuyên tốc độ để bắt xe đứng yên"
