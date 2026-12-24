"""5.2.0 — phanh tay cầm (R2) ở safety_monitor."""
import os, subprocess, sys
import pytest
HERE = os.path.dirname(os.path.abspath(__file__)); sys.path.insert(0, os.path.join(HERE, ".."))
from hiep_robot2.brake import BrakeRequest, brake_step


def test_ramp_only_down():
    assert brake_step(1, -.5, .1, 1.2) == pytest.approx((0.88, -0.2)) and brake_step(.05, .1, .1, 1.2) == (0, 0) and brake_step(-.5, 0, .1, 1)[0] == -.4


def test_request_expiry_and_lease():
    b = BrakeRequest(); b.update(0, {"active": True, "ttl": .4}); assert b.is_on(.3) and not b.is_on(.5)
    b.update(1, {"active": False, "lease": .4}); assert not b.is_on(1.3) and b.is_on(1.5) and b.is_on(3.3) and not b.is_on(3.5)


def test_node():
    r = subprocess.run([sys.executable, os.path.join(HERE, "brake_node_check.py")], capture_output=True, text=True); assert r.returncode == 0, r.stdout + r.stderr
