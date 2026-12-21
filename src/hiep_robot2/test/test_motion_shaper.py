"""4.27.0 — motion_shaper: tăng/giảm tốc êm theo hệ số, giữ giảm tốc max tới khi dừng, đồng bộ sau lớp an toàn."""
import os
import sys

import pytest

sys.path.insert(0, os.path.join(os.path.dirname(__file__), ".."))
from hiep_robot2.motion_shaper import MotionShaper, normalize, stop_profile, accel_at   # noqa: E402

DT = 1.0 / 30.0
P = {"name": "Hàng cao", "accel_mps2": 0.5, "decel_mps2": 0.5, "angular_accel_rps2": 1.0,
     "accel_coef": 0.5, "decel_coef": 1.0, "accel_ramp_s": 1.0, "decel_ramp_s": 1.0}


def run_until(s, lin, n, ang=0.0, precise=False):
    out = []
    for _ in range(n):
        out.append(s.step(lin, ang, DT, precise)[0])
    return out


def test_stop_profile_numbers():
    assert stop_profile(1.0, 0.5, 0.0, 1.0) == pytest.approx((2.0, 1.0), abs=0.01)
    assert stop_profile(1.0, 0.5, 1.0, 1.0) == pytest.approx((2.5, 1.48), abs=0.01)
    assert stop_profile(2.0, 0.5, 0.6, 1.0) == pytest.approx((4.18, 4.35), abs=0.01)


def test_decel_starts_soft_then_holds_max_until_zero():
    s = MotionShaper(P)
    s.reset(1.0)
    v = run_until(s, 0.0, 200)
    d = [(a - b) / DT for a, b in zip([1.0] + v, v)]
    assert d[0] < 0.05, "c=1: bước đầu gần như không hãm"
    assert d[15] == pytest.approx(0.5 * 15 / 30, rel=0.05)
    k = v.index(0.0)
    assert d[k - 1] == pytest.approx(0.5, rel=0.01), "giữ giảm tốc max tới sát lúc dừng (không làm mềm đoạn cuối)"
    assert (k + 1) * DT == pytest.approx(2.5, abs=0.05)
    dist = sum((a + b) / 2 * DT for a, b in zip([1.0] + v[:k], v[:k + 1]))
    assert dist == pytest.approx(1.48, abs=0.03)


def test_accel_uses_its_own_coef():
    s = MotionShaper(P)
    v = run_until(s, 1.0, 120)
    assert v[0] == pytest.approx(0.25 * DT, rel=0.05), "accel_coef 0.5: bắt đầu ở nửa a_max"
    assert v[-1] == 1.0 and s.phase is None


def test_coef_zero_is_constant_ramp_and_precise_ignores_coef():
    s = MotionShaper(dict(P, decel_coef=0.0))
    s.reset(1.0)
    assert run_until(s, 0.0, 1)[0] == pytest.approx(1.0 - 0.5 * DT)
    s2 = MotionShaper(P)
    s2.reset(0.1)
    assert run_until(s2, 0.0, 1, precise=True)[0] == pytest.approx(0.1 - 0.5 * DT)


def test_reverse_goes_through_zero():
    s = MotionShaper(dict(P, decel_coef=0.0, accel_coef=0.0))
    s.reset(0.3)
    v = run_until(s, -0.3, 60)
    assert min(v) == -0.3 and 0.0 in v
    i = v.index(0.0)
    assert all(x >= 0 for x in v[:i]) and all(x <= 0 for x in v[i:])


def test_sync_after_safety_cut_restarts_soft_accel():
    s = MotionShaper(P)
    s.reset(0.8)
    s.step(0.8, 0.0, DT)
    s.sync(0.0, 0.0)                                  # lớp an toàn cắt về 0
    assert s.v == 0.0 and s.phase is None
    v = run_until(s, 0.8, 1)
    assert v[0] < 0.01, "tăng tốc lại từ 0, êm — không nhảy lên 0.8"
    s.sync(0.5, 0.0)                                  # an toàn cho phép NHIỀU hơn -> không đổi gì
    assert s.v == v[0]


def test_angular_constant_and_disabled_profile_passes_through():
    s = MotionShaper(P)
    w = [s.step(0.0, 0.5, DT)[1] for _ in range(3)]
    assert w[0] == pytest.approx(1.0 * DT) and w[2] == pytest.approx(3 * DT)
    s0 = MotionShaper(None)
    assert not s0.active and s0.step(0.7, 0.4, DT) == (0.7, 0.4)


def test_normalize_clamps():
    n = normalize({"accel_mps2": 9, "decel_coef": -1, "decel_ramp_s": "x", "name": 5})
    assert n["accel_mps2"] == 3.0 and n["decel_coef"] == 0.0 and n["decel_ramp_s"] == 1.0 and n["name"] == "5"
    assert accel_at(0.5, 1.0, 1.0, 0.5) == pytest.approx(0.25)
