"""5.1.2 — thoát kẹt khi lái tay: chậm, không tới gần vật; Nav2 không được hưởng."""
import os, sys, types, json, time
HERE = os.path.dirname(os.path.abspath(__file__)); sys.path.insert(0, os.path.join(HERE, "..")); sys.path.insert(0, HERE)
import numpy as np
from hiep_robot2.safety_logic import Profile, escape_gate, gate
P = Profile.from_dict({"name": "t", "length_m": 1.8, "width_m": 0.7, "stop": {"front": 0.25, "rear": 0.25, "left": 0.1, "right": 0.1}, "slow": {"front": 1.0, "rear": 0.6, "left": 0.4, "right": 0.4}})
x0, x1, y0, y1 = P.footprint_rect()
line = lambda xa, xb, y: np.array([[x, y] for x in np.linspace(xa, xb, 60)])
FRONT = np.array([[x1 + 0.12, y] for y in np.linspace(-.3, .3, 30)])
SIDE = line(x0 - 1, x1 + 1, y1 + 0.07)


def test_front_obstacle_back_only():
    assert escape_gate(0.5, 0, FRONT, P)[0] == 0 and escape_gate(-0.5, 0, FRONT, P)[0] == -min(0.15, P.slow_linear_mps)


def test_wall_beside_can_slide_out_straight_but_not_turn_into_it():
    flags = {"stop_side": True}
    assert gate(0.3, 0, flags, P) == (0, 0) and gate(-0.3, 0, flags, P) == (0, 0), "trước 5.1.2: kẹt hẳn"
    assert escape_gate(0.3, 0, SIDE, P)[0] > 0 and escape_gate(-0.3, 0, SIDE, P)[0] < 0
    assert escape_gate(0, 0.5, SIDE, P) == (0, 0) and escape_gate(0, -0.5, SIDE, P) == (0, 0)
    assert escape_gate(0.3, 0.5, SIDE, P)[1] == 0 and escape_gate(0.3, 0.5, SIDE, P)[0] > 0, "vừa đi vừa quay vào tường: chỉ còn đi thẳng"


def test_boxed_in_and_no_data_stay_stopped():
    rear = FRONT * [-1, 1] + [x0 + x1, 0]
    box = np.concatenate([FRONT, rear, SIDE]); assert escape_gate(0.3, 0, box, P) == (0, 0) and escape_gate(-0.3, 0, box, P) == (0, 0)
    assert escape_gate(0.3, 0.3, None, P) == (0, 0)


def test_never_gets_closer_when_simulated():
    rng = np.random.default_rng(1)
    for _ in range(300):
        pts = rng.uniform([-1.6, -1.0], [1.6, 1.0], (40, 2)); out = (pts[:, 0] < x0 - .04) | (pts[:, 0] > x1 + .04) | (pts[:, 1] < y0 - .04) | (pts[:, 1] > y1 + .04); pts = pts[out]
        v, w = escape_gate(rng.uniform(-1, 1), rng.uniform(-1, 1), pts, P); assert abs(v) <= .15 and abs(w) <= .3
        d = lambda q: np.hypot(np.maximum(np.maximum(x0 - q[:, 0], q[:, 0] - x1), 0), np.maximum(np.maximum(y0 - q[:, 1], q[:, 1] - y1), 0)); a = d(pts); q = pts.copy()
        for _ in range(50):
            th = w * .02; q = q - [v * .02, 0]; c, s = np.cos(th), np.sin(th); q = np.stack([c * q[:, 0] + s * q[:, 1], -s * q[:, 0] + c * q[:, 1]], 1)
            b = d(q); strip = (pts[:, 1] > y0 - .04) & (pts[:, 1] < y1 + .04) if abs(w) < 1e-6 else np.ones(len(pts), bool)
            assert not np.any(strip & (b < .19) & (b < a - .012)) and not np.any((b < .02) & (a > .03)), 'không bao giờ chạm'


def test_node_only_for_manual_joystick():
    import subprocess
    r = subprocess.run([sys.executable, os.path.join(HERE, "escape_node_check.py")], capture_output=True, text=True); assert r.returncode == 0, r.stdout + r.stderr
