"""Bản đồ, thế giới Gazebo và xe giả dùng chung một nguồn; lối vào/ra trạm phải đủ dài cho xe 1,8 m."""
import math, os, sys
import numpy as np
HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, os.path.join(HERE, ".."))
from agv_sim import world as W


def test_raycast_distance():
    S = np.array([[2.0, -1.0, 2.0, 1.0]])
    r = W.raycast(S, 0.0, 0.0, np.array([0.0, math.pi / 4, math.pi]), 10.0)
    assert abs(r[0] - 2.0) < 1e-9 and np.isinf(r[1]) and np.isinf(r[2])


def test_map_file_matches_world(tmp_path):
    W.write_map(str(tmp_path / "tram_bang_tai"))
    for ext in (".pgm", ".yaml"):
        assert (tmp_path / ("tram_bang_tai" + ext)).read_bytes() == open(os.path.join(HERE, "..", "maps", "tram_bang_tai" + ext), "rb").read()


def test_conveyor_is_on_the_right_at_docked_pose():
    for k, (cx, fy, d) in W.CONV.items():
        x, y = W.NODES[k]
        assert abs(abs(y - fy) - 0.8) < 1e-6 and abs(abs(x - cx) - 1.0) < 1e-6
        assert abs(W.NODES[k + "i"][0] - x) >= 2.0 and abs(W.NODES[k + "o"][0] - x) >= 2.0
