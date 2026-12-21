import math, os, sys
sys.path.insert(0, os.path.join(os.path.dirname(__file__), ".."))
from agv_docking.nav_metrics import compute_metrics


def test_metrics_count_stops_and_spins():
    s, t, x = [], 0.0, 0.0
    def add(v, w, dur):
        nonlocal t, x
        for _ in range(int(dur / 0.05)):
            s.append((t, x, 0.0, v, w)); x += v * 0.05; t += 0.05
    add(0, 0, 1); add(0.5, 0, 4); add(0, 0, 1); add(0, 0.6, 2.6); add(0.5, 0, 4); add(0, 0, 2)
    m = compute_metrics(s)
    assert m["ok"] and m["stops_midway"] == 1 and abs(m["spin_in_place_s"] - 2.6) < 0.1
    assert abs(m["total_rotation_deg"] - math.degrees(0.6 * 2.6)) < 5 and abs(m["distance_m"] - 4.0) < 0.05
