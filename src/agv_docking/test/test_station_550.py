"""5.5.0 — điểm nhận hàng: đo theo từng gương, chạy chương trình đường vào ra, dung sai, che gương, tôn bóng, vào lại."""
import math, os, random, sys
import pytest
HERE = os.path.dirname(os.path.abspath(__file__)); sys.path[:0] = [os.path.join(HERE, ".."), HERE]
from agv_docking import landmarks as LM, station_geom as G
from agv_docking.station_ctl import DONE, FAILED, StationController

LID = [(0.9, 0.35, math.pi / 4), (-0.9, -0.35, -3 * math.pi / 4)]


class Rig:
    """Xe vi sai có trễ động cơ, odom sai tỉ lệ, 2 lidar 270° ở hai góc xe, giá hàng phẳng có gương."""

    def __init__(self, st, truth, noise=0.008, inc=math.radians(0.33), seed=1, hide=(), junk=(), odo=(1.01, 1.015), face=True, bias=(0, 0, 0)):
        self.st, self.p, self.o, self.v, self.w = st, truth, (5.0, 3.0, 0.7), 0.0, 0.0
        self.rng, self.noise, self.inc, self.hide, self.junk, self.odo, self.face, self.bias = random.Random(seed), noise, inc, hide, junk, odo, face, bias
        self.minc = 9.0; self.back = 0.0

    def scan(self):
        out = []
        for l in LID:
            L = G.compose(self.p, l); n = int(math.radians(270) / self.inc)
            for i in range(n):
                a = -math.radians(135) + i * self.inc; b = L[2] + a; dy = math.sin(b)
                if dy < 1e-3: continue
                t = -L[1] / dy; x = L[0] + t * math.cos(b)
                if not (0.05 < t < 15 and abs(x) <= 1.3): continue
                it, hit = 40.0 + self.rng.gauss(0, 4), self.face
                for m in self.st["landmark"]["points"]:
                    if m["id"] not in self.hide and abs(x - m["x"]) <= 0.04: hit = True; it = 900.0 * max(0.0, abs(dy)) ** 2
                for j in self.junk:
                    if abs(x - j) <= 0.04: hit = True; it = 700.0
                if hit:
                    r = t + self.rng.gauss(0, self.noise); out.append(G.compose(l, (r * math.cos(a), r * math.sin(a), 0))[:2] + (it,))
        return out

    def move(self, v, w, dt):
        k = 1 - math.exp(-dt / 0.15); self.v += (v - self.v) * k; self.w += (w - self.w) * k
        f = lambda p, v, w: (p[0] + v * dt * math.cos(p[2] + w * dt / 2), p[1] + v * dt * math.sin(p[2] + w * dt / 2), G.wrap(p[2] + w * dt))  # noqa: E731
        if v < -1e-6: self.back += -v * dt
        self.p = f(self.p, self.v, self.w); self.o = f(self.o, self.v * self.odo[0], self.w * self.odo[1])
        if abs(self.p[0]) < 1.9: self.minc = min(self.minc, min(-c[1] for c in G.corners(self.p, .9, .35)))


def station(side="left", xs=(-1.0, -0.15, 1.0), **stop):
    st = G.default_station(side); st["landmark"]["points"] = [{"id": f"M{i + 1}", "x": x, "y": 0.0} for i, x in enumerate(xs)]; st["stop"].update(stop); return st


def run(st, off=(0.05, -0.04, math.radians(2)), mode="dock", limit=100, **k):
    s0 = G.entry_start(st) if mode == "dock" else G.stop_pose(st)
    r = Rig(st, G.compose(s0, off), **k); c = StationController(st, 0.9, 0.35); t = 0.0
    guess = tuple(a + b for a, b in zip(r.p, r.bias))
    (c.start_dock if mode == "dock" else c.start_undock)(t, r.o, guess)
    seen = []
    while t < limit and c.state not in (DONE, FAILED):
        pts = r.scan() if int(t * 20) % 2 == 0 else None
        o = c.step(t, r.o, pts, ready=True); r.move(o.v, o.w, 0.05); t += 0.05
        if not seen or seen[-1] != c.state: seen.append(c.state)
    for _ in range(10): r.move(0, 0, 0.05)
    return c, r, G.compose(G.inverse(G.stop_pose(st)), r.p), t, seen


@pytest.mark.parametrize("side", ["left", "right", "front", "rear"])
def test_docks_on_every_side(side):
    for seed in range(4):
        st = station(side, dist_m=0.65 if side in ("left", "right") else 1.3)
        c, r, e, t, seen = run(st, seed=seed, bias=(0.06, -0.05, 0.03)); print(side, seed, [round(v * 1000, 1) for v in e[:2]], round(math.degrees(e[2]), 2), round(t), seen, c.detail)
        assert c.state == DONE, c.detail
        assert math.hypot(e[0], e[1]) < 0.013 and abs(math.degrees(e[2])) < 0.7 and r.minc > 0.15
        if side != "rear": assert r.back < 0.10, "không được lùi trừ khi nhích vài mm"


def test_curved_and_shift_entry():
    st = station("left", dist_m=0.65)
    st["entry"] = [{"kind": "shift", "length": 1.8, "side": 0.6, "speed": 0.2}, {"kind": "straight", "dist": 0.4, "speed": 0.15}, {"kind": "track", "dist": 0.8, "speed": 0.08}]
    c, r, e, *_ = run(st); assert c.state == DONE and math.hypot(*e[:2]) < 0.013, (c.detail, e)
    st["entry"] = [{"kind": "arc", "radius": 1.2, "angle": 40, "speed": .2}, {"kind": "arc", "radius": 1.2, "angle": -40, "speed": .2}, {"kind": "wait", "seconds": 1},
                   {"kind": "track", "dist": 1.0, "speed": 0.1}]
    c, r, e, *_ = run(st, seed=3); assert c.state == DONE and math.hypot(*e[:2]) < 0.013, (c.detail, e)
    st = station("left"); st["entry"] = [{"kind": "straight", "dist": .5}, {"kind": "rotate", "angle": -90, "speed": .3}, {"kind": "track", "dist": .8}]
    c, *_ = run(st); assert c.error_code == "D06", "xe dài 1,8 m xoay sát giá là quẹt: phải từ chối"
    st = station("front", dist_m=1.3); st["entry"] = [{"kind": "straight", "dist": .5}, {"kind": "rotate", "angle": 90, "speed": .3}, {"kind": "track", "dist": .8, "speed": .08}]
    c, r, e, *_ = run(st, seed=5); assert c.state == DONE and math.hypot(*e[:2]) < 0.013, (c.detail, e)


def test_exit_path():
    st = station("left"); st["exit"] = [{"kind": "straight", "dist": .4}, {"kind": "shift", "length": 1.6, "side": -.5}]
    c, r, e, *_ = run(st, off=(0, 0, 0), mode="undock"); w = G.chain(st["exit"]); assert c.state == DONE and math.hypot(e[0] - w[0], e[1] - w[1]) < 0.05
    assert abs(r.minc - G.clearance(st, st["exit"], G.stop_pose(st), .9, .35)) < .05 and any(q[2] == "path_tight" for q in G.problems(st)), "rẽ ra ngay thì đuôi xe văng gần giá: phải cảnh báo"


def test_hidden_mirror_and_shiny_junk():
    c, r, e, *_ = run(station(), hide=("M2",)); print(c.detail, c.retries, e); assert c.state == DONE and math.hypot(*e[:2]) < .013
    c, r, e, *_ = run(station(), junk=(0.35, -0.6)); assert c.state == DONE and math.hypot(*e[:2]) < .013, "tôn bóng ở chỗ khác không được làm lệch"
    c, *_ = run(station(), hide=("M1", "M2", "M3")); assert c.state == FAILED and c.error_code == "D02"


def test_surface_landmark():
    st = station(xs=()); st["landmark"].update(type="surface", points=[], half_width_m=1.2)
    c, r, e, *_ = run(st, odo=(1.0, 1.0)); assert c.state == DONE and abs(e[1]) < .012 and abs(math.degrees(e[2])) < .7, (c.detail, e)


def test_retry_then_ok_and_no_reverse_when_zero():
    st = station(); st["entry"][-1]["dist"] = 0.3; st["entry"][0]["dist"] = 0.3; st["tol"].update(x_mm=8, y_mm=5)
    c, r, e, t, seen = run(st, off=(0, -0.15, 0), hide=(), bias=(0, 0.15, 0)); print(seen, c.detail, e); assert c.state == DONE and c.retries >= 1
    st["tol"]["retries"] = 0; c, r, *_ = run(st, off=(0, -0.15, 0), bias=(0, 0.15, 0)); assert (c.state == FAILED and c.error_code == "D03" and r.back < .02)


def test_refuses_bad_setup():
    for ch in (lambda s: s["landmark"].update(points=[]), lambda s: s["landmark"].update(type="qr"), lambda s: s["stop"].update(dist_m=.3), lambda s: s["entry"].pop()):
        st = station(); ch(st); c, r, *_ = run(st); assert c.state == FAILED and c.error_code == "D06", c.detail
    c, *_ = run(station(), off=(1.2, 0, 0)); assert c.error_code == "D06"


def test_obstacle_and_timeout():
    st = station(); c = StationController(st, .9, .35); o = (0, 0, 0); c.start_dock(0, o, G.entry_start(st)); assert c.step(.1, o, None, obstacle=True).v == 0
    assert c.step(5, o, None, obstacle=False).v > 0; c.step(6, o, None, obstacle=True); assert c.step(27, o, None, obstacle=True).state == FAILED and c.error_code == "D04"


def test_teach_from_noisy_scans():
    for side in G.SIDE_YAW:
        st = station(side, x_m=.08, dist_m=.7 if side in ("left", "right") else 1.35, yaw_deg=1.0); r = Rig(st, G.stop_pose(st), seed=7)
        t = LM.teach(LM.average([LM.clusters(r.scan()) for _ in range(15)]), side); print(side, t)
        assert t["ok"] and t["n"] >= 2; X = [q["x"] for q in t["points"]]
        assert abs(t["stop"]["dist_m"] - st["stop"]["dist_m"]) < .012 and abs(t["stop"]["yaw_deg"] - 1.0) < .8


def test_two_copies_identical():
    p = os.path.join(HERE, "..", "..", "agv_hmi", "agv_hmi", "core", "station_geom.py")
    if not os.path.exists(p): pytest.skip("không có agv_hmi cạnh đây")
    assert open(p, "rb").read() == open(G.__file__, "rb").read()


def test_fit_paths_gives_room_to_turn():
    for side in ("left", "right", "front"):
        st = station(side); a = G.fit_paths(st, .95, .40)
        assert G.turn_room(a, G.entry_start(a), .95, .40) >= G.TURN_GAP and G.turn_room(a, G.chain(a["exit"], G.stop_pose(a)), .95, .40) >= G.TURN_GAP
        assert not any(q[2] == "turn_room" for q in G.problems(a, .95, .40)) and st["entry"] == station(side)["entry"]
        assert G.fit_paths(a, .95, .40) == a
    assert any(q[2] == "turn_room" for q in G.problems(station("left"), .95, .40))


# ------------------------------------------------------------------------------------------------ 5.5.1
XS4 = (-1.122, -0.825, 0.921, 1.122)


def test_measurement_is_within_5mm_even_with_one_hidden():
    """Trước 5.5.1 số đo dọc giá lệch thật tới 12 mm vì mỗi tấm chỉ có 2-3 tia."""
    for h in ((), ("M1",), ("M3",), ("M4",)):
        for seed in range(6):
            c, r, e, *_ = run(station(xs=XS4, x_m=.05, dist_m=.7), seed=seed, hide=h, bias=(.04, -.03, .02)); assert c.state == DONE, c.detail
            assert abs(e[0] * 1e3 - c.result["x_mm"]) < 5.0 and abs(e[0]) < 5e-3, (h, seed, e, c.result)


def test_reports_reflector_missing_from_list():
    st = station(xs=(-1.122, 0.921, 1.122), x_m=.05, dist_m=.7); c, *_ = run(st, junk=(-.825,)); x = c.result["extra"]; assert len(x) == 1 and abs(x[0][0] + .825) < .01 and abs(x[0][1]) < .02
    assert run(station(xs=XS4, x_m=.05, dist_m=.7))[0].result["extra"] == []


@pytest.mark.parametrize("side", ["left", "right", "front"])
def test_leaves_from_anywhere_inside(side):
    """Vào hỏng giữa chừng: ra được mà không quẹt giá; giá song song thì chỉ đi tới."""
    st = G.fit_paths(station(side, dist_m=.65 if side != "front" else 1.3), .9, .35); goal = G.chain(st["exit"], G.stop_pose(st)); s0 = G.entry_start(st); n = 0
    for k in range(2, 11):
        p = G.advance(s0, {"kind": "straight", "dist": k / 10 * sum(s["dist"] for s in st["entry"])}); p = G.compose(p, (0, .05, .04))
        if side != "front" and not G.inside(st, p, .9, .35): continue      # vào bằng đầu: đủ chỗ quay ngay tại chỗ dừng
        n += 1; r = Rig(st, p); c = StationController(st, .9, .35); c.start_undock(0, r.o, p); t = 0
        while c.state not in (DONE, FAILED) and t < 90:
            o = c.step(t, r.o, None); r.move(o.v, o.w, .05); t += .05
            if side != "front": assert o.v >= 0
        assert c.state == DONE, (k, c.detail); assert math.hypot(r.p[0] - goal[0], r.p[1] - goal[1]) < .08 and r.minc > .08
    assert n >= 4 and not G.inside(st, s0, .9, .35) and not G.inside(st, goal, .9, .35)
    c = StationController(st, .9, .35); c.start_undock(0, (0, 0, 0), G.compose(G.stop_pose(st), (0, 0, .7))); assert c.state == FAILED and c.error_code == "D06"
