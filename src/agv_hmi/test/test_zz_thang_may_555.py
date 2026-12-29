"""5.5.5 — xe đi thang máy sang tầng khác: HMI theo đúng bản đồ xe đang chạy; hướng cửa thang gửi lên ACS."""
import json, math, os, sys
from types import SimpleNamespace as NS
os.environ.setdefault("QT_QPA_PLATFORM", "offscreen")
HERE = os.path.dirname(os.path.abspath(__file__)); sys.path[:0] = [os.path.join(HERE, ".."), HERE]
import numpy as np
import pytest
from agv_hmi.core import acs_graph as AG, map_match as MM, nav_runtime as NR, pose_memory as PM
from agv_hmi.ui import map_widget as MW
from test_battery_430 import qapp  # noqa: F401


def make(d, name, w, h, walls, ox=0.0):
    a = np.full((h, w), 254, np.uint8)
    for r, c in walls:
        a[r, c] = 0
    (d / f"{name}.pgm").write_bytes(b"P5\n# chu thich\n%d %d\n255\n" % (w, h) + a.tobytes())
    (d / f"{name}.yaml").write_text(f"image: {name}.pgm\nresolution: 0.05\norigin: [{ox}, 0, 0]\nnegate: 0\noccupied_thresh: 0.65\nfree_thresh: 0.25\n")
    g = np.where(a[::-1] == 0, 100, 0)
    msg = NS(info=NS(width=w, height=h, resolution=0.05000000074505806, origin=NS(position=NS(x=ox, y=0.0))), data=g.ravel().tolist())
    return str(d / f"{name}.yaml"), msg


@pytest.fixture
def win(qapp, tmp_path, monkeypatch):  # noqa: F811
    from agv_hmi.fleet.map_registry import HmiFleetMapRegistry
    from agv_hmi.ui.main_window import MainWindow
    monkeypatch.setitem(MW.LIVE, "path", "")
    w = MainWindow(role="engineer"); w._fleet_map_registry = HmiFleetMapRegistry(tmp_path / "maps", library_dir=tmp_path / "lib")
    w.f1, w.m1 = make(tmp_path, "tang1", 20, 12, [(2, 3), (8, 9)]); w.f2, w.m2 = make(tmp_path, "tang2", 20, 12, [(2, 3), (9, 9)])      # cùng cỡ, cùng gốc: chỉ khác một ô tường
    w.a1, w.a2 = (w._fleet_map_registry.ensure_registered(f, name=n)["active_yaml"] for f, n in ((w.f1, "Tầng 1"), (w.f2, "Tầng 2")))
    w.ctx = []; w._fleet_map_context_cb = lambda d: w.ctx.append(d["map_id"])
    yield w
    w.close(); MW.LIVE["path"] = ""


def mid(p): return os.path.basename(os.path.dirname(p))


def test_same_content_is_the_same_map(tmp_path):
    a, m = make(tmp_path, "a", 9, 7, [(1, 2)]); b, _ = make(tmp_path, "b", 9, 7, [(1, 2)]); c, _ = make(tmp_path, "c", 9, 7, [(1, 3)]); d, _ = make(tmp_path, "d", 9, 7, [(1, 2)], ox=1.0)
    assert MM.same_file(a, b) and not MM.same_file(a, c) and not MM.same_file(a, d) and not MM.same_file(a, "")
    i = m.info; g = MM.of_grid(i.width, i.height, i.resolution, 0.0, 0.0, m.data)
    assert MM.find(g, ["", str(tmp_path / "khong.yaml"), c, d, b, a]) == b
    assert NR.same_map([f"map:={a}"], [f"map:={b}", "safety:=true"]) and not NR.same_map([f"map:={a}"], [f"map:={c}"]) and NR.same_map([], []) and not NR.same_map([], [f"map:={a}"])


def test_hmi_follows_the_robot_through_the_lift(win):
    w, L = win, win.live_map
    w._nav._waypoints = []; w._nav.load_map_path(w.a1)
    class Run:                                                     # Nav2 do HMI mở ở tầng 1
        current_extra_args = [f"map:={w.f1}", "safety:=true"]
        def is_running(self): return True
        def stop(self): self.current_extra_args = []
    w._nav_launcher = Run()
    L.on_probe(w.f1); w.on_map_update(w.m1)
    assert MM.same_file(L.path, w.f1) and not L.off(w.a1) and L.off(w.a2) and w.ctx == [mid(w.a1)]
    # trong thang: executive nạp bản đồ tầng 2; map_server vẫn khai tệp tầng 1
    L.on_context(json.dumps({"map_id": mid(w.a2), "map_path": w.a2, "source": "executive:SWITCH_MAP"})); assert L.path == w.f1          # chưa có /map mới thì chưa đổi
    w.on_map_update(w.m2); L.on_probe(w.f1)
    assert L.path == w.a2 == w._active_map_path() and w._nav.map_widget.map_path == w.a2 and w._nav_launcher.current_extra_args == [f"map:={w.a2}", "safety:=true"]
    assert w.ctx == [mid(w.a1), mid(w.a2)] and w.acs_share.nav_map_id == mid(w.a2) and w._ops425._map_id() == w.a2
    # xem bản đồ tầng 1 lúc xe ở tầng 2: không vẽ xe, không lấy toạ độ xe
    w._nav.load_map_path(w.f1); w.on_pose_update(0.3, 0.2, 0.0); assert w._nav._pose_now is None and L.off(w._nav.map_widget.map_path)
    w._nav.map_widget.resize(400, 300); w._nav.map_widget.grab()
    w._nav.load_map_path(w.f2); w.on_pose_update(0.3, 0.2, 0.0); assert w._nav._pose_now == (0.3, 0.2, 0.0)
    # đang soạn lộ trình tầng 2 thì xe về tầng 1 cũng không giật bản đồ đi
    w._nav._waypoints = [{"label": "0", "x": 0.1, "y": 0.1}]; w.on_map_update(w.m1); assert L.path == w.f1 and w._nav.map_widget.map_path == w.f2
    L.on_probe(""); assert L.path == ""


def test_hmi_restarted_on_the_upper_floor(win):
    from agv_hmi.ui.live_map import LiveMap
    w = win; got = []; L = LiveMap(w); L.changed.connect(lambda p, o: got.append(p))
    L.on_grid(w.m2); L.on_probe(w.f1); assert got == [w.a2]                    # không cần executive nhắc lại: tìm trong kho theo nội dung /map
    odd = NS(info=NS(width=5, height=5, resolution=.05, origin=NS(position=NS(x=0, y=0))), data=[0] * 25)
    L.on_grid(odd); assert L.path == w.a2                                      # /map của lúc quét bản đồ: bỏ qua


def test_restore_pose_only_on_the_same_floor(tmp_path, monkeypatch):
    monkeypatch.setattr("agv_hmi.core.acs_graph.map_id_for_yaml", lambda p, registry=None: os.path.basename(os.path.dirname(p)))
    m = PM.PoseMemory(str(tmp_path / "p.json"), min_interval_s=0); m.update(1, 2, 0.1, "/x/fleet_maps/M00001/active.yaml", True)
    assert m.candidate("/x/fleet_maps/M00001/active.yaml") and m.candidate("/x/fleet_maps/M00002/active.yaml") is None


def test_lift_door_heading_goes_to_acs():
    P = lambda x, y, t="junction", **k: {"label": "0", "x": x, "y": y, "type": t, "name": "", "node": "", "tasks": [], **k}
    yaw = lambda w: [v.get("yaw") for v in AG.build_proposal("M12345", w)["visits"]]
    assert yaw([P(0, 0), P(4, 0, "elevator")]) == [None, 0.0001]
    assert yaw([P(3, 5, "elevator"), P(3, 1)])[0] == pytest.approx(math.pi / 2, abs=1e-3)          # cửa là điểm đầu: ngược hướng đi ra
    assert yaw([P(0, 0), P(4, 0, "work", heading=90), P(8, 0, "work")]) == [None, pytest.approx(math.pi / 2, abs=1e-3), None]      # hướng dừng đã đặt cũng gửi
    assert yaw([P(0, 0), P(4, 0, "elevator", heading=-90)])[1] == pytest.approx(-math.pi / 2, abs=1e-3)
