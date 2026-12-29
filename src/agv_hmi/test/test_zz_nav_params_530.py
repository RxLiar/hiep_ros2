"""5.3.0 — thông số Nav2 trong Cài đặt; khung hai bên trang Lộ trình vừa cửa sổ."""
import os, sys
os.environ.setdefault("QT_QPA_PLATFORM", "offscreen")
HERE = os.path.dirname(os.path.abspath(__file__)); sys.path.insert(0, os.path.join(HERE, "..")); sys.path.insert(0, HERE)
import pytest, yaml
from test_zz_ui_500 import qapp, win          # noqa: F401
from agv_hmi.core import nav_params as NV, nav_runtime as NR, node_params as NP, robot_profile as RP

BASE = {"controller_server": {"ros__parameters": {"FollowPath": {"lookahead_time": 2.0, "plugin": "x"}}},
        "local_costmap": {"local_costmap": {"ros__parameters": {"footprint": "[[1, 1]]", "inflation_layer": {"inflation_radius": .7}, "voxel_layer": {"scan": {"topic": "/scan"}}}}}}


@pytest.fixture
def F(tmp_path, monkeypatch):
    monkeypatch.setattr(NP, "FILE", str(tmp_path / "np.yaml")); (tmp_path / "base.yaml").write_text(yaml.safe_dump(BASE)); return tmp_path


def test_targets_split_costmaps_and_skip_startup_only():
    t = NV.targets(NV.COST, {"inflation_radius": 1.1, "obstacle_max_range": 9.0}); assert [n for n, _ in t] == list(NV.COSTMAPS) and all(p == [("inflation_layer.inflation_radius", 1.1)] for _, p in t)
    t = dict(NV.targets(NV.COST, {"obstacle_max_range": 9.0}, relaunch=True)); assert t[NV.COSTMAPS[0]] == [("voxel_layer.scan.obstacle_max_range", 9.0)] and t[NV.COSTMAPS[1]] == [("obstacle_layer.scan.obstacle_max_range", 9.0)]
    assert NV.targets("collision_monitor", {"FootprintApproach.time_before_collision": 2.0}) == [] and NV.targets(NP.CTRL, {"a": 1.0}) == [(NP.CTRL, [("a", 1.0)])]


def test_merged_file_keeps_base_and_adds_changes(F):
    b, o = str(F / "base.yaml"), str(F / "out.yaml"); assert NV.merged_file(b, o) == "" and not os.path.exists(o), "chưa chỉnh gì: dùng file gốc"
    NP.save(NV.COST, {"inflation_radius": 1.1}); NP.save(NP.CTRL, {"FollowPath.lookahead_time": 1.5}); assert NV.merged_file(b, o) == o
    d = yaml.safe_load(open(o)); lc = d["local_costmap"]["local_costmap"]["ros__parameters"]
    assert lc["inflation_layer"]["inflation_radius"] == 1.1 and lc["footprint"] == "[[1, 1]]" and lc["voxel_layer"]["scan"]["topic"] == "/scan" and d["controller_server"]["ros__parameters"]["FollowPath"] == {"lookahead_time": 1.5, "plugin": "x"}
    assert yaml.safe_load(open(b)) == BASE; (F / "hong.yaml").write_text("- 1"); assert NV.merged_file(str(F / "hong.yaml"), o) == "" and NV.merged_file(str(F / "khong_co"), o) == ""


def test_nav_args_use_merged_file(F, monkeypatch):
    monkeypatch.setattr(NV, "default_base", lambda: str(F / "base.yaml")); monkeypatch.setattr(NV, "OUT", str(F / "o.yaml")); monkeypatch.setattr(NV.merged_file, "__defaults__", ("", str(F / "o.yaml")))
    assert NR.nav_args(0, 0) == ["use_sim_time:=false"]; NP.save("planner_server", {"GridBased.cost_travel_multiplier": 3}); assert NR.nav_args(0, 0)[-1] == "nav_params_file:=" + str(F / "o.yaml")


def test_defaults_match_the_yaml_shipped_with_the_robot():
    p = os.path.join(HERE, "..", "..", "mec_mobile_navigation", "config", "navigation_diff.yaml")
    if not os.path.isfile(p): pytest.skip("không có mec_mobile_navigation cạnh agv_hmi")
    d = yaml.safe_load(open(p, encoding="utf-8"))
    for node in (NP.CTRL, *NV.SPEC):
        for n, ps in NV.targets(node, {k: v[0] for k, v in NP.SPEC[node].items()}, relaunch=True):
            for name, val in ps:
                x = d
                for k in n.split("/") + ["ros__parameters"] + name.split("."): x = x[k]
                assert x == pytest.approx(val), (n, name)


def test_page_saves_sends_and_warns(win, F, monkeypatch):      # noqa: F811
    w = win; s = w._settings; sent = []; tags = []; said = []; s.open("ctl.nav"); from agv_hmi.ui.v5.widgets import Row
    class Ros:
        def node_params_ready(_s, n): return True
        def set_node_parameters(_s, n, p, tag=""): sent.append((n, p)); tags.append(tag)
    monkeypatch.setattr(s.node, "ros", Ros()); s._nav_check(); r = NV.corner_m(RP.footprint_rect(RP.active_profile(RP.load_store())), .05); assert .7 < r < 1.3 and not s._nav_warn.isHidden()
    s._param_set(NV.COST, "inflation_radius", 1.3); assert s._nav_warn.isHidden() and [n for n, _ in sent] == ["/" + c for c in NV.COSTMAPS]
    sent.clear(); s._param_set("collision_monitor", "FootprintApproach.time_before_collision", 2.0); assert not sent and NP.get("collision_monitor", "FootprintApproach.time_before_collision") == 2.0
    row = next(x for x in s._pages["ctl.nav"].findChildren(Row) if getattr(x, "param", None) and x.param[1] == "FollowPath.rotate_to_heading_min_angle"); assert round(row.control.value()) == 52
    assert all(x.d_lbl.text() for x in s._pages["ctl.nav"].findChildren(Row) if getattr(x, "param", None)), "dòng nào cũng phải có giải thích"
    assert tags == ["v5", "v5q"]; s.toast.connect(lambda t, k: said.append(k)); tags.clear(); s._nav_reset(); assert set(tags) == {"v5q"} and said == ["ok"], "một lần bấm: một thông báo"
    s.node._result('{"tag": "v5q", "ok": true}'); assert said == ["ok"]; s.node._result('{"tag": "v5q", "ok": false, "reason": "x"}'); assert said == ["ok", "error"]
    assert not NP.overrides(NV.COST) and not NP.overrides("collision_monitor") and sent


def test_route_panels_never_leave_the_window(win, qapp):       # noqa: F811
    w = win; w._sidebar.switch(3); r = w._routes; R, L = r._status_panel, r._list_panel; keep = w.size(), R._expanded_w, L._expanded_w
    try:
        for ww, hh, rw, lw in ((1024, 700, 316, 300), (1280, 800, 500, 500), (1280, 800, 900, 300), (1920, 1080, 900, 900), (1024, 700, 700, 220)):
            w.resize(ww, hh); R._expanded_w, L._expanded_w = rw, lw; r._panel_fit.apply()
            for _ in range(6): qapp.processEvents()
            a = R.mapTo(w, R.rect().topLeft()).x(); assert a + R._handle.width() + R.shown_width() <= w.width() + 1, (ww, rw, lw, a, R.shown_width()); assert R.shown_width() >= min(rw, 316) and R._expanded_w == rw, "vẫn nhớ bề rộng người dùng chọn"
        w.resize(1920, 1080); R._expanded_w, L._expanded_w = 400, 300; r._panel_fit.apply(); assert R.shown_width() == 400 and not L.is_collapsed()
    finally:
        w.resize(keep[0]); R._expanded_w, L._expanded_w = keep[1:]; r._panel_fit.apply()
