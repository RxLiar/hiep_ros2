"""4.28.1 — rà luồng điểm lộ trình: tạo điểm / ghé lại nút cũ (như bấm trên map) -> lưu -> nạp -> order.
Lộ trình mô phỏng ảnh của anh: B(giao lộ kho B) -> D(giao lộ kho D) -> Kho D -> D -> E(giao lộ 6) -> ... -> Kho C
-> E -> D -> B (đi về qua các giao lộ cũ)."""
import math
import os

import pytest

from agv_hmi.core import order_builder as OB
from agv_hmi.core import prefs
from agv_hmi.core import waypoint_model as WM

PTS = {"B": (-10.0, 3.0), "D": (0.0, 0.0), "KD": (0.0, -10.0), "E": (9.0, 0.5), "KC": (9.0, 11.0)}
VISITS = ["B", "D", "KD", "D", "E", "KC", "E", "D", "B"]


def build():
    wps = []
    for name in VISITS:
        x, y = PTS[name]
        typ = "work" if name.startswith("K") else "junction"
        act, i = WM.append_click(wps, x, y, typ, radius=0.5)
        if act == "new":
            wps[i]["name"] = name
            if typ == "work":
                wps[i]["tasks"] = [{"type": "conveyor", "conveyor_ids": [1], "operation": "receive"}]
    return wps


def nav_steps(order):
    return [s for s in order["steps"] if s["action"] == "NAVIGATE"]


@pytest.fixture(autouse=True)
def _prefs():
    keep = {k: prefs.get(k) for k in ("route_lane", "route_junction_pass", "route_corner_speed")}
    yield
    for k, v in keep.items():
        prefs.set(k, v)


def test_revisits_share_node_and_are_all_in_order():
    wps = build()
    assert [w["label"] for w in wps] == [str(i) for i in range(1, 10)]
    assert len({w["node"] for w in wps}) == 5, "ghé lại = cùng nút, không tạo điểm mới"
    assert wps[3]["node"] == wps[1]["node"] == wps[7]["node"] and wps[6]["node"] == wps[4]["node"]
    assert wps[3]["tasks"] == [] and wps[2]["tasks"], "task là của từng lượt ghé; giao lộ không có task"
    prefs.set("route_lane", True); prefs.set("route_junction_pass", False)
    navs = nav_steps(OB.route_to_order(wps))
    assert len(navs) == 9, "mọi lượt ghé (kể cả giao lộ cũ khi đi về) đều thành một bước"
    assert [(s["pose"]["x"], s["pose"]["y"]) for s in navs] == [PTS[n] for n in VISITS]


def test_save_load_keeps_everything(tmp_path, monkeypatch):
    from agv_hmi.ui import route_manager as RM
    monkeypatch.setattr(RM, "ROUTES_DIR", str(tmp_path))
    wps = build()
    wps[6]["heading"] = -90.0                     # lượt về qua giao lộ E: đặt hướng cố định
    wps[3]["stop"] = False
    r = RM.create_route("kho D - kho C", "/maps/m.yaml", WM.clone(wps), map_id="M00001")
    back = WM.normalize(RM.get_route(r["id"])["waypoints"])
    for a, b in zip(wps, back):
        for k in ("x", "y", "node", "type", "tasks", "heading", "stop", "name", "label"):
            assert a.get(k) == b.get(k), (k, a, b)


def test_junction_pass_only_with_lanes_and_fixed_heading_stops():
    wps = build()
    wps[6]["heading"] = -90.0
    prefs.set("route_lane", True); prefs.set("route_junction_pass", True); prefs.set("route_corner_speed", 0.4)
    navs = nav_steps(OB.route_to_order(wps))
    pt = [bool(s.get("params", {}).get("pass_through")) for s in navs]
    # B(đầu) D KD D E KC E(hướng cố định) D B(cuối)
    assert pt == [True, True, False, True, True, False, False, True, False], pt
    assert navs[1]["params"]["corner_speed_mps"] == 0.4 and navs[1]["params"]["lane"] is True
    assert abs(navs[6]["pose"]["yaw"] - math.radians(-90)) < 1e-3, "lượt về có hướng cố định: dừng, quay đúng hướng"
    prefs.set("route_lane", False)
    navs = nav_steps(OB.route_to_order(wps))
    assert not any(s.get("params", {}).get("pass_through") for s in navs), \
        "không đi theo làn: không cua sớm (trước 4.28.1 xe bỏ qua giao lộ cũ)"
    assert len(navs) == 9


def test_auto_heading_on_return_trip():
    wps = build()
    prefs.set("route_lane", True); prefs.set("route_junction_pass", False)
    navs = nav_steps(OB.route_to_order(wps))
    deg = [round(math.degrees(s["pose"]["yaw"])) for s in navs]
    # D lượt đi: hướng xuống kho D (-90); D lượt về (idx 3): hướng sang E; D lượt về lần 2 (idx 7): hướng sang B
    assert deg[1] == -90
    assert deg[3] == round(math.degrees(math.atan2(0.5, 9.0)))
    assert deg[7] == round(math.degrees(math.atan2(3.0, -10.0)))
