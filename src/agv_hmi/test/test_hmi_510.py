"""5.1.0 — HMI theo đúng chuyến khi xe tự đi sạc, trạm gắn với bản đồ, điều kiện tự về sạc, một bộ an toàn duy nhất, ảnh nhỏ lộ trình."""
import json, os, sys
os.environ.setdefault("QT_QPA_PLATFORM", "offscreen")
HERE = os.path.dirname(os.path.abspath(__file__)); sys.path.insert(0, os.path.join(HERE, ".."))
import pytest
from agv_hmi.core import charge_cfg as CC, exec_follow as EF, nav_runtime as NR, stations as ST, status_line as SL

ORD = {"order_id": "HMI-A-1", "steps": [{"step_id": f"S{i}", "meta": {"wp": i}} for i in range(5)]}
ms = lambda oid, st, typ="", det="", total=0: {"order_id": oid, "state": st, "order_type": typ, "detail": det, "total": total}


@pytest.mark.parametrize("m,acc,parked,want", [
    (ms("HMI-A-1", 1), True, False, EF.OWN),
    (ms("HMI-A-1", 7, det="battery_low: parked"), True, False, EF.PARK),
    (ms("HMI-A-1", 7, det="cancelled by operator"), True, False, EF.OWN),
    (ms("AUTOCHG-1", 1, "CHARGE"), True, False, EF.PARK),
    (ms("AUTOCHG-1", 4, "CHARGE"), True, True, EF.PARK),
    (ms("HMI-A-1-R12ab", 1), True, True, EF.RESUMED),
    (ms("ACS-77", 1), True, False, EF.REPLACED),
    (ms("ACS-77", 5), True, False, EF.WAIT),
    (ms("CU-5", 1), False, False, EF.WAIT)])                      # vừa gửi, executive còn báo lệnh trước
def test_follow_classify(m, acc, parked, want):
    assert EF.classify(m, ORD, acc, parked) == want


def test_resumed_order_keeps_waypoint_numbers():
    o = EF.resumed_order(ORD, ms("HMI-A-1-R12ab", 1, total=2))
    assert [s["meta"]["wp"] for s in o["steps"]] == [3, 4] and o["order_id"] == "HMI-A-1-R12ab" and len(ORD["steps"]) == 5
    assert EF.resumed_order(ORD, ms("x", 1, total=9)) is None


def test_status_line_charging():
    b = {"ros": True, "motor": True}
    v = SL.view({**b, "to_charge": True, "target": "Sạc A", "pct": 20, "exec_run": True}); assert v["key"] == "tocharge" and "Sạc A" in v["text"]
    assert SL.view({**b, "charging": True, "pct": 40})["key"] == "charge"
    assert SL.view({**b, "charge_fault": True, "pct": 10})["key"] == "chgfault"
    assert SL.view({**b, "estop": True, "charging": True})["key"] == "estop", "dừng khẩn luôn đứng trên"


def test_station_belongs_to_map(tmp_path, monkeypatch):
    monkeypatch.setattr(ST, "STATIONS_FILE", str(tmp_path / "st.json"))
    ST.add("A", 1, 0, kind="charge", map_path="/m/tang1.yaml"); ST.add("B", 9, 0, kind="charge", map_path="/m/tang2.yaml"); ST.add("Cũ", 5, 0, kind="charge")
    names = lambda p: [s["name"] for s in CC.charge_stations_payload(ST.load(), p)]
    assert names("/khac/tang1.yaml") == ["A", "Cũ"] and names("/m/tang2.yaml") == ["B", "Cũ"], "trạm cũ chưa gắn bản đồ vẫn dùng được"
    assert ST.first_of_kind("charge", "/m/tang1.yaml", near=(4.5, 0))["name"] == "Cũ" and ST.first_of_kind("charge", "/m/tang1.yaml", near=(0, 0))["name"] == "A"


def test_readiness_and_acs_first():
    r = dict(CC.readiness({"enabled": True}, {"state": "NORMAL"}, [{"name": "A"}], "AUTO")); assert all(r.values())
    r = dict(CC.readiness({"enabled": True}, None, [], "")); assert r == {"enabled": True, "station": False, "executive": False, "auto": False}
    assert CC.describe({"state": "NORMAL", "level": "low", "pct": 22, "blocked": "acs"})["key"] == "bc_blocked_acs"
    assert CC.describe({"state": "GOING", "pct": 60, "target": "A", "cfg": {"low_pct": 25}})["key"] == "bc_going_manual"
    assert CC.describe({"state": "GOING", "pct": 20, "target": "A", "cfg": {"low_pct": 25}})["key"] == "bc_going"


def test_only_one_safety_monitor():
    assert NR.safety_args(1, own=False) == ["safety:=false"], "phần cứng đã chạy safety_monitor"
    assert NR.safety_args(0, own=False) == ["safety:=true"] and NR.safety_args(1, own=True) == ["safety:=true"] and NR.safety_args(2, own=True) == ["safety:=false"]


# ---------------------------------------------------------------- ảnh nhỏ lộ trình
@pytest.fixture
def mapfile(tmp_path):
    import numpy as np
    a = np.full((200, 300), 205, np.uint8); a[50:150, 60:240] = 254; a[50, 60:240] = 0; a[149, 60:240] = 0
    (tmp_path / "m.pgm").write_bytes(b"P5\n300 200\n255\n" + a.tobytes())
    (tmp_path / "m.yaml").write_text("image: m.pgm\nresolution: 0.05\norigin: [-3.0, -2.0, 0.0]\nnegate: 0\noccupied_thresh: 0.65\nfree_thresh: 0.25\n"); return str(tmp_path / "m.yaml")


def test_thumb_frame_and_render(mapfile):
    global _app
    from PyQt6.QtWidgets import QApplication
    _app = QApplication.instance() or QApplication([])           # giữ tham chiếu: app bị dọn thì các tệp test sau hỏng
    from agv_hmi.ui.v5 import route_thumb as RT, theme as TH
    g, s, x0, top, box = RT.load(mapfile)
    assert box == pytest.approx((0.0, 0.5, 9.0, 5.5)), "khung nhìn là phần đã quét, bỏ vùng chưa biết"
    r = lambda *p: {"map_path": mapfile, "waypoints": [{"x": x, "y": y} for x, y in p]}
    f1, k1 = RT.frame(box, RT.points(r((1, 1), (3, 1))), 240, 112); f2, k2 = RT.frame(box, RT.points(r((1, 1), (8, 5))), 240, 112)
    assert k1 == k2 and f1(1, 1) == f2(1, 1), "cùng bản đồ thì cùng khung nhìn để so sánh được"
    pm = RT.render(r((1, 1), (8, 1)), 240, 112, 1.0); im = pm.toImage(); a, b = f1(1, 1), f1(8, 1)
    assert im.pixelColor(int(a.x()), int(a.y())) == TH.c("ok") and im.pixelColor(int(b.x()), int(b.y())) == TH.c("stop")
    mid = im.pixelColor(int((a.x() + b.x()) / 2), int(a.y())); assert abs(mid.blue() - TH.c("blue").blue()) < 30
    assert RT.render({"map_path": mapfile, "waypoints": []}, 240, 112) is None
    assert RT.render({"map_path": "/khong/co.yaml", "waypoints": [{"x": 0, "y": 0}, {"x": 5, "y": 1}]}, 240, 112) is not None, "mất tệp bản đồ vẫn thấy hình dạng đường"


def test_logo_without_asset_files(monkeypatch):
    """5.1.1: máy anh thiếu thư mục assets, logo vẫn phải hiện."""
    global _app
    from PyQt6.QtWidgets import QApplication
    _app = QApplication.instance() or QApplication([])
    from agv_hmi.core import brand
    monkeypatch.setattr(brand, "MARK", "/khong/co.png"); monkeypatch.setattr(brand, "LOGO_FULL", "/khong/co.png")
    for full in (False, True):
        im = brand.logo_pixmap(full).toImage(); assert im.width() > 200
        assert any(im.pixelColor(x, im.height() // 2).alpha() > 200 for x in range(im.width()))


def test_flags_for_every_language():
    """5.1.1: mỗi ngôn ngữ có cờ riêng, vẽ bằng mã."""
    global _app
    from PyQt6.QtWidgets import QApplication
    _app = QApplication.instance() or QApplication([])
    from agv_hmi.ui.i18n import LANGUAGES
    from agv_hmi.ui.v5 import flags as F
    assert {l["code"] for l in LANGUAGES} == set(F._DRAW)
    ims = [F.flag_pixmap(l["code"], 40, 1.0).toImage() for l in LANGUAGES]
    assert len({bytes(i.constBits().asarray(i.sizeInBytes())) for i in ims}) == len(LANGUAGES)
