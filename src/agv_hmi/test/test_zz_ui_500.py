"""5.0.0 — vỏ giao diện (chạy sau cùng: bộ màu 5.0 đổi cách mọi widget nhận chữ và màu trong cả tiến trình)."""
import os, sys
os.environ.setdefault("QT_QPA_PLATFORM", "offscreen")
HERE = os.path.dirname(os.path.abspath(__file__)); sys.path.insert(0, os.path.join(HERE, ".."))
import pytest
from agv_hmi.core import status_line as SL
from agv_hmi.ui import i18n


@pytest.fixture(scope="module")
def qapp():
    from PyQt6.QtWidgets import QApplication
    return QApplication.instance() or QApplication([])


@pytest.fixture(scope="module")
def win(qapp):
    from agv_hmi.ui.theme_manager import ThemeManager
    from agv_hmi.ui.main_window import MainWindow
    from agv_hmi.ui import route_manager as RMG, stations_page  # noqa: F401
    keep = RMG.load_all; RMG.load_all = lambda *a, **k: []          # tên lộ trình của người dùng không phải chữ cần dịch
    qss = qapp.styleSheet(); tm = ThemeManager(qapp); tm.apply_initial()
    w = MainWindow(role="engineer", theme_mgr=tm, level="expert", user="amr"); w.resize(1280, 800); w.show(); qapp.processEvents()
    yield w
    RMG.load_all = keep; w.close(); qapp.setStyleSheet(qss)


def _texts(w):
    from PyQt6.QtWidgets import QAbstractButton, QGroupBox, QLabel, QWidget
    from agv_hmi.ui.v5.widgets import Seg
    out = []
    for x in w.findChildren(QWidget):
        out += [x.text()] if isinstance(x, (QLabel, QAbstractButton)) else [x.title()] if isinstance(x, QGroupBox) else [t for t, _ in x._items] if isinstance(x, Seg) else []
        out.append(x.toolTip())
    return [t for t in out if t]


def test_switch_language_leaves_nothing_behind(win, qapp):
    import re
    vi = re.compile(r"[ăâđêôơưàáạảãằắặẳẵầấậẩẫèéẹẻẽềếệểễìíịỉĩòóọỏõồốộổỗờớợởỡùúụủũừứựửữỳýỵỷỹ]", re.I); old = i18n.get_lang()
    try:
        i18n.set_lang("vi", persist=False); win._retranslate_all(); n = len(_texts(win))
        for l in ("en", "ko", "ja", "zh"):
            i18n.set_lang(l, persist=False); win._retranslate_all(); qapp.processEvents()
            left = [t for t in _texts(win) if vi.search(t) and t not in ("Tiếng Việt",)]
            assert not left, (l, left[:8])
        i18n.set_lang("vi", persist=False); win._retranslate_all()
        assert abs(len(_texts(win)) - n) < 6 and win._sidebar is not None and "Sẵn sàng" in SL.view({"ros": True, "motor": True})["text"]
    finally:
        i18n.set_lang(old, persist=False); win._retranslate_all()


def test_every_page_fits(win, qapp):
    from PyQt6.QtWidgets import QScrollArea
    for wd, hg in ((1280, 800), (1024, 600)):
        win.resize(wd, hg); qapp.processEvents()
        assert win.width() <= wd + 30, (wd, win.width())
        for i in range(win._pages.count()):
            win._sidebar.switch(i); qapp.processEvents()
        for k in win._settings._pages:
            win._sidebar.switch(win._sidebar.IDX_SETTINGS); win._settings.open(k); qapp.processEvents()
            pg = win._settings._pages[k]
            if pg.scroll is not None:
                assert pg.scroll.widget().minimumSizeHint().width() <= pg.scroll.viewport().width() + 2, (wd, k)
    win.resize(1280, 800); win._sidebar.switch(0)


def test_roles_and_settings_sections(qapp, win):
    from agv_hmi.ui.safety_page import SafetyPage
    from agv_hmi.ui.v5 import settings as S
    from PyQt6.QtWidgets import QWidget
    SettingsPage = lambda role, level=None: S.SettingsPage(role, level=level, embeds={"safety": SafetyPage(), "forklift": QWidget(), "fleet": QWidget()})
    assert SettingsPage("operator").sections == ["sys", "ctl", "about"]
    assert "adv" not in SettingsPage("engineer", level="engineer").sections and "adv" in SettingsPage("engineer", level="expert").sections


def test_call_technician_horn_and_acs(win, monkeypatch):
    sent, horn = [], []
    win.incident_signal.connect(sent.append); monkeypatch.setattr(win, "_conveyor_cmd_cb", horn.append)
    win._operator_report('{"reason":"x"}'); assert sent and horn == [{"type": "buzzer", "duration": 1.5}] and win._call_t.isActive()
    win._call_horn(); assert len(horn) == 2; win._call_stop(); assert not win._call_t.isActive()


def test_estop_shows_on_bar_and_home(win):
    win.on_estop_update(True); win._refresh_status(); assert win._status_state()["estop"] and SL.view(win._status_state())["key"] == "estop"
    win.on_estop_update(False); win._refresh_status(); assert SL.view(win._status_state())["key"] != "estop"


def test_resize_grips(win, qapp):
    from agv_hmi.ui.v5.resize import GRIPS, grip_rect
    rs = [grip_rect(e, 1280, 800) for e, _ in GRIPS]
    assert rs[0][:2] == (0, 16) and rs[1][0] == 1274 and rs[5] == (1272, 792, 8, 8)
    assert all(x >= 0 and y >= 0 and x + w <= 1280 and y + h <= 800 for x, y, w, h in rs)


def test_theme_swap_and_text_fix(win, qapp):
    from PyQt6.QtWidgets import QGroupBox, QLabel, QPushButton
    from agv_hmi.ui.v5 import theme as TH
    b = QPushButton("💾 Lưu Map"); assert b.text() == "Lưu Map" and not b.icon().isNull()
    assert QGroupBox("ĐIỂM ĐI (WAYPOINT)").title() == "Điểm đi (waypoint)" and QLabel("PLC가 연결").text() == "PLC가 연결"
    l = QLabel("x"); l.setStyleSheet("color:#8B949E;font-size:11px;"); light = l.styleSheet(); assert "11px" not in light and "#8B949E" not in light
    TH.install(qapp, True)
    try:
        assert l.styleSheet() != light, "đổi sáng / tối thì màu cũ phải đổi theo"
    finally:
        TH.install(qapp, False)


# ---------------------------------------------------------------- 5.1
def test_window_buttons(win, qapp, monkeypatch):
    from PyQt6.QtCore import QPoint
    from PyQt6.QtWidgets import QMessageBox
    t = win._titlebar
    for wd in (1280, 1024):
        win.resize(wd, 700); qapp.processEvents()
        xs = [b.mapTo(win, QPoint(0, 0)).x() for b in (t._stop, t._w_min, t._w_max, t._w_close)]
        assert xs == sorted(xs) and xs[-1] + t._w_close.width() <= win.width(), "ba nút nằm trọn ở góc trên phải"
        assert xs[1] - (xs[0] + t._stop.width()) >= 14, "cách nút DỪNG để không bấm nhầm"
    t._w_max.click(); qapp.processEvents(); assert win.isMaximized() and t._w_max._max
    t._w_max.click(); qapp.processEvents(); assert not win.isMaximized() and not t._w_max._max
    t._w_min.click(); qapp.processEvents(); assert win.isMinimized(); win.showNormal(); qapp.processEvents()
    closed, said = [], []; monkeypatch.setattr(win, "close", lambda: closed.append(1))
    monkeypatch.setattr(QMessageBox, "exec", lambda self: said.append(self.text()) or 0); pick = [0]
    monkeypatch.setattr(QMessageBox, "clickedButton", lambda self: self.buttons()[pick[0]] if pick[0] is not None else None)
    from agv_hmi.ui.i18n import T
    pick[0] = None; t._w_close.click(); assert said and not closed, "bấm nhầm X thì app vẫn mở"
    monkeypatch.setattr(QMessageBox, "clickedButton", lambda self: next(b for b in self.buttons() if b.text() == T("Đóng ứng dụng")))
    win._mission_running = True
    try:
        t._w_close.click(); assert closed and said[-1] == T("Xe đang làm việc. Đóng ứng dụng sẽ dừng xe và huỷ chuyến này.")
    finally:
        win._mission_running = False


def test_route_cards_mark_selected(win, qapp, monkeypatch):
    from agv_hmi.ui import routes_page as RP
    rs = [{"id": f"r{i}", "name": f"L{i}", "map_path": "", "waypoints": [{"x": 0, "y": 0, "name": "A"}, {"x": i, "y": 1, "name": "B"}]} for i in (1, 2)]
    monkeypatch.setattr(RP.RM, "load_all", lambda *a, **k: rs); p = win._routes
    old = p._current_route; p._current_route = None
    try:
        p.refresh(); cards = p._cards(); assert len(cards) == 2
        cards[1].thumb.click(); qapp.processEvents()
        assert p._current_route["id"] == "r2" and [bool(c.property("on")) for c in p._cards()] == [False, True], "chạm ảnh là chọn lộ trình"
        win._sidebar.switch(3); qapp.processEvents(); vp = p._cards_widget.parentWidget()
        assert p._cards_widget.width() <= vp.width(), "thẻ không bị xén mép phải"
        p.refresh(); assert [bool(c.property("on")) for c in p._cards()] == [False, True], "làm mới danh sách vẫn giữ lựa chọn"
    finally:
        monkeypatch.undo(); p._current_route = old; p.refresh()


def test_home_cards_do_not_overlap(win, qapp):
    p = win._op_panel; keep = p.has_charger; p.has_charger = True
    rs = [{"id": f"h{i}", "name": f"L{i}", "updated_at": str(i), "waypoints": [{"x": 0, "y": 0, "name": "A"}, {"x": i, "y": 1, "name": "B"}]} for i in range(5)]
    try:
        win._sidebar.switch(0); p._sig = None; p.set_routes(rs, [])
        for hg, most in ((600, 2), (800, 4)):
            win.resize(1024, hg); p.apply({"key": "ready", "tone": "idle", "text": "", "head": "", "tip": ""}, {}); qapp.processEvents(); qapp.processEvents()
            g = [w for w, _ in p._picks if w.isVisible()]; assert len(g) == most
            assert all(b.y() >= a.y() + a.height() for a, b in zip(g, g[1:])) and all(w.height() >= w.minimumSizeHint().height() for w in g), hg
            assert p._sel in [r["id"] for w, r in p._picks if w.isVisible()]
    finally:
        p.has_charger = keep; win.resize(1280, 800); win._refresh_home_routes()


def test_charge_page_tells_what_is_missing(win):
    from agv_hmi.ui.i18n import T
    s = win._settings; s.open("bat"); s.set_live(charge=(None, [], "")); s._fill_charge()
    assert s._cg_sum.t_lbl.text() == T("Xe chưa tự về sạc được") and not s._cg_go.isEnabled()
    s.set_live(charge=({"state": "NORMAL", "cfg": {"enabled": True, "low_pct": 25}}, [{"name": "Sạc A"}], "AUTO")); s._fill_charge()
    assert s._cg_sum.t_lbl.text() == T("Xe tự về sạc khi pin còn {}%", 25) and s._cg_go.isEnabled()


def test_station_trip_stays_on_running_map(win, monkeypatch):
    """Bản đồ đang chọn ở trang Bản đồ khác bản đồ đang chạy: đi tới trạm không được khởi động lại Nav2."""
    seen = []
    monkeypatch.setattr(win, "_run_navigation_mission", lambda w, m=None: seen.append((w[-1].get("go_charge"), m)))
    monkeypatch.setattr(win._nav_launcher, "is_running", lambda: True); monkeypatch.setattr(win._nav_launcher, "current_extra_args", ["map:=/m/dang_chay.yaml"], raising=False)
    monkeypatch.setattr(win._nav, "_selected_map_path", "/m/khac.yaml")
    win._goto_station({"name": "S", "x": 1, "y": 0, "yaw": 0, "kind": "charge"}); assert seen == [(True, "/m/dang_chay.yaml")]
    monkeypatch.setattr(win, "_exec_alive", lambda: True); monkeypatch.setattr(win, "_charge_status", {"state": "GOING"})
    win._goto_station({"name": "S", "x": 1, "y": 0, "yaw": 0, "kind": "charge"}); assert len(seen) == 1, "đang về sạc thì không gửi thêm lệnh"
