"""5.4.2 — vạch giữa hai khung: giữ và kéo hai chiều, bấm hụt không ẩn khung, nội dung không bị cắt."""
import os, sys
os.environ.setdefault("QT_QPA_PLATFORM", "offscreen")
HERE = os.path.dirname(os.path.abspath(__file__)); sys.path[:0] = [os.path.join(HERE, ".."), HERE]
from PyQt6.QtCore import QEvent, QPointF, Qt
from PyQt6.QtGui import QMouseEvent
from PyQt6.QtWidgets import QHBoxLayout, QLabel, QScrollArea, QWidget
from test_battery_430 import qapp  # noqa: F401
from agv_hmi.core import prefs
from agv_hmi.ui.collapsible import CollapsiblePanel, GripSplitter, PanelFit


def mouse(app, h, steps, y=None):
    y = h.height() / 2 if y is None else y; g = h.mapToGlobal(h.rect().topLeft()); L, N = Qt.MouseButton.LeftButton, Qt.MouseButton.NoButton
    seq = [(QEvent.Type.MouseButtonPress, 0, L, L)] + [(QEvent.Type.MouseMove, s, N, L) for s in steps] + [(QEvent.Type.MouseButtonRelease, (steps or [0])[-1], L, N)]
    for t, dx, b, bs in seq:
        q = QPointF(8 + dx, y); app.sendEvent(h, QMouseEvent(t, q, q + QPointF(g), b, bs, Qt.KeyboardModifier.NoModifier))
    app.processEvents()


def page(key, side="right"):
    pg = QWidget(); lay = QHBoxLayout(pg); lay.setContentsMargins(0, 0, 0, 0); p = CollapsiblePanel(QLabel("x"), 340, side, key)
    m = QWidget(); [lay.addWidget(w, 1 if w is m else 0) for w in ((m, p) if side == "right" else (p, m))]
    p._fx = PanelFit(pg, p); pg.resize(1200, 700); pg.show(); return pg, p


def test_drag_both_ways_and_remember(qapp):  # noqa: F811
    prefs.set("ui_panel_widths", {}); prefs.set("ui_panels", {}); prefs.set("ui_animations", False)
    for side, k in (("right", -1), ("left", 1)):
        pg, p = page("t542." + side, side); h = p._handle; assert h.cursor().shape() == Qt.CursorShape.SplitHCursor
        mouse(qapp, h, [k * 60, k * 150]); assert p.shown_width() == 490 and not p.is_collapsed()
        mouse(qapp, h, [-k * 100]); assert p.shown_width() == 390
        for y in (20, h.height() - 20):                                   # kéo ở đầu hoặc cuối vạch cũng được
            w = p.shown_width(); mouse(qapp, h, [k * 30], y); assert p.shown_width() == w + 30
        mouse(qapp, h, [-k * 3000]); assert p.shown_width() == p.DRAG_MIN
        mouse(qapp, h, [k * 120]); pg.close(); pg2, p2 = page("t542." + side, side); assert p2.shown_width() == p.DRAG_MIN + 120
        p2._handle.reset_requested.emit(); assert p2.shown_width() == 340 and p2.user_width() is None; pg2.close()


def test_missed_click_does_not_hide(qapp):  # noqa: F811
    pg, p = page("t542.click"); h = p._handle
    mouse(qapp, h, []); assert not p.is_collapsed()
    mouse(qapp, h, [], h.fold_rect().center().y()); assert p.is_collapsed()
    mouse(qapp, h, [], 30); assert not p.is_collapsed(), "đang ẩn thì bấm chỗ nào cũng mở"
    pg.close()


def test_splitter_and_scroll_when_cut(qapp):  # noqa: F811
    s = GripSplitter("t542", [3, 2]); [s.addWidget(QWidget()) for _ in range(2)]; s.resize(1000, 500); s.restore(); s.show(); qapp.processEvents()
    assert s.handle(1).width() >= 20; a = s.sizes()[0]; mouse(qapp, s.handle(1), [-90]); assert s.sizes()[0] < a - 60
    sa = QScrollArea(); sa.setWidgetResizable(True); sa.setHorizontalScrollBarPolicy(Qt.ScrollBarPolicy.ScrollBarAlwaysOff); c = QWidget(); c.setMinimumWidth(10)
    l = QHBoxLayout(c); b = QLabel(); b.setMinimumWidth(600); l.addWidget(b); sa.setWidget(c); c.setMinimumWidth(0)
    p = CollapsiblePanel(sa, 300, "right", ""); p.resize(330, 400); p.show()
    for _ in range(5): qapp.processEvents()
    assert sa.horizontalScrollBarPolicy() == Qt.ScrollBarPolicy.ScrollBarAsNeeded


def test_every_page_has_a_grip_and_conveyor_form_fits(qapp):  # noqa: F811
    from agv_hmi.ui.main_window import MainWindow
    from agv_hmi.ui.task_editor import TaskEditor
    prefs.set("ui_panel_widths", {})
    w = MainWindow(role="engineer"); w.resize(1280, 800); w.show()
    keys = {p._key for p in w.findChildren(CollapsiblePanel)}
    assert {"home.side", "settings.side", "nav.panel", "mapping.panel", "routes.list", "routes.status", "fleet.table", "fleet.detail"} <= keys
    te = TaskEditor(); te._add_task(); te._dock_cb.setChecked(True); te.resize(332, 900); te.show(); qapp.processEvents()
    assert te.minimumSizeHint().width() <= 340, te.minimumSizeHint().width()
    te.close(); w.close(); w.deleteLater(); te.deleteLater(); qapp.sendPostedEvents(None, QEvent.Type.DeferredDelete)
