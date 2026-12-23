import os

from PyQt6.QtWidgets import QWidget, QHBoxLayout, QLabel, QPushButton
from PyQt6.QtCore import Qt, QPoint, pyqtSignal
from PyQt6.QtGui import QMouseEvent, QPixmap

from agv_hmi.ui.i18n import tr
from agv_hmi.ui.language_selector import LanguageSelector
from agv_hmi.ui.nav_button import IconButton
from agv_hmi.ui.i18n import T  # 4.26: chuỗi tiếng Việt -> bản dịch theo câu gốc

from agv_hmi.core.brand import ICON as LOGO_PATH, icon_pixmap

CHIP_COLORS = {"ok": "#3FB950", "warn": "#E3B341", "bad": "#F85149", "off": "#8B949E", "info": "#58A6FF", "override": "#F0883E"}
SAFETY_CHIP = {"ok": "ok", "slow": "warn", "stop": "bad", "no_scan": "bad", "override": "override"}
CONN_COLORS = {"offline": "#F85149", "idle": "#E3B341", "online": "#3FB950"}


class TitleBar(QWidget):
    minimize_clicked = pyqtSignal()
    maximize_clicked = pyqtSignal()
    close_clicked = pyqtSignal()
    language_changed = pyqtSignal(str)
    estop_clicked = pyqtSignal()
    alarms_clicked = pyqtSignal()
    menu_clicked = pyqtSignal()
    focus_clicked = pyqtSignal()
    safety_chip_clicked = pyqtSignal()
    nav_chip_clicked = pyqtSignal()
    mission_chip_clicked = pyqtSignal()
    fleet_chip_clicked = pyqtSignal()
    battery_clicked = pyqtSignal()                           # 4.30
    plc_chip_clicked = pyqtSignal()                          # 4.29

    def __init__(self, parent=None):
        super().__init__(parent)
        self.setFixedHeight(48)
        self.setObjectName("TitleBar")
        self._drag_pos: QPoint | None = None
        self._main_win = parent
        self._connection_state = "offline"
        self._build()

    def _build(self):
        lay = QHBoxLayout(self)
        lay.setContentsMargins(14, 0, 10, 0)
        lay.setSpacing(8)

        self._menu_btn = IconButton("menu", 32)
        self._menu_btn.setToolTip(tr("tb_menu_tip"))
        self._menu_btn.clicked.connect(self.menu_clicked)
        lay.addWidget(self._menu_btn)

        self._logo = QLabel()
        self._logo.setFixedSize(38, 34)
        self._logo.setAlignment(Qt.AlignmentFlag.AlignCenter)
        self._logo.setStyleSheet("background:transparent;border:none;")
        self._set_logo()
        lay.addWidget(self._logo)

        self._name_lbl = QLabel(T("Thái Bình Dương AMRA"))
        self._name_lbl.setObjectName("TitleAppName")   # 4.26.1: màu theo giao diện (style_*.qss)
        self._name_lbl.setStyleSheet("font-size:13px;font-weight:700;background:transparent;")
        lay.addWidget(self._name_lbl)

        self._page_lbl = QLabel("")
        self._page_lbl.setStyleSheet("font-size:13px;color:#8B949E;background:transparent;")
        lay.addWidget(self._page_lbl)
        lay.addStretch()

        self._safety_chip = self._make_chip(self.safety_chip_clicked)
        self._nav_chip = self._make_chip(self.nav_chip_clicked)
        self._mission_chip = self._make_chip(self.mission_chip_clicked)
        self._fleet_chip = self._make_chip(self.fleet_chip_clicked)
        self._plc_chip = self._make_chip(self.plc_chip_clicked)
        self._plc_level = None
        self.set_plc_chip("off")
        self._fleet_state = ("info", "")
        for c in (self._safety_chip, self._nav_chip, self._mission_chip, self._fleet_chip, self._plc_chip):
            lay.addWidget(c)
        self._safety_state = None
        self._nav_state = None
        self._mission_state = ("idle", "")
        self.set_safety_chip(None)
        self.set_nav_chip(None)
        self.set_mission_chip("idle", "")
        self.set_fleet_chip("info", tr("chip_fleet_off"))

        sep0 = QLabel("|")
        sep0.setStyleSheet("color:#30363D;background:transparent;")
        lay.addWidget(sep0)

        self._conn_dot = QLabel("●")
        self._conn_dot.setStyleSheet("color:#F85149;font-size:10px;background:transparent;")
        self._conn_lbl = QLabel(tr("status_offline"))
        self._conn_lbl.setStyleSheet("font-size:11px;color:#F85149;background:transparent;")
        lay.addWidget(self._conn_dot)
        lay.addWidget(self._conn_lbl)

        sep1 = QLabel("|")
        sep1.setStyleSheet("color:#30363D;background:transparent;")
        lay.addWidget(sep1)

        self._bat_icon = QLabel("🔋")
        self._bat_icon.setStyleSheet("font-size:14px;background:transparent;")
        self._bat_lbl = QLabel("—%")
        self._bat_lbl.setStyleSheet("font-size:11px;color:#8B949E;background:transparent;")
        for w in (self._bat_icon, self._bat_lbl):
            w.setCursor(Qt.CursorShape.PointingHandCursor)
            w.mousePressEvent = lambda _e: self.battery_clicked.emit()
        lay.addWidget(self._bat_icon)
        lay.addWidget(self._bat_lbl)

        ros_chip = QLabel("ROS2 Jazzy")
        ros_chip.setObjectName("ChipNormal")
        lay.addWidget(ros_chip)

        sep2 = QLabel("|")
        sep2.setStyleSheet("color:#30363D;background:transparent;")
        lay.addWidget(sep2)

        self._focus_btn = IconButton("focus", 30)
        self._focus_btn.setToolTip(tr("tb_focus_tip"))
        self._focus_btn.clicked.connect(self.focus_clicked)
        lay.addWidget(self._focus_btn)

        self._alarm_btn = QPushButton("🔔")
        self._alarm_btn.setFixedHeight(30)
        self._alarm_btn.setCursor(Qt.CursorShape.PointingHandCursor)
        self._alarm_btn.clicked.connect(self.alarms_clicked)
        self._alarm_btn.setStyleSheet(
            "QPushButton{background:#21262D;color:#8B949E;border:none;border-radius:6px;padding:0 10px;}"
            "QPushButton:hover{background:#30363D;}"
        )
        lay.addWidget(self._alarm_btn)

        self._estop_btn = QPushButton(tr("estop_btn"))
        self._estop_btn.setFixedHeight(30)
        self._estop_btn.setToolTip(tr("estop_tip"))
        self._estop_btn.setCursor(Qt.CursorShape.PointingHandCursor)
        self._estop_btn.setStyleSheet(
            "QPushButton{background:#DA3633;color:white;font-weight:800;border:none;"
            "border-radius:6px;padding:0 14px;}QPushButton:hover{background:#F85149;}"
        )
        self._estop_btn.clicked.connect(self.estop_clicked)
        lay.addWidget(self._estop_btn)

        self._lang_selector = LanguageSelector(compact=True)
        self._lang_selector.language_changed.connect(self.language_changed)
        lay.addWidget(self._lang_selector)
        lay.addSpacing(8)

        self._win_btns = {}
        for kind, slot in (("min", self.minimize_clicked), ("max", self.maximize_clicked), ("close", self.close_clicked)):
            b = IconButton(kind, 32)
            b.clicked.connect(slot)
            self._win_btns[kind] = b
            lay.addWidget(b)

    def _make_chip(self, signal) -> QPushButton:
        b = QPushButton()
        b.setFixedHeight(26)
        b.setCursor(Qt.CursorShape.PointingHandCursor)
        b.clicked.connect(signal)
        return b

    @staticmethod
    def _chip_style(color: str) -> str:
        # 4.29: Qt đọc #RRGGBBAA thành #AARRGGBB (chip vàng hoá đỏ) -> dùng rgba() tường minh
        r, g, b = (int(color[i:i + 2], 16) for i in (1, 3, 5))
        c = lambda a: f"rgba({r},{g},{b},{a})"
        return (
            f"QPushButton{{background:{c(34)};color:{color};border:1px solid {c(102)};"
            f"border-radius:13px;padding:0 10px;font-size:11px;font-weight:700;}}"
            f"QPushButton:hover{{background:{c(68)};}}"
        )

    def set_safety_chip(self, state):
        self._safety_state = state
        kind = SAFETY_CHIP.get(state, "off")
        text = tr(f"sf_state_{state}") if state in SAFETY_CHIP else "—"
        self._safety_chip.setText(f"🛡 {text}")
        self._safety_chip.setToolTip(tr("chip_safety_tip"))
        self._safety_chip.setStyleSheet(self._chip_style(CHIP_COLORS[kind]))

    def set_nav_chip(self, ready):
        self._nav_state = ready
        kind, text = ("ok", tr("chip_nav_on")) if ready else (("off", tr("chip_nav_off")) if ready is False else ("off", "—"))
        self._nav_chip.setText(f"🧭 {text}")
        self._nav_chip.setToolTip(tr("chip_nav_tip"))
        self._nav_chip.setStyleSheet(self._chip_style(CHIP_COLORS[kind]))

    def set_mission_chip(self, kind: str, text: str):
        self._mission_state = (kind, text)
        color = {"idle": "off", "run": "ok", "wait": "warn", "pause": "warn", "stuck": "bad"}.get(kind, "off")
        icon = {"idle": "⏹", "run": "▶", "wait": "⏳", "pause": "⏸", "stuck": "⚠"}.get(kind, "⏹")
        self._mission_chip.setText(f"{icon} {text or tr('chip_mission_idle')}")
        self._mission_chip.setToolTip(tr("chip_mission_tip"))
        self._mission_chip.setStyleSheet(self._chip_style(CHIP_COLORS[color]))

    def set_fleet_chip(self, level: str, text: str):
        if (level, text) == self._fleet_state and self._fleet_chip.text():
            return
        self._fleet_state = (level, text)
        color = {"ok": "ok", "warn": "warn", "bad": "bad"}.get(level, "off")
        self._fleet_chip.setText(f"🛰 {text}")
        self._fleet_chip.setToolTip(tr("chip_fleet_tip"))
        self._fleet_chip.setStyleSheet(self._chip_style(CHIP_COLORS[color]))

    def set_plc_chip(self, level: str):
        """off | ok | warn | bad (core.plc_view.PlcView.level)"""
        if level == self._plc_level:
            return
        self._plc_level = level
        self._plc_chip.setText("PLC")
        self._plc_chip.setToolTip(T("Trạng thái PLC I/O — bấm để xem chi tiết"))
        self._plc_chip.setStyleSheet(self._chip_style(CHIP_COLORS[level]))

    def _set_logo(self):
        if os.path.exists(LOGO_PATH):
            pix = QPixmap(LOGO_PATH)
            if not pix.isNull():
                self._logo.setPixmap(icon_pixmap(34))
                return
        self._logo.setText("TBD")
        self._logo.setStyleSheet(
            "background:#185FA5;border-radius:7px;color:white;font-size:12px;font-weight:800;qproperty-alignment:AlignCenter;"
        )

    def set_maximized(self, on: bool):
        self._win_btns["max"].set_kind("restore" if on else "max")

    def set_focus_mode(self, on: bool):
        self._focus_btn.set_kind("focus_off" if on else "focus")
        self._focus_btn.setToolTip(tr("tb_focus_off_tip") if on else tr("tb_focus_tip"))

    def set_page_title(self, title: str):
        self._page_lbl.setText(f"  /  {title}" if title else "")

    def set_battery(self, pct: int, charging: bool = False):
        if pct < 0:
            self._bat_lbl.setText("—%")
            self._bat_icon.setText("🔋")
            self._bat_lbl.setStyleSheet("font-size:11px;color:#8B949E;background:transparent;")
            return
        self._bat_lbl.setText(f"{pct}%")
        color = "#3FB950" if pct > 60 else ("#E3B341" if pct > 20 else "#F85149")
        self._bat_icon.setText("⚡" if charging else "🔋" if pct > 60 else "🪫")
        self._bat_lbl.setStyleSheet(f"font-size:11px;color:{color};background:transparent;")

    def set_connection(self, state: str):
        self._connection_state = state
        color = CONN_COLORS.get(state, "#F85149")
        labels = {"offline": tr("status_offline"), "idle": tr("status_idle"), "online": tr("status_online")}
        self._conn_dot.setStyleSheet(f"color:{color};font-size:10px;background:transparent;")
        self._conn_lbl.setText(labels.get(state, state))
        self._conn_lbl.setStyleSheet(f"font-size:11px;color:{color};background:transparent;")

    _BADGE = {"info": "#79B8FF", "warn": "#E3B341", "error": "#FF7B72", "critical": "#FF4D4D"}

    def set_alarm_badge(self, count: int, worst):
        color = self._BADGE.get(worst, "#8B949E")
        self._alarm_btn.setText(f"🔔 {count}" if count else "🔔")
        self._alarm_btn.setStyleSheet(
            "QPushButton{background:#21262D;border:none;border-radius:6px;padding:0 10px;"
            f"color:{color};font-weight:{'800' if count else '400'};}}"
            "QPushButton:hover{background:#30363D;}"
        )

    def retranslate(self):
        self._menu_btn.setToolTip(tr("tb_menu_tip"))
        self._focus_btn.setToolTip(tr("tb_focus_tip"))
        self._estop_btn.setText(tr("estop_btn"))
        self._estop_btn.setToolTip(tr("estop_tip"))
        self._name_lbl.setText(T("Thái Bình Dương AMRA"))
        self.set_safety_chip(self._safety_state)
        self.set_nav_chip(self._nav_state)
        self.set_mission_chip(*self._mission_state)
        self._fleet_chip.setToolTip(tr("chip_fleet_tip"))
        self._plc_chip.setToolTip(T("Trạng thái PLC I/O — bấm để xem chi tiết"))
        self.set_connection(self._connection_state)
        self._lang_selector.retranslate()

    def mousePressEvent(self, e: QMouseEvent):
        if e.button() == Qt.MouseButton.LeftButton:
            self._drag_pos = e.globalPosition().toPoint() - self._main_win.frameGeometry().topLeft() if self._main_win else e.globalPosition().toPoint()

    def mouseMoveEvent(self, e: QMouseEvent):
        if self._drag_pos and e.buttons() == Qt.MouseButton.LeftButton and self._main_win:
            self._main_win.move(e.globalPosition().toPoint() - self._drag_pos)

    def mouseReleaseEvent(self, e: QMouseEvent):
        self._drag_pos = None

    def mouseDoubleClickEvent(self, e: QMouseEvent):
        self.maximize_clicked.emit()
