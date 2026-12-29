"""acs_route_panel.py — khung "ĐỒ THỊ CHUNG ACS" trên tab Lộ trình của Navigation (4.19).

* Hiện phiên bản đồ thị ACS của map đang mở (đọc cache của cầu MQTT, dùng được khi mất ACS).
* Bật/tắt lớp nút + làn ACS trên map; bật/tắt bắt điểm mới vào nút ACS gần nhất (0,40 m).
* Nút "Đề xuất lộ trình lên ACS" (chỉ Kỹ sư) và dòng kết quả ACS trả về.
Không tự gửi gì: NavigationPage nối tín hiệu ``propose_clicked`` và dựng đề xuất (core/acs_graph.py).
"""
from __future__ import annotations

from PyQt6.QtCore import pyqtSignal
from PyQt6.QtWidgets import QCheckBox, QGroupBox, QLabel, QPushButton, QVBoxLayout

from agv_hmi.core import acs_graph as AG
from agv_hmi.ui.i18n import _S, tr


def _add(key, vi, en):
    from agv_hmi.ui.i18n_ko_426 import ACS_GRAPH_KO          # 4.26: tiếng Hàn
    _S.setdefault(key, {"vi": vi, "en": en, "ko": ACS_GRAPH_KO.get(key, en), "ja": en, "zh": en})


_add("acsg_group", "ĐỒ THỊ CHUNG ACS", "ACS SHARED GRAPH")
_add("acsg_no_map", "Bản đồ này chưa gửi lên ACS. Lưu lộ trình rồi bấm Gửi lên ACS.",
     "This map is not on ACS yet. Save the route, then press Send to ACS.")
_add("acsg_none", "ACS chưa có đồ thị cho map {} (chưa phát hành).", "ACS has no graph for map {} yet.")
_add("acsg_info", "Map {} · đồ thị v{} · {} nút, {} làn", "Map {} · graph v{} · {} nodes, {} lanes")
_add("acsg_show", "Hiện nút và làn ACS trên map", "Show ACS nodes and lanes")
_add("acsg_snap", "Bắt vào nút ACS (≤ 0,40 m)", "Snap to ACS nodes (≤ 0.40 m)")
_add("acsg_propose", "Đề xuất lộ trình lên ACS", "Propose route to ACS")
_add("acsg_sent", "Đã gửi đề xuất, chờ ACS…", "Proposal sent, waiting for ACS…")
_add("acsg_pending", "{} đề xuất đang chờ gửi (mất ACS)", "{} proposal(s) waiting (ACS offline)")


class AcsRoutePanel(QGroupBox):
    propose_clicked = pyqtSignal()
    overlay_changed = pyqtSignal(bool)

    def __init__(self, role: str = "operator", parent=None, graph_dir=None):
        super().__init__(tr("acsg_group"), parent)
        self._role = role
        self._graph_dir = graph_dir or AG.GRAPH_DIR
        self.map_id = ""
        self.graph = {"version": 0, "nodes": [], "edges": []}
        self._pending = 0
        lay = QVBoxLayout(self)
        lay.setSpacing(6)
        self._info = QLabel("")
        self._info.setObjectName("StatusLabel")
        self._info.setWordWrap(True)
        lay.addWidget(self._info)
        self._show = QCheckBox(tr("acsg_show"))
        self._show.setChecked(True)
        self._show.toggled.connect(self.overlay_changed.emit)
        lay.addWidget(self._show)
        self._snap = QCheckBox(tr("acsg_snap"))
        self._snap.setChecked(True)
        lay.addWidget(self._snap)
        self._btn = QPushButton(tr("acsg_propose"))
        self._btn.setObjectName("BtnPrimary")
        self._btn.setFixedHeight(30)
        self._btn.clicked.connect(self.propose_clicked.emit)
        self._btn.hide()                                       # 5.5.4: thay bằng nút Lưu và gửi lên ACS ngay trên khung này
        self._snap.setVisible(role == "engineer")
        lay.addWidget(self._btn)
        self._result = QLabel("")
        self._result.setObjectName("StatusLabel")
        self._result.setWordWrap(True)
        lay.addWidget(self._result)
        self._render()

    # ------------------------------------------------------------------ trạng thái
    def overlay_on(self) -> bool:
        return self._show.isChecked()

    def snap_on(self) -> bool:
        return self._role == "engineer" and self._snap.isChecked() and bool(self.graph["nodes"])

    def set_map(self, map_id: str) -> None:
        self.map_id = str(map_id or "")
        self.reload()

    def reload(self) -> None:
        self.graph = AG.load_map(self.map_id, self._graph_dir) if self.map_id else {"version": 0, "nodes": [], "edges": []}
        self._render()

    def on_graph_summary(self, summary: dict) -> None:
        self._pending = int(summary.get("pending_proposals", 0) or 0)
        self.reload()

    def on_ack(self, ack: dict) -> None:
        self._result.setText(AG.describe_ack(ack))

    def show_sent(self) -> None:
        self._result.setText(tr("acsg_sent"))

    def show_error(self, text: str) -> None:
        self._result.setText(text)

    def _render(self) -> None:
        if not self.map_id:
            self._info.setText(tr("acsg_no_map"))
        elif not self.graph["nodes"]:
            self._info.setText(tr("acsg_none", self.map_id))
        else:
            self._info.setText(tr("acsg_info", self.map_id, self.graph["version"], len(self.graph["nodes"]),
                                  len(self.graph["edges"])))
        if self._pending:
            self._info.setText(self._info.text() + "\n" + tr("acsg_pending", self._pending))
        self._btn.setEnabled(bool(self.map_id))

    def retranslate(self) -> None:
        self.setTitle(tr("acsg_group"))
        self._show.setText(tr("acsg_show"))
        self._snap.setText(tr("acsg_snap"))
        self._btn.setText(tr("acsg_propose"))
        self._render()
