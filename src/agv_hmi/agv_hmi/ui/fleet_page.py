"""Fleet Monitor screen for viewing multiple AGVs + TBD AMRA factory lane graph & fixed routes A->B."""
from __future__ import annotations

import json
from pathlib import Path

from PyQt6.QtCore import Qt
from PyQt6.QtWidgets import QSizePolicy
from PyQt6.QtWidgets import (
    QAbstractItemView,
    QCheckBox,
    QComboBox,
    QFileDialog,
    QFrame,
    QGridLayout,
    QGroupBox,
    QHBoxLayout,
    QHeaderView,
    QLabel,
    QMessageBox,
    QPushButton,
    QScrollArea,
    QTableWidget,
    QTableWidgetItem,
    QVBoxLayout,
    QWidget,
)

from agv_hmi.ui.collapsible import CollapsiblePanel, PanelFit
from agv_hmi.ui.fleet_control import FleetControlPanel
from agv_hmi.ui.fleet_map_widget import FleetMapWidget
from agv_hmi.ui.i18n import tr
from agv_hmi.ui.v5.widgets import Btn
from agv_hmi.ui.map_share_dialog import MapShareDialog
from agv_hmi.ui.i18n import T  # 4.26: chuỗi tiếng Việt -> bản dịch theo câu gốc


class _MetricCard(QFrame):
    def __init__(self, title: str, value: str = "0"):
        super().__init__()
        self.setObjectName("Card")
        self.setStyleSheet("QFrame#Card{background:#161B22;border:1px solid #30363D;border-radius:10px;}")
        layout = QVBoxLayout(self)
        layout.setContentsMargins(12, 8, 12, 8)
        layout.setSpacing(2)
        self.title_label = QLabel(title)
        self.title_label.setStyleSheet("font-size:10px;color:#8B949E;background:transparent;")
        self.value_label = QLabel(value)
        self.value_label.setStyleSheet("font-size:20px;font-weight:700;color:#E6EDF3;background:transparent;")
        layout.addWidget(self.title_label)
        layout.addWidget(self.value_label)

    def set_title(self, text: str) -> None:
        self.title_label.setText(text)

    def set_value(self, value) -> None:
        self.value_label.setText(str(value))


class FleetPage(QWidget):
    """Fleet Monitor page với đồ thị làn ảo (Waypoint, Nút giao, Trạm giao, Trạm sạc) và xem lộ trình cố định."""

    def __init__(self):
        super().__init__()
        self._robots: list[dict] = []
        self._selected_robot_id = ""
        self._current_map_filter = ""
        self._snapshot_maps = []
        self._fleet_maps_root = Path.home() / ".agv_hmi" / "fleet_maps"

        self._build()
        self._refresh_map_combo()
        self._populate_route_combos()
        from agv_hmi.ui.v5.fit import fit
        fit(self); self._refresh_graph_ui(); self._share_btn.setSizePolicy(QSizePolicy.Policy.Preferred, QSizePolicy.Policy.Fixed)            # 5.0
        self._detail_panel.set_collapsed(True, animate=False, persist=False)     # mở khi chọn một xe

    def _build(self) -> None:
        outer = QVBoxLayout(self)
        outer.setContentsMargins(0, 0, 0, 0)
        outer.setSpacing(0)
        scroll = QScrollArea()
        scroll.setWidgetResizable(True)
        scroll.setFrameShape(QFrame.Shape.NoFrame)
        scroll.setHorizontalScrollBarPolicy(Qt.ScrollBarPolicy.ScrollBarAlwaysOff)
        inner = QWidget()
        scroll.setWidget(inner)
        outer.addWidget(scroll)

        root = QVBoxLayout(inner)
        root.setContentsMargins(18, 16, 18, 18)
        root.setSpacing(12)

        header = QHBoxLayout()
        self._title = QLabel(tr("fleet_title"))
        self._title.setStyleSheet("font-size:18px;font-weight:700;")
        header.addWidget(self._title)
        header.addStretch()

        self._share_btn = QPushButton(tr("ms_btn_share"))
        self._share_btn.clicked.connect(self._on_share_clicked)
        header.addWidget(self._share_btn)

        self._map_label = QLabel(tr("fleet_map_filter"))
        self._map_combo = QComboBox()
        self._map_combo.setMinimumWidth(150)
        self._map_combo.currentIndexChanged.connect(self._on_map_changed)
        header.addWidget(self._map_label)
        header.addWidget(self._map_combo)
        root.addLayout(header)

        self._control = FleetControlPanel()
        root.addWidget(self._control)
        self._control.server_active_changed.connect(lambda _on: self._update_share_btn())
        self._control.engineer_changed.connect(lambda _on: self._update_share_btn())
        self._update_share_btn()

        self._transport_status = QLabel(tr("fleet_waiting"))
        self._transport_status.setWordWrap(True)
        self._transport_status.setStyleSheet(
            "padding:7px 10px;border:1px solid #9E6A03;border-radius:6px;"
            "background:#2E2000;color:#E3B341;font-size:11px;"
        )
        root.addWidget(self._transport_status)

        metrics = QGridLayout()
        metrics.setSpacing(10)
        self._metric_total = _MetricCard(tr("fleet_total"))
        self._metric_online = _MetricCard(tr("fleet_online"))
        self._metric_moving = _MetricCard(tr("fleet_moving"))
        self._metric_errors = _MetricCard(tr("fleet_errors"))
        for col, card in enumerate((self._metric_total, self._metric_online, self._metric_moving, self._metric_errors)):
            metrics.addWidget(card, 0, col)
        root.addLayout(metrics)

        body = QHBoxLayout()
        body.setContentsMargins(0, 0, 0, 0)
        body.setSpacing(0)
        self._table_panel = CollapsiblePanel(self._build_table_panel(), 340, "left", "fleet.table")
        body.addWidget(self._table_panel)
        body.addWidget(self._build_map_panel(), 1)
        self._detail_panel = CollapsiblePanel(self._build_detail_panel(), 290, "right", "fleet.detail")
        body.addWidget(self._detail_panel)
        self._panel_fit = PanelFit(self, self._detail_panel, self._table_panel, middle=340, right_min=290)      # 5.4.2
        for w in (self._table_panel, self._detail_panel):
            w.setMinimumHeight(360)
        root.addLayout(body, 1)

    def _build_table_panel(self) -> QWidget:
        box = QGroupBox(tr("fleet_robot_list"))
        layout = QVBoxLayout(box)
        self._table = QTableWidget(0, 7)
        self._table.setSelectionBehavior(QAbstractItemView.SelectionBehavior.SelectRows)
        self._table.setSelectionMode(QAbstractItemView.SelectionMode.SingleSelection)
        self._table.setEditTriggers(QAbstractItemView.EditTrigger.NoEditTriggers)
        self._table.verticalHeader().setVisible(False)
        self._table.horizontalHeader().setSectionResizeMode(QHeaderView.ResizeMode.ResizeToContents)
        self._table.horizontalHeader().setStretchLastSection(True)
        self._table.itemSelectionChanged.connect(self._on_table_selection)
        layout.addWidget(self._table)
        return box

    def _build_map_panel(self) -> QWidget:
        box = QGroupBox(tr("fleet_shared_map"))
        layout = QVBoxLayout(box)
        layout.setSpacing(8)

        # 5.1.2: hàng 1 bật/tắt lớp vẽ; hàng 2 và 3 (xem thử đường đi) chỉ hiện khi có làn
        bar = QHBoxLayout(); bar.setSpacing(12)
        self._chk_graph = QCheckBox(T("Làn đường ACS")); self._chk_graph.setChecked(True)
        self._chk_graph.toggled.connect(lambda on: self._map_widget.set_show_graph_overlay(on))
        self._chk_robot_routes = QCheckBox(T("Đường xe đang chạy")); self._chk_robot_routes.setChecked(True)
        self._chk_robot_routes.toggled.connect(lambda on: self._map_widget.set_show_robot_routes(on))
        bar.addWidget(self._chk_graph); bar.addWidget(self._chk_robot_routes); bar.addStretch()
        btn_help = Btn(T("Làn là gì?"), "info", "flat", 42, 14); btn_help.clicked.connect(self._on_lane_help); bar.addWidget(btn_help)
        self._btn_drop = Btn(T("Bỏ tệp làn"), "x", "plain", 42, 14); self._btn_drop.clicked.connect(self._on_drop_graph); bar.addWidget(self._btn_drop)
        btn_load = Btn(T("Nạp tệp làn"), "folder", "plain", 42, 14); btn_load.setToolTip(T("Nạp file factory_map.json từ ACS"))
        btn_load.clicked.connect(self._on_load_graph_json); bar.addWidget(btn_load)
        layout.addLayout(bar)

        lbl_from, lbl_to, lbl_fix = QLabel(T("Xem thử đường từ")), QLabel(T("đến")), QLabel(T("Tuyến có sẵn"))
        self._rt_from, self._rt_to, self._rt_fixed = QComboBox(), QComboBox(), QComboBox()
        btn_draw = Btn(T("Vẽ"), "", "primary", 42, 14); btn_draw.clicked.connect(self._on_draw_route)
        btn_clear = Btn(T("Xóa"), "", "plain", 42, 14); btn_clear.clicked.connect(self._on_clear_route)
        r2 = QHBoxLayout(); r2.setSpacing(8)
        for w, k in ((lbl_from, 0), (self._rt_from, 1), (lbl_to, 0), (self._rt_to, 1), (btn_draw, 0), (btn_clear, 0)):
            r2.addWidget(w, k)
        layout.addLayout(r2)
        r3 = QHBoxLayout(); r3.setSpacing(8); r3.addWidget(lbl_fix); r3.addWidget(self._rt_fixed, 1); layout.addLayout(r3)
        for c in (self._rt_from, self._rt_to, self._rt_fixed):
            c.setMinimumWidth(90)
        self._rt_fixed.activated.connect(lambda i: self._on_select_fixed_route(self._rt_fixed.itemData(i)) if self._rt_fixed.itemData(i) else None)
        self._graph_ctrls = [self._chk_graph, lbl_from, self._rt_from, lbl_to, self._rt_to, btn_draw, btn_clear]
        self._fixed_ctrls = [lbl_fix, self._rt_fixed]
        self._route_info_lbl = QLabel(""); self._route_info_lbl.setWordWrap(True); layout.addWidget(self._route_info_lbl)
        self._graph_warn = QLabel(""); self._graph_warn.setWordWrap(True); self._graph_warn.hide()
        self._graph_warn.setStyleSheet("padding:7px 10px;border:1px solid #9E6A03;border-radius:6px;background:#2E2000;color:#E3B341;font-size:13px;")
        layout.addWidget(self._graph_warn)

        self._map_widget = FleetMapWidget()
        self._map_widget.robot_selected.connect(self._select_robot)
        self._map_widget.node_selected.connect(self._on_node_clicked)
        layout.addWidget(self._map_widget, 1)

        self._refresh_graph_ui()

        self._map_box = box
        return box

    def _refresh_graph_ui(self) -> None:
        """Hiện/ẩn phần xem thử theo dữ liệu làn thật; danh sách tuyến có sẵn lấy từ tệp; báo khi làn không khớp bản đồ."""
        has = self._map_widget.has_graph(); fixed = self._map_widget.get_fixed_routes() if has else []
        for w in self._graph_ctrls:
            w.setVisible(has)
        for w in self._fixed_ctrls:
            w.setVisible(bool(fixed))
        self._btn_drop.setVisible(self._map_widget.user_graph())
        self._rt_fixed.clear(); self._rt_fixed.addItem(T("Chọn một tuyến"), None)
        for fr in fixed:
            self._rt_fixed.addItem(str(fr.get("name") or fr.get("id")), fr)
        self._route_info_lbl.setText(T("Chọn điểm đi và điểm đến rồi bấm Vẽ. Đây chỉ là xem thử, xe không chạy.") if has else
                                     T("Chưa có đồ thị làn cho bản đồ này. Làn tự hiện sau khi ACS phát hành. Không có làn thì xe vẫn chạy lộ trình bình thường."))
        self._refresh_graph_warning()

    def _refresh_graph_warning(self) -> None:
        m = self._map_widget.graph_mismatch(); t = ""
        if m:
            t = T("Làn này không khớp bản đồ đang xem") + ": "
            why = ([T("tệp thuộc bản đồ {}", m["other"])] if m["other"] else []) + ([T("{} làn đi xuyên tường", m["walls"])] if m["walls"] else []) \
                + ([T("{} điểm nằm ngoài vùng trống", m["out"])] if m["out"] else [])
            t += ", ".join(why) + ". " + (T("Bấm Bỏ tệp làn để gỡ.") if self._map_widget.user_graph() else T("Sửa lại làn trên ACS rồi phát hành lại."))
        self._graph_warn.setText(t); self._graph_warn.setVisible(bool(t))

    def _on_drop_graph(self) -> None:
        self._map_widget.drop_user_graph(); self._populate_route_combos(); self._refresh_graph_ui()

    def _on_lane_help(self) -> None:
        QMessageBox.information(self, T("Làn đường ACS là gì?"), "\n\n".join((
            T("Làn là các đường vẽ sẵn trên bản đồ, giống vạch kẻ đường. ACS chỉ cho xe đi trên làn và khoá từng đoạn để hai xe không đâm nhau."),
            T("Làn được vẽ và phát hành trên ACS. Phát hành xong thì làn tự hiện ở đây, không cần nạp tệp."),
            T("Trang này chỉ để xem. Chọn hai điểm rồi bấm Vẽ để biết đường ngắn nhất và quãng đường. Muốn cho xe chạy thì vào Lộ trình hoặc giao việc trên ACS."),
            T("Chỉ có một xe và không dùng ACS thì không cần làn."))))

    def _names(self, ids: list) -> str:
        lb = {n["id"]: n["label"] for n in self._map_widget.get_graph_nodes()}
        return " → ".join(lb.get(i, i) for i in ids)

    def _populate_route_combos(self) -> None:
        nodes = self._map_widget.get_graph_nodes()
        self._rt_from.clear()
        self._rt_to.clear()
        for n in nodes:
            text = n["label"]
            self._rt_from.addItem(text, n["id"])
            self._rt_to.addItem(text, n["id"])
        i_from = self._rt_from.findData("ST_HOME_01")
        i_to = self._rt_to.findData("ST_DROP_01")
        if i_from >= 0:
            self._rt_from.setCurrentIndex(i_from)
        if i_to >= 0:
            self._rt_to.setCurrentIndex(i_to)

    def _on_draw_route(self) -> None:
        a = str(self._rt_from.currentData() or "")
        b = str(self._rt_to.currentData() or "")
        path = self._map_widget.shortest_path(a, b)
        if not path:
            self._route_info_lbl.setText(T("Không tìm thấy đường từ {} đến {}", a, b))
            return
        dist = self._map_widget.path_distance_m(path)
        self._map_widget.set_highlight_route(path)
        self._route_info_lbl.setText(T("Lộ trình ({:.1f} m): ", dist) + self._names(path))

    def _on_select_fixed_route(self, fr: dict) -> None:
        stops = [fr.get("from", ""), *(fr.get("via") or []), fr.get("to", "")]
        stops = [s for s in stops if s]
        full: list[str] = []
        for i in range(len(stops) - 1):
            seg = self._map_widget.shortest_path(stops[i], stops[i + 1])
            if not seg:
                self._route_info_lbl.setText(T("Không tìm thấy đường qua {} → {}", stops[i], stops[i+1]))
                return
            full = full + seg[1:] if full else seg
        dist = self._map_widget.path_distance_m(full)
        self._map_widget.set_highlight_route(full)
        self._route_info_lbl.setText(f"{fr.get('name', fr.get('id'))}, {dist:.1f} m: " + self._names(full))

    def _on_clear_route(self) -> None:
        self._map_widget.set_highlight_route([]); self._refresh_graph_ui()

    def _on_load_graph_json(self) -> None:
        path, _ = QFileDialog.getOpenFileName(
            self, T("Chọn file đồ thị bản đồ nhà máy (factory_map.json)"),
            str(Path.home() / "tbd_amra_platform" / "acs_server" / "acs_traffic_control"),
            "JSON (*.json)",
        )
        if not path:
            return
        if not self._map_widget.load_factory_graph(path):                 # 4.26.1: báo lỗi thay vì im lặng
            self._route_info_lbl.setText("❌ " + (self._map_widget.last_graph_error or T("Không nạp được {}", path)))
            return
        self._populate_route_combos()
        self._refresh_graph_ui()
        msg = T("Đã nạp đồ thị làn ảo từ {}", Path(path).name) + T(" ({} nút)", len(self._map_widget.get_graph_nodes()))
        mid = getattr(self._map_widget, "graph_map_id", "")
        k = self._map_combo.findData(mid) if mid else -1
        if k >= 0:                                                         # JSON có map_id -> hiện luôn ảnh map đó
            self._map_combo.setCurrentIndex(k)
        elif mid:
            msg += " · " + T("map {} chưa có trên máy này nên chỉ vẽ đồ thị (không có ảnh map).", mid)
        elif not self._current_map_filter:
            msg += " · " + T("File không ghi map_id: chọn map ở ô «Map» để vẽ đồ thị lên ảnh map.")
        self._route_info_lbl.setText(msg); self._refresh_graph_warning()

    def _on_node_clicked(self, node_id: str) -> None:
        idx = self._rt_to.findData(node_id)
        if idx >= 0:
            self._rt_to.setCurrentIndex(idx)
            self._on_draw_route()

    def _build_detail_panel(self) -> QWidget:
        box = QGroupBox(tr("fleet_robot_detail"))
        layout = QVBoxLayout(box)
        self._detail_labels: dict[str, QLabel] = {}
        for key in (
            "robot_id", "robot_name", "map_id", "map_sync", "position", "battery",
            "connection", "nav_state", "mission", "waypoint", "error", "last_seen",
        ):
            label = QLabel("—")
            label.setWordWrap(True)
            label.setStyleSheet("font-size:12px;")
            self._detail_labels[key] = label
            layout.addWidget(label)
        layout.addStretch()
        self._detail_box = box
        self._render_detail(None)
        return box

    def update_map_info(self, msg) -> None:
        self._map_widget.set_runtime_map_info(msg)

    def update_snapshot_json(self, payload: str) -> None:
        try:
            data = json.loads(payload or "{}")
            robots = data.get("robots", [])
            if not isinstance(robots, list):
                raise ValueError("snapshot field 'robots' is not a list")
        except Exception as exc:
            self._transport_status.setText(f"❌ Invalid /fleet/snapshot payload: {exc}")
            self._transport_status.setStyleSheet(
                "padding:7px 10px;border:1px solid #8B0000;border-radius:6px;"
                "background:#3D1515;color:#F85149;font-size:11px;"
            )
            return

        self._robots = [r for r in robots if isinstance(r, dict)]
        self._control.set_snapshot(self._robots)
        if isinstance(data.get("traffic"), dict) and data["traffic"].get("nodes"):
            self._map_widget.set_factory_graph(data["traffic"], source="acs_snapshot")
            self._map_widget.set_node_locks(data["traffic"].get("locks") or {})

        snapshot_maps = data.get("maps", [])
        self._snapshot_maps = snapshot_maps if isinstance(snapshot_maps, (list, tuple, set, dict)) else []

        if self._robots:
            self._transport_status.setText(f"✅ /fleet/snapshot connected — {len(self._robots)} AGV received")
            self._transport_status.setStyleSheet(
                "padding:7px 10px;border:1px solid #2EA043;border-radius:6px;"
                "background:#1B3629;color:#3FB950;font-size:11px;"
            )
        else:
            self._transport_status.setText(T("⚠ /fleet/snapshot connected, chưa phát hiện AGV nào."))
            self._transport_status.setStyleSheet(
                "padding:7px 10px;border:1px solid #9E6A03;border-radius:6px;"
                "background:#2E2000;color:#E3B341;font-size:11px;"
            )

        summary = data.get("summary", {}) if isinstance(data.get("summary"), dict) else {}
        self._metric_total.set_value(summary.get("total", len(self._robots)))
        self._metric_online.set_value(summary.get("online", 0))
        self._metric_moving.set_value(summary.get("moving", 0))
        self._metric_errors.set_value(summary.get("errors", 0))
        self._refresh_map_combo()
        self._refresh_view()

    def _discover_local_map_ids(self) -> set[str]:
        map_ids: set[str] = set()
        try:
            if self._fleet_maps_root.exists():
                for child in self._fleet_maps_root.iterdir():
                    if child.is_dir() and child.name.strip() and (child / "active.yaml").is_file():
                        map_ids.add(child.name.strip())
        except Exception:
            pass
        return map_ids

    def _discover_registry_map_ids(self) -> set[str]:
        map_ids: set[str] = set()
        reg = self._fleet_maps_root / "registry.json"
        if not reg.is_file():
            return map_ids
        try:
            data = json.loads(reg.read_text(encoding="utf-8"))
            maps = data.get("maps", data)
            if isinstance(maps, dict):
                for k, v in maps.items():
                    if str(k or "").strip() and k != "maps":
                        map_ids.add(str(k).strip())
                    if isinstance(v, dict) and str(v.get("map_id", "")).strip():
                        map_ids.add(str(v["map_id"]).strip())
            elif isinstance(maps, list):
                for item in maps:
                    mid = item.strip() if isinstance(item, str) else str((item or {}).get("map_id") or (item or {}).get("id") or "").strip()
                    if mid:
                        map_ids.add(mid)
        except Exception:
            pass
        return map_ids

    def _snapshot_map_ids(self) -> set[str]:
        map_ids: set[str] = set()
        maps = self._snapshot_maps
        if isinstance(maps, dict):
            for k, v in maps.items():
                if str(k or "").strip():
                    map_ids.add(str(k).strip())
                if isinstance(v, dict) and str(v.get("map_id") or v.get("id") or "").strip():
                    map_ids.add(str(v.get("map_id") or v.get("id")).strip())
        elif isinstance(maps, (list, tuple, set)):
            for item in maps:
                mid = item.strip() if isinstance(item, str) else str((item or {}).get("map_id") or (item or {}).get("id") or "").strip()
                if mid:
                    map_ids.add(mid)
        return map_ids

    def _robot_map_ids(self) -> set[str]:
        return {str(r.get("map_id", "")).strip() for r in self._robots if str(r.get("map_id", "")).strip()}

    def _all_known_map_ids(self) -> list[str]:
        ids: set[str] = set()
        ids.update(self._discover_local_map_ids())
        ids.update(self._discover_registry_map_ids())
        ids.update(self._snapshot_map_ids())
        ids.update(self._robot_map_ids())
        return sorted(ids)

    def _refresh_map_combo(self) -> None:
        maps = self._all_known_map_ids()
        current = self._current_map_filter
        self._map_combo.blockSignals(True)
        try:
            self._map_combo.clear()
            self._map_combo.addItem(tr("fleet_all_maps"), "")
            for mid in maps:
                self._map_combo.addItem(mid, mid)
            target = self._map_combo.findData(current)
            if target >= 0:
                idx = target
            elif not current and len(maps) == 1:
                idx = self._map_combo.findData(maps[0])
            else:
                idx = 0
            self._map_combo.setCurrentIndex(max(0, idx))
        finally:
            self._map_combo.blockSignals(False)
        self._current_map_filter = str(self._map_combo.currentData() or "")

    def refresh_registered_maps(self) -> None:
        self._refresh_map_combo()
        self._refresh_view()

    def _filtered_robots(self) -> list[dict]:
        if not self._current_map_filter:
            return list(self._robots)
        return [r for r in self._robots if str(r.get("map_id", "")).strip() == self._current_map_filter]

    def _refresh_view(self) -> None:
        robots = self._filtered_robots()
        self._refresh_table(robots)
        shown = self._current_map_filter
        if not shown:                                       # 4.26.1: "tất cả map" mà mọi xe cùng 1 map -> hiện map đó
            used = {str(r.get("map_id", "")).strip() for r in robots} - {""}
            if len(used) == 1:
                shown = used.pop()
        self._map_widget.set_map_id(shown); self._map_widget.refresh_acs_graph()
        key = self._map_widget.graph_key()                   # 5.1.2: đồ thị ACS vừa tới hoặc đổi bản đồ thì cập nhật cả cụm nút
        if key != getattr(self, "_graph_key", None):
            self._graph_key = key; self._populate_route_combos(); self._refresh_graph_ui()
        self._map_widget.set_robots(robots)
        selected = next((r for r in robots if r.get("robot_id") == self._selected_robot_id), None)
        if selected is None and robots:
            selected = robots[0]
            self._selected_robot_id = str(selected.get("robot_id", ""))
        if selected is None:
            self._selected_robot_id = ""
        self._map_widget.set_selected_robot(self._selected_robot_id)
        self._render_detail(selected)

    def _refresh_table(self, robots: list[dict]) -> None:
        headers = [
            tr("fleet_col_robot"), tr("fleet_col_status"), tr("fleet_col_map"),
            tr("fleet_col_battery"), tr("fleet_col_mission"), tr("fleet_col_waypoint"), tr("fleet_col_error"),
        ]
        self._table.setHorizontalHeaderLabels(headers)
        self._table.setRowCount(len(robots))
        selected_row = -1
        for row, robot in enumerate(robots):
            health = str(robot.get("fleet_health", "online"))
            conn = str(robot.get("connection", "online"))
            status = health if health != "online" else conn
            try:
                bat = int(robot.get("battery_percent", -1))
            except (TypeError, ValueError):
                bat = -1
            wp_cur = int(robot.get("waypoint_current", 0) or 0)
            wp_tot = int(robot.get("waypoint_total", 0) or 0)
            mid = str(robot.get("map_id", "")).strip()
            mver = int(robot.get("map_version", 1) or 1)
            values = [
                str(robot.get("robot_id", "—")), status, f"{mid} v{mver}" if mid else "—",
                "—" if bat < 0 else f"{bat}%",
                str(robot.get("route_name") or robot.get("mission_id") or "—"),
                self._wp_progress_text(robot, wp_cur, wp_tot),
                str(robot.get("error_message") or robot.get("error_level", "ok")),
            ]
            for col, val in enumerate(values):
                item = QTableWidgetItem(val)
                if col in {2, 3, 5}:
                    item.setTextAlignment(Qt.AlignmentFlag.AlignCenter)
                self._table.setItem(row, col, item)
            if values[0] == self._selected_robot_id:
                selected_row = row
        if selected_row >= 0:
            self._table.selectRow(selected_row)

    def _on_map_changed(self) -> None:
        self._current_map_filter = str(self._map_combo.currentData() or "")
        self._refresh_view()

    def _on_table_selection(self) -> None:
        row = self._table.currentRow()
        if row >= 0 and self._table.item(row, 0):
            self._select_robot(self._table.item(row, 0).text())

    def _select_robot(self, robot_id: str) -> None:
        self._selected_robot_id = str(robot_id or "")
        self._map_widget.set_selected_robot(self._selected_robot_id)
        robot = next((r for r in self._filtered_robots() if r.get("robot_id") == self._selected_robot_id), None)
        self._render_detail(robot)
        if robot is not None and self._detail_panel.is_collapsed():
            self._detail_panel.set_collapsed(False, persist=False)

    def _render_detail(self, robot: dict | None) -> None:
        if not robot:
            for lbl in self._detail_labels.values():
                lbl.setText("—")
            return
        try:
            bat = int(robot.get("battery_percent", -1) or -1)
        except (TypeError, ValueError):
            bat = -1
        wp_cur = int(robot.get("waypoint_current", 0) or 0)
        wp_tot = int(robot.get("waypoint_total", 0) or 0)
        mid = str(robot.get("map_id", "")).strip()
        mver = int(robot.get("map_version", 1) or 1)
        values = {
            "robot_id": f"{tr('fleet_detail_id')}: {robot.get('robot_id', '—')}",
            "robot_name": f"{tr('fleet_detail_name')}: {robot.get('robot_name', '—')}",
            "map_id": f"{tr('fleet_detail_map')}: {f'{mid} v{mver}' if mid else '—'}",
            "map_sync": tr("fleet_d_mapsync", self._map_sync_text(robot)),
            "position": f"{tr('fleet_detail_position')}: X {float(robot.get('x', 0.0)):.2f}, Y {float(robot.get('y', 0.0)):.2f}",
            "battery": f"{tr('fleet_detail_battery')}: {'—' if bat < 0 else str(bat) + '%'}",
            "connection": f"{tr('fleet_detail_connection')}: {robot.get('fleet_health', robot.get('connection', '—'))}",
            "nav_state": f"{tr('fleet_detail_nav')}: {robot.get('nav_state', '—')}",
            "mission": f"{tr('fleet_detail_mission')}: {robot.get('route_name') or robot.get('mission_id') or '—'}",
            "waypoint": f"{tr('fleet_detail_waypoint')}: {self._wp_progress_text(robot, wp_cur, wp_tot)}",
            "error": f"{tr('fleet_detail_error')}: {robot.get('error_message') or robot.get('error_level', 'ok')}",
            "last_seen": f"{tr('fleet_detail_last_seen')}: {float(robot.get('last_seen_sec', 0.0)):.1f}s",
        }
        for key, text in values.items():
            self._detail_labels[key].setText(text)

    @staticmethod
    def _wp_progress_text(robot: dict, wp_cur: int, wp_tot: int) -> str:
        """'2/5 · Kho B' — tên điểm đang đi tới (nếu robot gửi route_path), không có thì chỉ '2/5'."""
        if not wp_tot:
            return "—"
        text = f"{wp_cur}/{wp_tot}"
        path = robot.get("route_path")
        if isinstance(path, (list, tuple)) and 1 <= wp_cur <= len(path):
            pt = path[wp_cur - 1]
            name = str(pt[3]).strip() if isinstance(pt, (list, tuple)) and len(pt) > 3 and pt[3] else ""
            if name:
                text += f" · {name}"
        return text

    @staticmethod
    def _map_sync_text(robot: dict) -> str:
        st = str(robot.get("map_sync_state") or "")
        if st == "synced":
            return tr("ms_state_synced")
        if st == "downloading":
            try:
                pct = int(robot.get("map_sync_percent", 0) or 0)
            except (TypeError, ValueError):
                pct = 0
            return tr("ms_state_downloading", pct)
        if st == "error":
            return tr("ms_state_error")
        return tr("ms_state_none")

    def _update_share_btn(self) -> None:
        eng, srv = self._control.engineer, self._control.server_active()
        self._share_btn.setEnabled(eng and srv)
        self._share_btn.setToolTip(
            tr("ms_btn_tip_ok") if eng and srv else (tr("ms_btn_tip_role") if not eng else tr("ms_btn_tip_server"))
        )

    def _on_share_clicked(self) -> None:
        MapShareDialog(lambda: list(self._robots), parent=self).exec()
        self.refresh_registered_maps()

    @property
    def control(self) -> FleetControlPanel:
        return self._control

    def retranslate(self) -> None:
        self._control.retranslate()
        self._share_btn.setText(tr("ms_btn_share"))
        self._update_share_btn()
        self._title.setText(tr("fleet_title"))
        self._map_label.setText(tr("fleet_map_filter"))
        self._metric_total.set_title(tr("fleet_total"))
        self._metric_online.set_title(tr("fleet_online"))
        self._metric_moving.set_title(tr("fleet_moving"))
        self._metric_errors.set_title(tr("fleet_errors"))
        self._map_box.setTitle(tr("fleet_shared_map"))
        self._detail_box.setTitle(tr("fleet_robot_detail"))
        self._refresh_map_combo()
        self._refresh_view()
