"""map_share_dialog.py - "Share map" window of the Fleet monitor (used on the Fleet Server computer).

The operator picks a map, an AGV code, the update date and a description; the map gets the id
``<AGV CODE>_<YYYYMMDD>_<DESCRIPTION>`` and is stored in ``~/.agv_hmi/fleet_maps``. The Fleet Server node
publishes it and every Fleet Agent installs it automatically.
"""
from __future__ import annotations

from pathlib import Path
from typing import Callable

from PyQt6.QtCore import QDate, Qt, QTimer
from PyQt6.QtWidgets import (
    QComboBox,
    QDateEdit,
    QDialog,
    QFileDialog,
    QFormLayout,
    QGroupBox,
    QHBoxLayout,
    QHeaderView,
    QLabel,
    QLineEdit,
    QMessageBox,
    QPushButton,
    QTableWidget,
    QTableWidgetItem,
    QVBoxLayout,
)

from agv_hmi.fleet.map_registry import HmiFleetMapRegistry, _map_fingerprint
from agv_hmi.ui.i18n import tr

MAX_DESCRIPTION = 60


def received_count(map_id: str, robots: list[dict]) -> tuple[int, int]:
    """(robots that report this map as installed, robots known to the fleet)."""
    known = [r for r in robots if isinstance(r, dict)]
    have = sum(1 for r in known if map_id in (r.get("shared_maps") or []))
    return have, len(known)


def received_split(map_id: str, robots: list[dict]) -> tuple[list[str], list[str]]:
    """(robot ids that have the map, robot ids that do not)."""
    have, missing = [], []
    for robot in robots:
        if not isinstance(robot, dict):
            continue
        name = str(robot.get("robot_id", "?"))
        (have if map_id in (robot.get("shared_maps") or []) else missing).append(name)
    return have, missing


class MapShareDialog(QDialog):
    def __init__(
        self,
        robots_provider: Callable[[], list[dict]],
        default_agv: str = "",
        registry: HmiFleetMapRegistry | None = None,
        parent=None,
    ):
        super().__init__(parent)
        self._robots = robots_provider
        self._registry = registry or HmiFleetMapRegistry()
        self._extra_yaml: dict[str, str] = {}
        self._fp_cache: dict[tuple[str, float], str] = {}
        self.setWindowTitle(tr("ms_title"))
        self.resize(820, 640)
        lay = QVBoxLayout(self)

        note = QLabel(tr("ms_note"))
        note.setWordWrap(True)
        lay.addWidget(note)

        box = QGroupBox(tr("ms_group_new"))
        form = QFormLayout(box)
        src_row = QHBoxLayout()
        self._source = QComboBox()
        self._source.setMinimumWidth(320)
        self._browse = QPushButton(tr("ms_browse"))
        self._browse.clicked.connect(self._on_browse)
        src_row.addWidget(self._source, 1)
        src_row.addWidget(self._browse)
        form.addRow(tr("ms_source"), src_row)

        self._agv = QComboBox()
        self._agv.setEditable(True)
        ids = sorted({str(r.get("robot_id", "")) for r in self._robots() if r.get("robot_id")})
        if default_agv and default_agv not in ids:
            ids.insert(0, default_agv)
        self._agv.addItems(ids)
        if default_agv:
            self._agv.setCurrentText(default_agv)
        form.addRow(tr("ms_agv"), self._agv)

        self._date = QDateEdit(QDate.currentDate())
        self._date.setCalendarPopup(True)
        self._date.setDisplayFormat("yyyy-MM-dd")
        form.addRow(tr("ms_date"), self._date)

        self._desc = QLineEdit()
        self._desc.setMaxLength(MAX_DESCRIPTION)
        self._desc.setPlaceholderText(tr("ms_desc_ph"))
        form.addRow(tr("ms_desc"), self._desc)

        self._preview = QLabel()
        self._preview.setWordWrap(True)
        self._preview.setTextInteractionFlags(Qt.TextInteractionFlag.TextSelectableByMouse)
        self._preview.setStyleSheet("font-family:monospace;font-weight:600;")
        form.addRow(tr("ms_id_label"), self._preview)
        self._dup = QLabel()
        self._dup.setWordWrap(True)
        self._dup.setVisible(False)
        form.addRow("", self._dup)
        rule = QLabel(tr("ms_id_rule"))
        rule.setStyleSheet("font-size:11px;")
        form.addRow("", rule)
        lay.addWidget(box)

        self._share = QPushButton(tr("ms_do"))
        self._share.setFixedHeight(36)
        self._share.clicked.connect(self._on_share)
        lay.addWidget(self._share)

        self._list_box = QGroupBox(tr("ms_group_list"))
        lb = QVBoxLayout(self._list_box)
        self._table = QTableWidget(0, 5)
        self._table.setHorizontalHeaderLabels(
            [tr("ms_col_id"), tr("ms_col_src"), tr("ms_col_date"), tr("ms_col_desc"), tr("ms_col_recv")])
        self._table.setEditTriggers(QTableWidget.EditTrigger.NoEditTriggers)
        self._table.setSelectionBehavior(QTableWidget.SelectionBehavior.SelectRows)
        self._table.verticalHeader().setVisible(False)
        header = self._table.horizontalHeader()
        header.setSectionResizeMode(0, QHeaderView.ResizeMode.ResizeToContents)
        header.setSectionResizeMode(1, QHeaderView.ResizeMode.ResizeToContents)
        header.setSectionResizeMode(2, QHeaderView.ResizeMode.ResizeToContents)
        header.setSectionResizeMode(3, QHeaderView.ResizeMode.Stretch)
        header.setSectionResizeMode(4, QHeaderView.ResizeMode.ResizeToContents)
        lb.addWidget(self._table)
        self._empty = QLabel(tr("ms_empty"))
        lb.addWidget(self._empty)
        lay.addWidget(self._list_box, 1)

        close = QPushButton(tr("nd_close"))
        close.clicked.connect(self.accept)
        row = QHBoxLayout()
        row.addStretch(1)
        row.addWidget(close)
        lay.addLayout(row)

        self._registry.backfill_library_copies()
        self._fill_sources()
        for signal in (self._agv.currentTextChanged, self._desc.textChanged, self._date.dateChanged,
                       self._source.currentIndexChanged):
            signal.connect(lambda *_: self._update_preview())
        self._timer = QTimer(self)
        self._timer.timeout.connect(self._fill_list)
        self._timer.start(2000)
        self._update_preview()
        self._fill_list()

    # -- source maps -----------------------------------------------------------------------------
    def _library_files(self) -> list[Path]:
        """``*.yaml`` of the HMI map library (the names the operator knows), newest first."""
        try:
            files = [p for p in self._registry.library_dir.glob("*.yaml") if p.is_file()]
        except OSError:
            return []
        return sorted(files, key=lambda p: p.stat().st_mtime, reverse=True)

    def _fill_sources(self, select: str = "") -> None:
        self._source.blockSignals(True)
        self._source.clear()
        links = self._registry.library_links()
        seen: set[str] = set()
        for path in self._library_files():
            seen.add(str(path.resolve()))
            link = links.get(str(path.resolve()))
            tag = f"   {tr('ms_src_fleet_tag')} {link['map_id']}" if link else ""
            self._source.addItem(f"{path.name}{tag}", str(path))
        for record in self._registry.list_maps():           # registered maps whose library file is gone
            map_id = str(record.get("map_id", ""))
            if str(Path(str(record.get("source_yaml") or "-")).resolve()) in seen \
                    or str(Path(str(record.get("library_yaml") or "-")).resolve()) in seen:
                continue
            yaml_path = str(record.get("active_yaml") or self._registry.root / map_id / "active.yaml")
            label = f"{map_id} — {record.get('description') or record.get('name') or ''}".rstrip(" —")
            self._source.addItem(label, yaml_path)
        for yaml_path in self._extra_yaml.values():
            self._source.addItem(f"(file) {yaml_path}", yaml_path)
        if select:
            index = self._source.findData(select)
            if index >= 0:
                self._source.setCurrentIndex(index)
        self._source.blockSignals(False)

    def _on_browse(self) -> None:
        path, _ = QFileDialog.getOpenFileName(self, tr("ms_browse_title"), "", "Map YAML (*.yaml *.yml)")
        if not path:
            return
        self._extra_yaml[path] = path
        self._fill_sources(select=path)
        self._update_preview()

    # -- preview / validation ---------------------------------------------------------------------
    def _existing_ids(self) -> set[str]:
        return {str(r.get("map_id", "")) for r in self._registry.list_maps()}

    def _compute_id(self) -> tuple[str, str]:
        """(map id, error text). Exactly one of them is empty."""
        try:
            from agv_fleet import map_share
        except ImportError as exc:
            return "", tr("ms_err", f"agv_fleet: {exc}")
        if self._source.count() == 0:
            return "", tr("ms_no_maps")
        try:
            desc = map_share.clean_description(self._desc.text())
            return map_share.make_map_id(
                self._agv.currentText(), self._date.date().toPyDate(), desc, self._existing_ids()), ""
        except ValueError as exc:
            return "", f"⚠ {exc}"

    def _source_checksum(self) -> str:
        path = str(self._source.currentData() or "")
        if not path:
            return ""
        try:
            key = (path, Path(path).stat().st_mtime)
            if key not in self._fp_cache:
                self._fp_cache[key] = _map_fingerprint(Path(path))[0]
            return self._fp_cache[key]
        except (OSError, ValueError):
            return ""

    def _update_preview(self) -> None:
        map_id, error = self._compute_id()
        self._preview.setText(map_id or error)
        self._share.setEnabled(bool(map_id) and bool(self._source.currentData()))
        duplicate = self._registry.find_shared_by_checksum(self._source_checksum()) if self._source_checksum() else None
        self._dup.setText(tr("ms_dup", duplicate["map_id"]) if duplicate else "")
        self._dup.setVisible(bool(duplicate))

    # -- sharing ----------------------------------------------------------------------------------
    def _on_share(self) -> None:
        map_id, error = self._compute_id()
        if not map_id:
            return
        source_yaml = self._source.currentData()
        answer = QMessageBox.question(self, tr("ms_confirm_title"), tr("ms_confirm", map_id))
        if answer != QMessageBox.StandardButton.Yes:
            return
        try:
            record = self._registry.register_shared_map(
                source_yaml, self._agv.currentText(), self._date.date().toPyDate(),
                self._desc.text())
        except Exception as exc:
            QMessageBox.warning(self, tr("ms_title"), tr("ms_err", exc))
            return
        QMessageBox.information(
            self, tr("ms_title"),
            tr("ms_done_lib", record["map_id"], record.get("library_yaml", "—"), record.get("source_name") or "—"))
        self._desc.clear()
        self._fill_sources(select=source_yaml)          # keep the same source selected (not the new copy)
        self._update_preview()
        self._fill_list()

    def _fill_list(self) -> None:
        robots = self._robots()
        mine = [r for r in self._registry.list_maps() if r.get("shared") and r.get("origin") != "fleet"]
        mine.sort(key=lambda r: float(r.get("shared_at", 0.0) or 0.0), reverse=True)
        self._table.setRowCount(len(mine))
        for row, record in enumerate(mine):
            map_id = str(record["map_id"])
            have, total = received_count(map_id, robots)
            got, missing = received_split(map_id, robots)
            cells = (map_id, str(record.get("source_name") or "—"), str(record.get("map_date", "")),
                     str(record.get("description", "")), f"{have}/{total}" if total else "—")
            for col, text in enumerate(cells):
                item = QTableWidgetItem(text)
                if col == 4 and total:
                    item.setToolTip(tr("ms_recv_tip", ", ".join(got) or tr("ms_none"), ", ".join(missing) or tr("ms_none")))
                self._table.setItem(row, col, item)
        self._empty.setVisible(not mine)
        self._table.setVisible(bool(mine))
