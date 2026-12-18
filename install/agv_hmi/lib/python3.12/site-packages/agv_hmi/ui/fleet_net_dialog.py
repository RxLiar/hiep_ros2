"""fleet_net_dialog.py - "Check network" window of the Fleet control panel.

The checks (core/net_diag.py) run in a worker thread because discovery probes take 10-20 seconds.
"""
from __future__ import annotations

from PyQt6.QtCore import QThread, pyqtSignal
from PyQt6.QtWidgets import QDialog, QHBoxLayout, QLabel, QPlainTextEdit, QPushButton, QVBoxLayout

from agv_hmi.core import fleet_config as FC
from agv_hmi.core import net_diag
from agv_hmi.ui.i18n import tr

_ICON = {"ok": "✅", "warn": "⚠️", "bad": "❌", "info": "•"}
_ALIVE: set = set()          # a worker must outlive its dialog: destroying a running QThread would crash the HMI


class _Worker(QThread):
    done = pyqtSignal(list)

    def __init__(self, cfg: FC.FleetConfig, server_here: bool, parent=None):
        super().__init__(parent)
        self._cfg, self._server_here = cfg, server_here

    def run(self):
        try:
            result = net_diag.diagnose(self._cfg, server_here=self._server_here)
        except Exception as exc:  # the dialog must always end with a readable message
            result = [("bad", "nd_error", (str(exc),))]
        self.done.emit(result)


def render(findings: list) -> str:
    """Findings -> plain text (one line per finding, icon by level)."""
    lines = []
    for level, key, args in findings:
        text = tr(key, *args).lstrip("✔✘⚠ ")
        lines.append(f"{_ICON.get(level, '•')} {text}")
    return "\n\n".join(lines)


class NetCheckDialog(QDialog):
    def __init__(self, cfg: FC.FleetConfig, server_here: bool = False, parent=None):
        super().__init__(parent)
        self._cfg, self._server_here = cfg, server_here
        self.setWindowTitle(tr("nd_title"))
        self.resize(760, 520)
        lay = QVBoxLayout(self)
        self._status = QLabel()
        self._status.setWordWrap(True)
        lay.addWidget(self._status)
        self._out = QPlainTextEdit()
        self._out.setReadOnly(True)
        lay.addWidget(self._out, 1)
        row = QHBoxLayout()
        row.addStretch(1)
        self._again = QPushButton(tr("nd_rerun"))
        self._again.clicked.connect(self._start)
        close = QPushButton(tr("nd_close"))
        close.clicked.connect(self.accept)
        row.addWidget(self._again)
        row.addWidget(close)
        lay.addLayout(row)
        self._worker: _Worker | None = None
        self._start()

    def _start(self) -> None:
        if self._worker is not None and self._worker.isRunning():
            return
        self._again.setEnabled(False)
        self._out.clear()
        self._status.setText(tr("nd_running", self._cfg.fleet_domain))
        self._worker = _Worker(self._cfg, self._server_here)
        _ALIVE.add(self._worker)
        self._worker.done.connect(self._finished)
        self._worker.finished.connect(lambda w=self._worker: _ALIVE.discard(w))
        self._worker.start()

    def _finished(self, findings: list) -> None:
        self._status.setText("")
        self._out.setPlainText(render(findings))
        self._again.setEnabled(True)
