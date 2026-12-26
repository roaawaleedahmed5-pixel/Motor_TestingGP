"""Read-only bus discovery and offline synchronization profile preview."""
from PySide6.QtCore import Signal
from PySide6.QtWidgets import (
    QWidget, QVBoxLayout, QHBoxLayout, QLabel, QPushButton, QTableWidget,
    QTableWidgetItem, QCheckBox, QSpinBox, QHeaderView, QAbstractItemView,
)
from ...motor_config import MOTOR_CONFIG
from .service import SyncProfile


class SyncTestingView(QWidget):
    scan_requested = Signal()

    def __init__(self):
        super().__init__()
        layout = QVBoxLayout(self)
        self.scan = QPushButton("Scan motors")
        self.scan.clicked.connect(self.scan_requested.emit)
        self.scan.setEnabled(False)
        layout.addWidget(self.scan)
        self.status = QLabel("Connect to scan the bus. Profile preview is offline; no group motion is enabled.")
        self.status.setWordWrap(True)
        layout.addWidget(self.status)
        self.table = QTableWidget(0, 5)
        self.table.setHorizontalHeaderLabels(["Select", "Node", "NMT", "Configured supply", "Relative offset (counts)"])
        self.table.horizontalHeader().setSectionResizeMode(QHeaderView.ResizeMode.Stretch)
        self.table.setEditTriggers(QAbstractItemView.EditTrigger.NoEditTriggers)
        layout.addWidget(self.table, 1)
        row = QHBoxLayout()
        row.addWidget(QLabel("Round-trip duration (ms)"))
        self.duration = QSpinBox()
        self.duration.setRange(100, 60000)
        self.duration.setValue(4000)
        row.addWidget(self.duration)
        self.preview = QPushButton("Preview profile")
        self.preview.clicked.connect(self._preview)
        row.addWidget(self.preview)
        layout.addLayout(row)
        self.samples = QTableWidget(0, 0)
        self.samples.setEditTriggers(QAbstractItemView.EditTrigger.NoEditTriggers)
        self.samples.horizontalHeader().setSectionResizeMode(QHeaderView.ResizeMode.Stretch)
        layout.addWidget(self.samples, 1)
        self._rows = []
        self.set_motors(())

    def set_motors(self, nodes):
        self.table.setRowCount(0)
        self.samples.setRowCount(0)
        self._rows = []
        for node, nmt in nodes:
            config = MOTOR_CONFIG.get(node)
            row = self.table.rowCount()
            self.table.insertRow(row)
            selected = QCheckBox()
            selected.setEnabled(config is not None)
            offset = QSpinBox()
            offset.setRange(-2147483647, 2147483647)
            offset.setEnabled(config is not None)
            self.table.setCellWidget(row, 0, selected)
            for col, value in ((1, node), (2, nmt), (3, f"{config['voltage']} V" if config else "Not configured")):
                self.table.setItem(row, col, QTableWidgetItem(str(value)))
            self.table.setCellWidget(row, 4, offset)
            self._rows.append((node, selected, offset))
        self.preview.setEnabled(len([r for r in self._rows if r[0] in MOTOR_CONFIG]) >= 2)
        self.status.setText(f"{len(nodes)} motors discovered. Offline preview only; group motion is not enabled." if nodes
                            else "No current scan. Connect and scan the bus.")

    def set_context(self, connected, available):
        self.scan.setEnabled(connected and available)
        if not connected and self._rows:
            self.set_motors(())

    def _preview(self):
        chosen = [(node, offset.value()) for node, box, offset in self._rows if box.isChecked()]
        try:
            profile = SyncProfile(tuple(n for n, _ in chosen), tuple(v for _, v in chosen), self.duration.value())
        except ValueError as exc:
            self.status.setText(str(exc))
            self.samples.setRowCount(0)
            return
        self.samples.setColumnCount(1 + len(chosen))
        self.samples.setHorizontalHeaderLabels(["Time (ms)", *(f"J{n} offset (counts)" for n, _ in chosen)])
        self.samples.setRowCount(9)
        for i in range(9):
            ms = round(i * profile.duration_ms / 8)
            for j, value in enumerate((ms, *profile.at(ms))):
                self.samples.setItem(i, j, QTableWidgetItem(str(value)))
        self.status.setText("Planned offsets only; not measured feedback and not sent to motors.")
