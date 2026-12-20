"""Mode-specific offline segment controls."""
from PySide6.QtCore import QSignalBlocker, Signal
from PySide6.QtWidgets import (
    QComboBox, QHeaderView, QHBoxLayout, QPushButton, QTableWidget,
    QTableWidgetItem, QVBoxLayout, QWidget,
)

from .profiles import MAX_STEPS

COLUMNS = {
    1: ("Target (counts)", "Duration (ms)", "Reference origin"),
    3: ("Target (raw)", "Duration (ms)", "Ramp (ms)"),
    7: ("Target (counts)", "Duration (ms)"),
}


class SegmentEditor(QWidget):
    changed = Signal()

    def __init__(self):
        super().__init__()
        self.mode = 7
        layout = QVBoxLayout(self)
        layout.setContentsMargins(0, 0, 0, 0)
        self.grid = QTableWidget()
        self.grid.horizontalHeader().setSectionResizeMode(QHeaderView.ResizeMode.Stretch)
        self.grid.setMinimumHeight(122)
        self.grid.setMaximumHeight(205)
        self.grid.cellChanged.connect(self._notify)
        layout.addWidget(self.grid)
        bar = QHBoxLayout()
        for text, operation in (("Add segment", self.add), ("Remove segment", self.remove)):
            control = QPushButton(text)
            control.clicked.connect(operation)
            bar.addWidget(control)
        layout.addLayout(bar)

    def _notify(self, *_):
        self.changed.emit()

    def populate(self, mode, segments):
        self.mode = mode
        with QSignalBlocker(self.grid):
            self.grid.clear()
            self.grid.setRowCount(0)
            self.grid.setColumnCount(len(COLUMNS[mode]))
            self.grid.setHorizontalHeaderLabels(COLUMNS[mode])
            for segment in segments:
                self._append(segment)
        self.changed.emit()

    def add(self):
        if self.grid.rowCount() < MAX_STEPS:
            self._append({"target": 0, "duration_ms": 1000})
            self.changed.emit()

    def _append(self, segment):
        row = self.grid.rowCount()
        self.grid.insertRow(row)
        for col, value in enumerate((segment["target"], segment["duration_ms"])):
            self.grid.setItem(row, col, QTableWidgetItem(str(value)))
        if self.mode == 1:
            select = QComboBox()
            for text, value in (("Absolute", "absolute"), ("Previous target", "previous_target"),
                                ("Experiment start", "experiment_start")):
                select.addItem(text, value)
            select.setCurrentIndex(max(0, select.findData(segment.get("reference"))))
            select.currentIndexChanged.connect(self._notify)
            self.grid.setCellWidget(row, 2, select)
        if self.mode == 3:
            self.grid.setItem(row, 2, QTableWidgetItem(str(segment.get("ramp_ms", 0))))

    def remove(self):
        if self.grid.rowCount():
            row = self.grid.currentRow()
            self.grid.removeRow(row if row >= 0 else self.grid.rowCount()-1)
            self.changed.emit()

    def definition(self):
        segments = []
        for row in range(self.grid.rowCount()):
            try:
                target = int(self.grid.item(row, 0).text())
                duration = int(self.grid.item(row, 1).text())
                item = {"target": target, "duration_ms": duration}
                if self.mode == 1:
                    item["reference"] = self.grid.cellWidget(row, 2).currentData()
                if self.mode == 3:
                    item["ramp_ms"] = int(self.grid.item(row, 2).text())
            except (AttributeError, ValueError) as exc:
                raise ValueError(f"Enter integer target, duration and ramp values in segment {row+1}.") from exc
            segments.append(item)
        return segments
