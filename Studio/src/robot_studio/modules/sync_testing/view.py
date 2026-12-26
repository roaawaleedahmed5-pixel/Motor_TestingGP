"""Group discovery, trajectory preview and live synchronized testing."""
from PySide6.QtCore import Signal
from PySide6.QtWidgets import (
    QWidget, QVBoxLayout, QHBoxLayout, QLabel, QPushButton, QTableWidget,
    QTableWidgetItem, QCheckBox, QSpinBox, QHeaderView, QAbstractItemView,
)
from ...motor_config import MOTOR_CONFIG
from .service import (SyncProfile, MODE7_MAX_OFFSET, MODE7_MIN_ROUND_TRIP_MS,
                      MODE7_MAX_ROUND_TRIP_MS, MODE7_DURATION_STEP_MS, MODE7_HOLD_MS)


class SyncTestingView(QWidget):
    scan_requested = Signal()
    prepare_requested = Signal(object)
    start_requested = Signal()
    stop_requested = Signal()

    def __init__(self):
        super().__init__()
        layout = QVBoxLayout(self)
        self.scan = QPushButton("Scan motors")
        self.scan.clicked.connect(self.scan_requested.emit)
        self.scan.setEnabled(False)
        layout.addWidget(self.scan)
        self.status = QLabel("Connect and scan the bus.")
        self.status.setWordWrap(True)
        layout.addWidget(self.status)
        self.table = QTableWidget(0, 8)
        self.table.setHorizontalHeaderLabels(["Select", "Node", "NMT", "Configured supply", "Relative offset (counts)", "Target (counts)", "Actual (counts)", "Drive status"])
        self.table.horizontalHeader().setSectionResizeMode(QHeaderView.ResizeMode.Stretch)
        self.table.setEditTriggers(QAbstractItemView.EditTrigger.NoEditTriggers)
        layout.addWidget(self.table, 1)
        row = QHBoxLayout()
        row.addWidget(QLabel("Round-trip duration (ms)"))
        self.duration = QSpinBox()
        self.duration.setRange(MODE7_MIN_ROUND_TRIP_MS, MODE7_MAX_ROUND_TRIP_MS)
        self.duration.setSingleStep(MODE7_DURATION_STEP_MS)
        self.duration.setValue(MODE7_MIN_ROUND_TRIP_MS)
        row.addWidget(self.duration)
        self.preview = QPushButton("Preview profile")
        self.preview.clicked.connect(self._preview)
        row.addWidget(self.preview)
        layout.addLayout(row)
        self.status_note=QLabel(f"Mode 7: existing profile envelope, {MODE7_HOLD_MS} ms hold before and after movement.")
        self.status_note.setWordWrap(True)
        layout.addWidget(self.status_note)
        actions=QHBoxLayout()
        self.prepare=QPushButton("Initialize + prepare")
        self.start=QPushButton("Start")
        self.stop=QPushButton("Stop All")
        self.prepare.clicked.connect(self._prepare)
        self.start.clicked.connect(self.start_requested.emit)
        self.stop.clicked.connect(self.stop_requested.emit)
        for button in (self.prepare,self.start,self.stop):
            button.setEnabled(False)
            actions.addWidget(button)
        layout.addLayout(actions)
        self.samples = QTableWidget(0, 0)
        self.samples.setEditTriggers(QAbstractItemView.EditTrigger.NoEditTriggers)
        self.samples.horizontalHeader().setSectionResizeMode(QHeaderView.ResizeMode.Stretch)
        layout.addWidget(self.samples, 1)
        self._rows = []
        self.state=0
        self._connected=False
        self._available=False
        self._live=False
        self._busy=False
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
            offset.setRange(-MODE7_MAX_OFFSET, MODE7_MAX_OFFSET)
            offset.setEnabled(config is not None)
            self.table.setCellWidget(row, 0, selected)
            for col, value in ((1, node), (2, nmt), (3, f"{config['voltage']} V" if config else "Not configured")):
                self.table.setItem(row, col, QTableWidgetItem(str(value)))
            self.table.setCellWidget(row, 4, offset)
            self._rows.append((node, selected, offset))
        self.preview.setEnabled(len([r for r in self._rows if r[0] in MOTOR_CONFIG]) >= 2)
        self.status.setText(f"{len(nodes)} motors discovered." if nodes
                            else "No current scan. Connect and scan the bus.")
        self._controls()

    @property
    def active(self):
        return self.state in (1, 2, 3, 4)

    def set_context(self, connected, available, live=False, busy=False):
        self._connected, self._available, self._live, self._busy = connected, available, live, busy
        if not connected:
            self.state=0
            if self._rows:
                self.set_motors(())
        self._controls()

    def _controls(self):
        editable=self._connected and self._available and not self.active and not self._busy
        self.scan.setEnabled(editable)
        self.prepare.setEnabled(editable and self._live and len(self._rows)>=2)
        self.start.setEnabled(self._connected and self._live and not self._busy and self.state==2)
        self.stop.setEnabled(self._connected and self.active and not self._busy)
        for node, box, offset in self._rows:
            box.setEnabled(not self.active and not self._busy and node in MOTOR_CONFIG)
            offset.setEnabled(not self.active and not self._busy and node in MOTOR_CONFIG)
        self.duration.setEnabled(not self.active and not self._busy)
        self.preview.setEnabled(not self.active and not self._busy and len([r for r in self._rows if r[0] in MOTOR_CONFIG])>=2)

    def _profile(self):
        chosen = [(node, offset.value()) for node, box, offset in self._rows if box.isChecked()]
        return SyncProfile(tuple(n for n, _ in chosen), tuple(v for _, v in chosen), self.duration.value())

    def _prepare(self):
        try:
            profile=self._profile()
            if profile.duration_ms%MODE7_DURATION_STEP_MS:
                raise ValueError(f"Duration must be a multiple of {MODE7_DURATION_STEP_MS} ms")
        except ValueError as exc:
            self.status.setText(str(exc))
            return
        self.prepare_requested.emit(profile)

    def show_status(self, result):
        if result.state==1 and self.state!=1:
            for row in range(self.table.rowCount()):
                for col in range(5,8):
                    self.table.setItem(row,col,QTableWidgetItem("—"))
        self.state=result.state
        states={0:"Idle",1:"Preparing",2:"Prepared",3:"Running",4:"Stopping",5:"Complete",6:"Fault",7:"Stopped"}
        self.status.setText(f"{states[result.state]} | {result.prepared}/{result.count} prepared | "
                            f"{result.cycles}/{result.total} cycles | {result.reason}")
        for row, (node, _, _) in enumerate(self._rows):
            if node!=result.node:
                continue
            values=(str(result.target) if result.feedback_valid else "—",
                    str(result.actual) if result.feedback_valid else "—",
                    "Disabled (verified)" if result.disable_verified else
                    f"0x{result.statusword:04X}" if result.feedback_valid else "—")
            for col,value in enumerate(values,5):
                self.table.setItem(row,col,QTableWidgetItem(value))
        self._controls()

    def _preview(self):
        chosen = [(node, offset.value()) for node, box, offset in self._rows if box.isChecked()]
        try:
            profile = self._profile()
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
        self.status.setText(f"Movement-leg preview; excludes the existing {MODE7_HOLD_MS} ms initial and final holds.")
