"""Group discovery, trajectory preview and live synchronized testing."""
from PySide6.QtCore import Signal
from PySide6.QtWidgets import (
    QWidget, QVBoxLayout, QHBoxLayout, QLabel, QPushButton, QTableWidget,
    QTableWidgetItem, QCheckBox, QComboBox, QSpinBox, QDoubleSpinBox, QHeaderView, QAbstractItemView,
)
from ...motor_config import MOTOR_CONFIG
from ..dynamic_characterization.integration import CampaignPanel
from .service import (SyncProfile, counts_to_degrees, MODE7_MIN_ROUND_TRIP_MS,
                      MODE7_MAX_ROUND_TRIP_MS, MODE7_DURATION_STEP_MS, MODE7_HOLD_MS,
                      MODE7_DEFAULT_RPM, MODE7_PERIODS_MS, MODE7_DEFAULT_PERIOD_MS)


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
        self.table.setHorizontalHeaderLabels(["Select", "Node", "NMT at scan", "Supply", "Joint offset (°)", "Target (°)", "Actual (°)", "Drive status"])
        # Keep signed angle inputs readable even when the window is narrow.
        header = self.table.horizontalHeader()
        header.setSectionResizeMode(QHeaderView.ResizeMode.Interactive)
        for col, width in enumerate((55, 52, 94, 75, 145, 126, 126, 178)):
            header.resizeSection(col, width)
        header.setStretchLastSection(True)
        self.table.horizontalHeaderItem(2).setToolTip(
            "NMT state at the last bus scan, not live drive enable status.")
        self.table.horizontalHeaderItem(7).setToolTip(
            "Latest reported drive enable state. Register-verified disable takes precedence over older feedback.")
        self.table.setEditTriggers(QAbstractItemView.EditTrigger.NoEditTriggers)
        layout.addWidget(self.table, 1)
        row = QHBoxLayout()
        row.addWidget(QLabel("Round-trip duration (ms)"))
        self.duration = QSpinBox()
        self.duration.setRange(MODE7_MIN_ROUND_TRIP_MS, MODE7_MAX_ROUND_TRIP_MS)
        self.duration.setSingleStep(MODE7_DURATION_STEP_MS)
        self.duration.setValue(MODE7_MIN_ROUND_TRIP_MS)
        row.addWidget(self.duration)
        self.auto_duration = QCheckBox("Auto duration")
        self.auto_duration.setChecked(True)
        self.auto_duration.toggled.connect(self._timing_mode_changed)
        row.addWidget(self.auto_duration)
        self.preview = QPushButton("Preview profile")
        self.preview.clicked.connect(self._preview)
        row.addWidget(self.preview)
        layout.addLayout(row)
        timing = QHBoxLayout()
        timing.addWidget(QLabel("Synchronization period"))
        self.period = QComboBox()
        for ms in MODE7_PERIODS_MS:
            self.period.addItem(f"{ms} ms ({1000//ms} Hz)", ms)
        self.period.setCurrentIndex(self.period.findData(MODE7_DEFAULT_PERIOD_MS))
        timing.addWidget(self.period)
        timing.addWidget(QLabel("Desired rotor RPM"))
        self.speed = QSpinBox()
        self.speed.setRange(1, max(c["max_rpm"] for c in MOTOR_CONFIG.values()))
        self.speed.setValue(MODE7_DEFAULT_RPM)
        timing.addWidget(self.speed)
        self.speed.valueChanged.connect(self._angle_changed)
        timing.addStretch()
        tracking_row = QHBoxLayout()
        tracking_row.addWidget(QLabel("Tracking tolerance (output degrees)"))
        self.tracking = QDoubleSpinBox()
        self.tracking.setDecimals(4)
        self.tracking.setRange(0, 233597)
        self.tracking.setSpecialValueText("Legacy regression")
        self.tracking.setValue(0)
        tracking_row.addWidget(self.tracking)
        layout.addLayout(tracking_row)
        layout.addLayout(timing)
        self.period.currentIndexChanged.connect(self._period_changed)
        self.status_note=QLabel(f"Joint angle from starting position; returns to start. User-selected rotor speed; {MODE7_HOLD_MS} ms holds. Auto duration includes 10% time margin.")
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
        self.campaign_panel = CampaignPanel(self)
        layout.addWidget(self.campaign_panel)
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
        self._period_changed()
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
            offset = QDoubleSpinBox()
            limit = (2**31-1) * 360 / (32768 * config["gear_ratio"]) if config else 0
            offset.setRange(-limit, limit)
            offset.setDecimals(2)
            offset.setSingleStep(1)
            offset.setSuffix("°")
            offset.setMinimumWidth(115)
            if config:
                offset.setToolTip(f"Nominal gearbox output; {config['gear_ratio']}:1 reducer. "
                                  "Relative to the captured starting position.")
            offset.setEnabled(config is not None)
            self.table.setCellWidget(row, 0, selected)
            for col, value in ((1, node), (2, nmt), (3, f"{config['voltage']} V" if config else "Not configured")):
                self.table.setItem(row, col, QTableWidgetItem(str(value)))
            self.table.setCellWidget(row, 4, offset)
            self._rows.append((node, selected, offset))
            selected.toggled.connect(self._angle_changed)
            offset.valueChanged.connect(self._angle_changed)
        if self.auto_duration.isChecked():
            self.duration.setValue(MODE7_MIN_ROUND_TRIP_MS)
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
        self.period.setEnabled(not self.active and not self._busy)
        self.speed.setEnabled(not self.active and not self._busy)
        self.tracking.setEnabled(not self.active and not self._busy)
        self.auto_duration.setEnabled(not self.active and not self._busy)
        self.duration.setEnabled(not self.active and not self._busy and not self.auto_duration.isChecked())
        self.preview.setEnabled(not self.active and not self._busy and len([r for r in self._rows if r[0] in MOTOR_CONFIG])>=2)

    def selected_angles(self):
        return [(node, offset.value()) for node, box, offset in self._rows if box.isChecked()]

    def _profile(self):
        chosen = self.selected_angles()
        return SyncProfile.from_degrees(tuple(n for n, _ in chosen), tuple(v for _, v in chosen),
                                        self.duration.value(), self.period.currentData(), self.speed.value(),
                                        self.tracking.value() or None)

    def _period_changed(self, *_):
        step = 2 * self.period.currentData()
        self.duration.setSingleStep(step)
        self.duration.setMaximum(MODE7_MAX_ROUND_TRIP_MS // step * step)
        self.duration.setValue(min(self.duration.maximum(),
                                   (self.duration.value()+step-1)//step*step))
        self._angle_changed()

    def _timing_mode_changed(self, *_):
        self._controls()
        self._angle_changed()

    def _angle_changed(self, *_):
        if self.active or self._busy:
            return
        chosen = [(node, offset.value()) for node, box, offset in self._rows if box.isChecked()]
        if len(chosen)<2:
            self.samples.setRowCount(0)
            return
        if self.auto_duration.isChecked():
            try:
                profile = SyncProfile.from_degrees(tuple(n for n,_ in chosen), tuple(v for _,v in chosen),
                                                   MODE7_MIN_ROUND_TRIP_MS, self.period.currentData(), self.speed.value())
                self.duration.setValue(profile.automatic_duration)
            except ValueError as exc:
                self.status.setText(str(exc))
                return
        self._preview()

    def _prepare(self):
        try:
            if self.auto_duration.isChecked():
                self._angle_changed()
            profile=self._profile()
            if profile.duration_ms < profile.minimum_duration:
                raise ValueError(f"Use at least {profile.minimum_duration} ms for the selected angles "
                                 "with the selected trajectory speed, or select Auto duration.")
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
            # The group status includes the sampled statusword during arming,
            # before interpolation feedback exists. A disable readback is
            # newer than the last TPDO on an interrupted cycle.
            if result.disable_verified:
                drive = "Disabled (verified)"
                detail = "Controlword and PWM disable verified; last sampled statusword may predate disable."
            elif result.statusword in (0x0037, 0x0437):
                drive = f"Enabled (0x{result.statusword:04X})"
                detail = "Last reported operation-enabled statusword."
            elif result.statusword:
                drive = f"0x{result.statusword:04X}"
                detail = "Last sampled statusword; disable not independently verified."
            else:
                drive, detail = "—", "No drive status sampled."
            def angle(raw):
                if not result.feedback_valid or result.reference is None or node not in MOTOR_CONFIG:
                    return "—"
                return f"{counts_to_degrees(node, raw-result.reference):.3f}"
            values = (angle(result.target), angle(result.actual), drive)
            for col,value in enumerate(values,5):
                item = QTableWidgetItem(value)
                if col == 7:
                    item.setToolTip(detail)
                elif result.feedback_valid:
                    item.setToolTip(f"Raw position: {result.target if col == 5 else result.actual}")
                self.table.setItem(row,col,item)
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
        self.samples.setHorizontalHeaderLabels(["Time (ms)", *(f"J{n} offset (°)" for n, _ in chosen)])
        self.samples.setRowCount(9)
        for i in range(9):
            ms = round(i * profile.duration_ms / 8)
            angles = [counts_to_degrees(n, v) for n,v in zip(profile.nodes,profile.at(ms))]
            for j, value in enumerate((str(ms), *(f"{a:.2f}" for a in angles))):
                self.samples.setItem(i, j, QTableWidgetItem(value))
        note = f"Preview: output degrees; round trip {profile.duration_ms/1000:g} s, {profile.period_ms} ms cycles."
        if profile.duration_ms < profile.minimum_duration:
            note += f" Minimum {profile.minimum_duration} ms; select Auto duration."
        self.status.setText(note)
