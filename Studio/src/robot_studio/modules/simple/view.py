"""Run Test page: the normal bench workflow on one screen.

It adds no motor behaviour. Every button presses the matching Mode Testing
button, so all existing checks, confirmations and firmware limits still apply.
"""
import csv
import math
import shutil
from pathlib import Path

from PySide6.QtCore import QSignalBlocker, Qt, QTimer, QUrl, Signal
from PySide6.QtGui import QDesktopServices
from PySide6.QtWidgets import (
    QAbstractItemView, QComboBox, QFileDialog, QFormLayout, QGridLayout, QGroupBox, QHBoxLayout,
    QHeaderView, QLabel, QLineEdit, QPushButton, QScrollArea, QTableWidget, QTableWidgetItem, QVBoxLayout, QWidget,
)

from ... import matlab_export
from ...communication.protocol import (
    JOINT_SUPPLY_V, PROFILE_JOINT_RPM, PROFILE_MAX_STEPS, PROFILE_MAX_TOTAL_MS, ProtocolError, VelocityProfile, gear_ratio,
    profile_speed_limit,
)
from ..experiments.plot import MEASURED, REFERENCE, Plot

READOUTS = (("position_counts", "Position", "counts", "{:.0f}"), ("output_velocity_rpm", "Output speed", "rpm", "{:.2f}"),
            ("current_A", "Current", "A", "{:.3f}"), ("voltage_V", "Voltage", "V", "{:.2f}"),
            ("pwm_percent", "PWM", "%", "{:.1f}"))
PLOTS = (("output_velocity_rpm", "Output speed (rpm)", "output_command_rpm"),
         ("position_counts", "Position (counts)", "command_position_counts"),
         ("current_A", "Current (A)", None), ("pwm_percent", "PWM (%)", None))
CUSTOM = "custom"
PROFILE_CAPABILITY = "MODE3_PROFILE1"
# Highest motor speed completed on the bench with this program, see research.md.
PROVEN_MOTOR_RPM = {4: 150, 5: 1485}
UNPROVEN_RPM = 50           # every other joint
AUXILIARY_CAPABILITY = "MODE_OBSERVE_AUX1"
STOP_STEP = (0, 1000)       # added automatically when the table does not end at 0 rpm
DEFAULT_TABLES = {101: ((0.2, 3.0), (0.4, 3.0), (0, 2.0), (-0.2, 3.0))}
DEFAULT_TABLE = ((2, 3.0), (4, 3.0), (0, 2.0), (-2, 3.0))
DEFAULT_GEAR = 9            # until a motor is detected
DEFAULT_GEAR_NODE = 4
TABLE_HEADER = ["output_rpm", "hold_s"]
OLD_TABLE_HEADER = ["speed_rpm", "hold_s"]      # saved by older versions, in motor rpm


def limit_text(motor_rpm, gear):
    """The limit at the output, rounded down so that the shown value is accepted."""
    return f"{math.floor(motor_rpm / gear * 10) / 10:g}"


def profile_from_rows(rows, max_motor_rpm=PROFILE_JOINT_RPM[DEFAULT_GEAR_NODE], gear=DEFAULT_GEAR):
    """Build the table sent to the Tiva from (output rpm, hold s) text pairs.

    The drive takes whole motor rpm, so an output speed is rounded to the
    nearest 1/gear rpm. Raises ValueError with a message for the operator. A
    final stop step is added when the last speed is not 0.
    """
    steps = []
    limit = limit_text(max_motor_rpm, gear)
    for number, (speed, hold) in enumerate(rows, 1):
        try:
            rpm, seconds = float(speed), float(hold)
        except (TypeError, ValueError):
            raise ValueError(f"Step {number}: type a number for speed and time") from None
        if not math.isfinite(rpm) or abs(round(rpm * gear)) > max_motor_rpm:
            raise ValueError(f"Step {number}: output speed must be between -{limit} and {limit} rpm")
        motor_rpm = round(rpm * gear)
        if rpm and not motor_rpm:
            raise ValueError(f"Step {number}: the slowest output speed is {1 / gear:.3f} rpm")
        if not 0 < seconds <= PROFILE_MAX_TOTAL_MS / 1000:
            raise ValueError(f"Step {number}: hold time must be between 0.2 and {PROFILE_MAX_TOTAL_MS // 1000} s")
        steps.append((motor_rpm, round(seconds * 1000)))
    if not steps:
        raise ValueError("Add at least one step")
    if steps[-1][0]:
        steps.append(STOP_STEP)
    profile = VelocityProfile(tuple(steps))
    try:
        profile.values()
    except ProtocolError as exc:
        raise ValueError(str(exc)) from None
    return profile


class SimpleView(QWidget):
    detect_requested = Signal()
    end_requested = Signal()

    def __init__(self, session, mode_view, experiments_view):
        super().__init__()
        self.session = session
        self.mode_view = mode_view
        self.experiments_view = experiments_view
        self._context = (None, False, False, 0, None, "")
        self._drawn = None
        self._saved = None
        layout = QHBoxLayout(self)
        # Settings scroll on a small screen; Run and STOP below never do.
        left = QVBoxLayout()
        layout.addLayout(left)
        settings_column = QWidget()
        steps = QVBoxLayout(settings_column)
        steps.setContentsMargins(0, 0, 0, 0)
        scroll = QScrollArea(widgetResizable=True)
        scroll.setFrameShape(QScrollArea.Shape.NoFrame)
        scroll.setHorizontalScrollBarPolicy(Qt.ScrollBarPolicy.ScrollBarAlwaysOff)
        scroll.setFixedWidth(350)
        scroll.setWidget(settings_column)
        left.addWidget(scroll, 1)
        self._settings_scroll = scroll

        motor = QGroupBox("1. Motor")
        box = QVBoxLayout(motor)
        self.detect = QPushButton("Detect motor")
        self.detect.clicked.connect(self.detect_requested.emit)
        self.motor = QLabel("Not detected")
        # Shown only when the bus scan found more than one motor.
        self.motor_choice = QComboBox()
        self.motor_choice.setAccessibleName("Motor to test")
        self.motor_choice.hide()
        self.motor_choice.currentIndexChanged.connect(lambda *_: self.set_context(*self._context))
        box.addWidget(self.motor_choice)
        box.addWidget(self.detect)
        box.addWidget(self.motor)
        steps.addWidget(motor)

        settings = QGroupBox("2. Settings")
        form = QFormLayout(settings)
        self.supply = QComboBox()
        self.supply.addItem("Choose…", None)
        source = mode_view.inputs["nominal_voltage"]
        for index in range(source.count()):
            self.supply.addItem(f"{source.itemData(index)} V", source.itemData(index))
        self.supply.currentIndexChanged.connect(self._choose_supply)
        source.currentIndexChanged.connect(self._follow_supply)
        self.test = QComboBox()
        for index in range(mode_view.mode.count()):
            self.test.addItem(mode_view.mode.itemText(index), mode_view.mode.itemData(index))
        self.test.addItem("Custom speed profile", CUSTOM)
        self.test.setCurrentIndex(mode_view.mode.currentIndex())
        self.test.currentIndexChanged.connect(self._choose_test)
        mode_view.mode.currentIndexChanged.connect(self._follow_test)
        self.capabilities = frozenset()
        self._profile_error = ""
        self._speed_limit = PROFILE_JOINT_RPM[DEFAULT_GEAR_NODE]     # motor rpm
        self._gear = DEFAULT_GEAR
        self._shown_node = None
        self.name = QLineEdit(maxLength=100, placeholderText="Optional, e.g. J4 velocity test")
        self.name.textChanged.connect(experiments_view.run_name.setText)
        experiments_view.run_name.textChanged.connect(self.name.setText)
        experiments_view.notes.setPlaceholderText("Optional, e.g. load on the joint")
        form.addRow("Motor supply", self.supply)
        form.addRow("Test", self.test)
        form.addRow("Recording name", self.name)
        form.addRow("Notes", experiments_view.notes)
        form.addRow(experiments_view.record)
        experiments_view.record.toggled.connect(lambda *_: self.set_context(*self._context))
        steps.addWidget(settings)

        self.table_group = QGroupBox("Speed table")
        box = QVBoxLayout(self.table_group)
        self.table = QTableWidget(0, 2)
        self.table.setHorizontalHeaderLabels(self._table_titles())
        self.table.horizontalHeader().setSectionResizeMode(QHeaderView.ResizeMode.Stretch)
        self.table.setSelectionBehavior(QAbstractItemView.SelectionBehavior.SelectRows)
        self.table.setFixedHeight(125)
        box.addWidget(self.table)
        buttons = QHBoxLayout()
        for text, slot in (("Add", self._add_row), ("Remove", self._remove_row),
                           ("Load…", self._load_table), ("Save…", self._save_table)):
            button = QPushButton(text)
            button.clicked.connect(slot)
            buttons.addWidget(button)
        box.addLayout(buttons)
        self.table_note = QLabel()
        self.table_note.setWordWrap(True)
        box.addWidget(self.table_note)
        self._set_rows(DEFAULT_TABLE)
        self.table.itemChanged.connect(self._table_changed)
        self.table_group.setVisible(False)
        steps.addWidget(self.table_group)
        steps.addStretch()

        run = QGroupBox("3. Run")
        box = QGridLayout(run)
        self.initialize = QPushButton("Initialize")
        self.prepare = QPushButton("Prepare")
        self.start = QPushButton("Start")
        self.stop = QPushButton("STOP")
        self.stop.setStyleSheet("QPushButton:enabled { background: #c0392b; color: white; }"
                                "QPushButton { font-weight: bold; padding: 10px; }")
        self.end = QPushButton("End session")
        self._twins = ((mode_view.initialize_button, self.initialize), (mode_view.prepare_button, self.prepare),
                       (mode_view.start_button, self.start), (mode_view.stop_button, self.stop))
        for primary, twin in self._twins:
            twin.clicked.connect(primary.click)
        self.end.clicked.connect(self.end_requested.emit)
        box.addWidget(self.initialize, 0, 0)
        box.addWidget(self.prepare, 0, 1)
        box.addWidget(self.start, 1, 0)
        box.addWidget(self.end, 1, 1)
        box.addWidget(self.stop, 2, 0, 1, 2)
        left.addWidget(run)

        self.hint = QLabel()
        self.hint.setWordWrap(True)
        self.hint.setStyleSheet("font-weight: bold; padding: 6px;")
        left.addWidget(self.hint)
        for group in (motor, settings, self.table_group, run, self.hint):
            group.setFixedWidth(330)

        data = QVBoxLayout()
        layout.addLayout(data, 1)
        self.signal_note = QLabel()
        self.signal_note.setWordWrap(True)
        self.signal_note.setStyleSheet("background: #fff3cd; color: #664d03; padding: 6px;")
        data.addWidget(self.signal_note)
        values = QHBoxLayout()
        self.readouts = {}
        for key, title, unit, _ in READOUTS:
            value = QLabel("—")
            value.setStyleSheet("font-size: 15px; font-weight: bold;")
            cell = QVBoxLayout()
            cell.addWidget(QLabel(f"{title} ({unit})"))
            cell.addWidget(value)
            values.addLayout(cell)
            self.readouts[key] = value
        data.addLayout(values)
        grid = QGridLayout()
        self.plots = {}
        for index, (key, _, _) in enumerate(PLOTS):
            self.plots[key] = Plot(show_legend=False)
            grid.addWidget(self.plots[key], index // 2, index % 2)
        data.addLayout(grid, 1)
        saved = QHBoxLayout()
        self.saved = QLabel("No recording yet.")
        self.saved.setWordWrap(True)
        self.open_folder = QPushButton("Open data folder")
        self.save_as = QPushButton("Save CSV as…")
        self.open_folder.clicked.connect(self._open_folder)
        self.save_as.clicked.connect(self._save_as)
        saved.addWidget(self.saved, 1)
        saved.addWidget(self.open_folder)
        saved.addWidget(self.save_as)
        data.addLayout(saved)

        self._timer = QTimer(self, interval=300)
        self._timer.timeout.connect(self.refresh)
        self._timer.start()
        self.refresh()
        self.set_context(*self._context)

    def set_motors(self, nodes):
        """Motors heard by the last bus scan: ((node, NMT state), ...)."""
        kept = self.chosen_motor()
        self.motor_choice.clear()
        self.motor_choice.addItem("Choose the motor to test…", None)
        for node, _ in nodes:
            self.motor_choice.addItem(f"Node {node}", node)
        self.motor_choice.setCurrentIndex(max(0, self.motor_choice.findData(kept)))
        self.motor_choice.setVisible(len(nodes) > 1)

    def chosen_motor(self):
        return self.motor_choice.currentData()

    def _limit_for(self, node, connected):
        """Highest table speed (motor rpm) the connected firmware accepts for this motor."""
        return profile_speed_limit(node, self.capabilities) if connected else PROFILE_JOINT_RPM[DEFAULT_GEAR_NODE]

    def _table_titles(self):
        return [f"Output (±{limit_text(self._speed_limit, self._gear)} rpm)", "Hold (0.2–60 s)"]

    def _choose_supply(self, *_):
        value = self.supply.currentData()
        if value is not None:
            source = self.mode_view.inputs["nominal_voltage"]
            source.setCurrentIndex(source.findData(value))
        self.set_context(*self._context)

    def _follow_supply(self, *_):
        if self.supply.currentData() is not None:
            with QSignalBlocker(self.supply):
                self.supply.setCurrentIndex(
                    self.supply.findData(self.mode_view.inputs["nominal_voltage"].currentData()))

    def _choose_test(self, *_):
        custom = self.test.currentData() == CUSTOM
        self.table_group.setVisible(custom)
        if custom:      # it may start below the visible part of a small window
            QTimer.singleShot(0, self, lambda: self._settings_scroll.ensureWidgetVisible(self.table_group))
        modes = self.mode_view.mode
        modes.setCurrentIndex(modes.findData(3) if custom else self.test.currentIndex())
        self._table_changed()

    def _follow_test(self, index):
        if self.test.currentData() == CUSTOM and self.mode_view.mode.currentData() == 3:
            return
        with QSignalBlocker(self.test):
            self.test.setCurrentIndex(index)
        self.table_group.setVisible(False)
        self._profile_error = ""
        self.mode_view.set_custom_profile(None)
        self.set_context(*self._context)

    def _rows(self):
        def text(row, column):
            item = self.table.item(row, column)
            return item.text().strip() if item else ""
        return [(text(row, 0), text(row, 1)) for row in range(self.table.rowCount())]

    def _set_rows(self, rows):
        with QSignalBlocker(self.table):
            self.table.setRowCount(0)
            for speed, hold in rows:
                row = self.table.rowCount()
                self.table.insertRow(row)
                self.table.setItem(row, 0, QTableWidgetItem(f"{speed:g}" if not isinstance(speed, str) else speed))
                self.table.setItem(row, 1, QTableWidgetItem(f"{hold:g}" if not isinstance(hold, str) else hold))

    def _add_row(self):
        if self.table.rowCount() < PROFILE_MAX_STEPS:
            self._set_rows([*self._rows(), (f"{DEFAULT_TABLES.get(self._gear, DEFAULT_TABLE)[0][0]:g}", "2")])
            self._table_changed()

    def _remove_row(self):
        row = self.table.currentRow() if self.table.currentRow() >= 0 else self.table.rowCount() - 1
        if row >= 0:
            self.table.removeRow(row)
            self._table_changed()

    def _load_table(self):
        source, _ = QFileDialog.getOpenFileName(self, "Load speed table", "", "CSV (*.csv)")
        if not source:
            return
        try:
            with Path(source).open(encoding="utf-8-sig", newline="") as stream:
                rows = list(csv.reader(stream))
            header = [cell.strip() for cell in rows[0]] if rows else None
            if header not in (TABLE_HEADER, OLD_TABLE_HEADER):
                raise ValueError("The first line must be: output_rpm,hold_s")
            rows = [tuple(cell.strip() for cell in row) for row in rows[1:] if row]
            if any(len(row) != 2 for row in rows) or len(rows) > PROFILE_MAX_STEPS:
                raise ValueError(f"Use two columns and at most {PROFILE_MAX_STEPS} steps")
            if header == OLD_TABLE_HEADER:      # the motor must turn as before
                rows = [(f"{float(speed) / self._gear:.4g}", hold) for speed, hold in rows]
            profile_from_rows(rows, self._speed_limit, self._gear)
        except (OSError, ValueError, csv.Error) as exc:
            self.table_note.setText(f"Not loaded: {exc}")
            return
        self._set_rows(rows)
        self._table_changed()

    def _save_table(self):
        target, _ = QFileDialog.getSaveFileName(self, "Save speed table", "speed_profile.csv", "CSV (*.csv)")
        if target:
            try:
                with Path(target).open("w", encoding="utf-8", newline="") as stream:
                    csv.writer(stream).writerows([TABLE_HEADER, *self._rows()])
            except OSError as exc:
                self.table_note.setText(str(exc))

    def _table_changed(self, *_):
        profile = None
        self._profile_error = ""
        if self.test.currentData() == CUSTOM:
            try:
                profile = profile_from_rows(self._rows(), self._speed_limit, self._gear)
                steps = profile.steps
                added = " A stop step (0 rpm, 1 s) is added at the end." if len(steps) > self.table.rowCount() else ""
                top = max(abs(s[0]) for s in steps)
                proven = PROVEN_MOTOR_RPM.get(self._context[0], UNPROVEN_RPM)
                ladder = ", ".join(limit_text(self._speed_limit * part, self._gear) for part in (.1, .2, .3, .5, .75, 1))
                fast = ("" if top <= proven else
                        f" Above {limit_text(proven, self._gear)} rpm is not proven on the bench yet for this joint: "
                        f"go up in steps ({ladder}).")
                self.table_note.setText(
                    f"{len(steps)} steps, {sum(s[1] for s in steps) / 1000:g} s. Limits: "
                    f"±{limit_text(self._speed_limit, self._gear)} rpm at the output, "
                    f"{PROFILE_MAX_TOTAL_MS // 1000} s in total. "
                    f"Fastest step: {top / self._gear:.4g} rpm output = {top} rpm motor (gear {self._gear}:1). "
                    f"The motor turns freely with no travel limit.{added}{fast}")
            except ValueError as exc:
                self._profile_error = str(exc)
                self.table_note.setText(self._profile_error)
        self.mode_view.set_custom_profile(profile)
        self.set_context(*self._context)

    def _custom_blocker(self, connected):
        if self.test.currentData() != CUSTOM:
            return ""
        if self._profile_error:
            return "Speed table: " + self._profile_error
        if connected and PROFILE_CAPABILITY not in self.capabilities:
            return ("The firmware on this Tiva cannot run a custom speed table. "
                    "Flash the new firmware, or choose another test.")
        return ""

    def _missing_signals(self, connected):
        """Signals the next recording will not contain, so NaN is no surprise."""
        off = ""
        if not self._will_save():
            off = "Recording is off: the plots are live only and no CSV will be saved. "
            if self._context[3] not in (3, 4):
                off += "Tick \"Save a recording of each test\" to keep the data. "
        if not connected:
            return off
        if self.mode_view.mode.currentData() == 7:
            return off + ("Mode 7 does not record current or PWM during motion, and voltage only before and after it. "
                    "Use Mode 1 or Mode 3 for current, voltage and PWM.")
        if AUXILIARY_CAPABILITY not in self.capabilities:
            return off + ("The firmware on this Tiva does not report current or PWM, so they will be NaN in the "
                    "MATLAB file. Flash the new firmware to record them.")
        return off

    def _will_save(self):
        """Whether the current test (or the next one, when none runs) is written to disk."""
        recorder = self.session.recorder
        if self._context[3] in (3, 4) and recorder is not None:
            return recorder.saves
        # A test prepared with recording on is saved even if the box is cleared before Start.
        return self.experiments_view.record.isChecked() or bool(self.session.capturing and recorder.saves)

    def set_context(self, node, connected, busy, state, result, problem):
        self._context = (node, connected, busy, state, result, problem)
        limit = self._limit_for(node, connected)
        gear = DEFAULT_GEAR if node is None else gear_ratio(node) or 1
        new_joint, self._shown_node = node != self._shown_node, node
        if new_joint or (limit, gear) != (self._speed_limit, self._gear):
            untouched = self._rows() == [(f"{speed:g}", f"{hold:g}")
                                         for speed, hold in DEFAULT_TABLES.get(self._gear, DEFAULT_TABLE)]
            self._speed_limit, self._gear = limit, gear
            if untouched:
                self._set_rows(DEFAULT_TABLES.get(gear, DEFAULT_TABLE))
            self.table.setHorizontalHeaderLabels(self._table_titles())
            self._table_changed()       # checks the table again, then returns here
            return
        moving = state in (3, 4)
        chosen = self.supply.currentData() is not None
        blocker = self._custom_blocker(connected)
        self.mode_view.set_custom_blocker(blocker)
        missing = self._missing_signals(connected)
        self.signal_note.setText(missing)
        self.signal_note.setVisible(bool(missing))
        self.detect.setEnabled(connected and not busy and not moving)
        self.motor_choice.setEnabled(self.detect.isEnabled())
        self.motor.setText(f"Node {node} detected" if node is not None else "Not detected")
        # The buttons act on the detected motor, never on a newly chosen one.
        other = self.chosen_motor()
        other = "" if node is None or other in (None, node) else (
            f"Node {other} is chosen but node {node} is still active. Click Detect motor first.")
        for primary, twin in self._twins:
            blocked = bool(other) and twin is not self.stop or bool(blocker) and twin in (self.prepare, self.start)
            twin.setEnabled(primary.isEnabled() and (chosen or twin is self.stop) and not blocked)
            twin.setToolTip((other or blocker) if blocked else primary.toolTip())
        self.supply.setEnabled(connected and not busy and not moving)
        self.test.setEnabled(self.mode_view.mode.isEnabled())
        self.table_group.setEnabled(not busy and not moving)
        self.end.setEnabled(connected and not busy and state in (1, 2, 5, 6, 7))
        hint = self._next_step(node, connected, busy, state, result, problem, chosen,
                               self.session.recorder is not None and self.session.recorder.saves)
        if blocker and not moving and not busy and state in (1, 2, 5, 7):
            hint = blocker
        if other and not moving and not busy:
            hint = other
        needed = JOINT_SUPPLY_V.get(node)
        if connected and needed and not busy and state == 0:
            if not chosen:
                hint += f" Joint {node} of this robot uses {needed} V."
            elif self.supply.currentData() != needed:
                hint = (f"Joint {node} of this robot uses {needed} V, but {self.supply.currentData()} V is chosen. "
                        "Check the supply and the nameplate before you go on.")
        self.hint.setText(hint)

    @staticmethod
    def _next_step(node, connected, busy, state, result, problem, chosen, saved=True):
        if state == 3:
            progress = f" Step {result.step} of {result.total}." if result else ""
            return "Running." + progress + " If anything looks wrong, cut the motor power; STOP is only a software request."
        if state == 4:
            return "Stopping…"
        if busy:
            return "Working… please wait."
        prefix = f"Error: {problem}\n" if problem else ""
        if not connected:
            return prefix + "Choose the serial port at the top and click Connect."
        if state == 6:
            reason = result.reason if result else "unknown"
            return (f"Fault: {reason}. The firmware has disabled the motor. Click Detect motor, then Initialize. "
                    "If that is refused, press RESET on the LaunchPad and connect again.")
        if node is None:
            return prefix + "Keep the torque inhibited and click Detect motor."
        if not chosen:
            return prefix + "Choose the supply voltage printed on the motor nameplate."
        if state == 0:
            return prefix + "Keep the torque inhibited and click Initialize."
        if state == 1:
            return prefix + "Choose the test and click Prepare."
        if state == 2:
            return prefix + ("Prepared. Clear the area, remove the torque inhibition, keep a hand on the "
                             "motor power switch, then click Start.")
        if state == 5:
            return f"Test complete. The motor is disabled and the data {'is' if saved else 'was NOT'} saved. Click Prepare to run again, or End session."
        return prefix + "Stopped. The motor is disabled. Click Prepare to run again, or End session."

    def refresh(self):
        recorder = self.session.recorder
        if self.session.changed != self._drawn and self.isVisible():
            self._drawn = self.session.changed
            rows = matlab_export.table(sample.row() for sample in list(self.session.samples))
            for index, (key, title, command) in enumerate(PLOTS):
                series = [("Measured", [(r["time_s"], r[key]) for r in rows if r[key] == r[key]],
                           "solid", MEASURED[0])]
                if command:
                    series.append(("Requested", [(r["time_s"], r[command]) for r in rows
                                                 if r[command] == r[command]], "line", REFERENCE[0]))
                missing = ("Not recorded by this firmware" if recorder and key in ("current_A", "pwm_percent")
                           and rows else "Waiting for a test")
                self.plots[key].draw(series, "Time (s)" if index >= 2 else "", title, self._drawn, empty=missing)
            for key, _, _, pattern in READOUTS:
                value = rows[-1][key] if rows else float("nan")
                self.readouts[key].setText(pattern.format(value) if value == value else "—")
        saves = recorder is not None and recorder.saves
        path = recorder.path / matlab_export.FILE_NAME if saves and recorder.done.is_set() else None
        if path is not None and not path.is_file():
            path = None
        if recorder and not saves:
            self.saved.setText("Not saved: recording was off for this test.")
        elif recorder and not recorder.done.is_set():
            self.saved.setText("Recording…")
        elif path is not None and path != self._saved:
            self.saved.setText(f"Saved for MATLAB: {path}")
        elif recorder and path is None:
            self.saved.setText("Recording closed without motor samples, so no MATLAB file was written.")
        self._saved = path
        self.open_folder.setEnabled(saves)
        self.save_as.setEnabled(path is not None)

    def _open_folder(self):
        if self.session.recorder is not None and self.session.recorder.saves:
            QDesktopServices.openUrl(QUrl.fromLocalFile(str(self.session.recorder.path)))

    def _save_as(self):
        if self._saved is None:
            return
        name = (self.name.text().strip() or "motor_test") + ".csv"
        target, _ = QFileDialog.getSaveFileName(self, "Save MATLAB CSV", name, "CSV (*.csv)")
        if target:
            try:
                shutil.copyfile(self._saved, Path(target))
                self.saved.setText(f"Saved for MATLAB: {target}")
            except OSError as exc:
                self.saved.setText(str(exc))
