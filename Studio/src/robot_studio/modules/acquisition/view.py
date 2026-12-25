"""Data Acquisition tab: review recorded runs and launch the qualified stationary capture."""
from datetime import datetime
from pathlib import Path

from PySide6.QtCore import QThread, Qt, Signal
from PySide6.QtWidgets import (
    QCheckBox, QComboBox, QFileDialog, QFormLayout, QGroupBox, QHBoxLayout, QLabel,
    QListWidget, QMessageBox, QPushButton, QSpinBox, QSplitter, QVBoxLayout, QWidget,
)

from ... import acquisition
from ..experiments.plot import Plot
from . import dataset


class CaptureThread(QThread):
    """Runs the same code path as the command-line tool, on its own serial connection."""
    outcome = Signal(int, str)

    def __init__(self, port, node, output, options, parent=None):
        super().__init__(parent)
        self.arguments, self.options, self.output = (port, node, output), options, output

    def run(self):
        try:
            code, message = acquisition.run(*self.arguments, **self.options), ""
        except Exception as exc:  # any failure must reach the operator
            code, message = 1, str(exc) or type(exc).__name__
        self.outcome.emit(code, message)


def capture_options(rate, seconds, aligned, prepare_disable, inhibited):
    """Same constraints as `python -m robot_studio.acquisition --stream --hybrid`."""
    if not inhibited:
        raise ValueError("Confirm independent physical torque inhibition first")
    duration_ms = seconds * 1000
    if aligned and duration_ms + 2000 // rate > acquisition.STREAM_MAX_MS:
        duration_ms = acquisition.STREAM_MAX_MS - 1000
    return dict(capture=True, hybrid=True, stream=True, aligned=aligned, rate=rate,
                duration_ms=duration_ms, timer=(3, 1000 // rate),
                prepare_disable=prepare_disable, torque_inhibited=True)


class AcquisitionView(QWidget):
    running_changed = Signal()

    def __init__(self):
        super().__init__()
        self.current = None
        self.thread = None
        self._port, self._blocked = "", False
        self.root = Path.cwd()
        layout = QHBoxLayout(self)
        split = QSplitter(Qt.Orientation.Horizontal)
        layout.addWidget(split)

        left = QWidget()
        side = QVBoxLayout(left)
        capture = QGroupBox("New stationary capture (no motion)")
        form = QFormLayout(capture)
        self.node = QSpinBox()
        self.node.setRange(1, 126)
        self.node.setValue(5)
        self.rate = QComboBox()
        for hz in acquisition.HYBRID_RATES:
            self.rate.addItem(f"{hz} Hz", hz)
        self.rate.setCurrentIndex(self.rate.count() - 1)
        self.seconds = QSpinBox()
        self.seconds.setRange(1, acquisition.STREAM_MAX_MS // 1000)
        self.seconds.setValue(10)
        self.seconds.setSuffix(" s")
        self.aligned = QCheckBox("Align groups to position/velocity PDO")
        self.aligned.setChecked(True)
        self.prepare_disable = QCheckBox("Allow one guarded disable if needed")
        self.inhibited = QCheckBox("Motor torque is physically inhibited")
        self.start = QPushButton("Start capture")
        self.state = QLabel()
        self.state.setWordWrap(True)
        form.addRow("Node", self.node)
        form.addRow("Rate", self.rate)
        form.addRow("Duration", self.seconds)
        for widget in (self.aligned, self.prepare_disable, self.inhibited, self.start, self.state):
            form.addRow(widget)
        side.addWidget(capture)
        self.folder_button = QPushButton("Choose dataset folder…")
        self.runs = QListWidget()
        side.addWidget(self.folder_button)
        side.addWidget(self.runs, 1)
        split.addWidget(left)

        right = QWidget()
        review = QVBoxLayout(right)
        self.verdict = QLabel("No dataset selected")
        self.verdict.setWordWrap(True)
        self.details = QLabel()
        self.details.setTextInteractionFlags(Qt.TextInteractionFlag.TextSelectableByMouse)
        row = QHBoxLayout()
        self.signal = QComboBox()
        for name, (label, *_) in dataset.SIGNALS.items():
            self.signal.addItem(label, name)
        self.converted = QCheckBox("Apply documented scaling (unverified)")
        row.addWidget(self.signal)
        row.addWidget(self.converted)
        row.addStretch()
        self.plot = Plot(show_legend=False)
        self.matlab = QLabel()
        self.matlab.setTextInteractionFlags(Qt.TextInteractionFlag.TextSelectableByMouse)
        self.matlab.setWordWrap(True)
        review.addWidget(self.verdict)
        review.addWidget(self.details)
        review.addLayout(row)
        review.addWidget(self.plot, 1)
        review.addWidget(self.matlab)
        split.addWidget(right)
        split.setStretchFactor(1, 1)

        self.folder_button.clicked.connect(self._choose)
        self.runs.currentRowChanged.connect(self._select)
        self.signal.currentIndexChanged.connect(self._draw)
        self.converted.toggled.connect(self._draw)
        self.inhibited.toggled.connect(self._controls)
        self.start.clicked.connect(self._start)
        self._folders = []
        self._draw()
        self._controls()

    @property
    def running(self):
        return self.thread is not None

    def set_context(self, port, blocked):
        self._port, self._blocked = port, blocked
        self._controls()

    def _controls(self):
        ready = bool(self._port) and not self._blocked and not self.running
        self.start.setEnabled(ready and self.inhibited.isChecked())
        if self.running:
            return
        if self._blocked:
            self.state.setText("Disconnect Studio first: a capture needs the serial port to itself.")
        elif not self._port:
            self.state.setText("No serial port found.")
        elif not self.state.text().startswith("Finished"):
            self.state.setText(f"Uses {self._port}. There is no cancel button: runs end "
                               "on their own so that the PDO timer is restored.")

    def open_root(self, root):
        self.root = Path(root)
        try:
            self._folders = dataset.find(self.root)
        except OSError as exc:
            self._folders = []
            self.verdict.setText(str(exc))
        self.runs.clear()
        self.runs.addItems([path.name for path in self._folders])
        if self._folders:
            self.runs.setCurrentRow(len(self._folders) - 1)

    def _choose(self):
        chosen = QFileDialog.getExistingDirectory(self, "Dataset folder", str(self.root))
        if chosen:
            self.open_root(chosen)

    def _select(self, row):
        if not 0 <= row < len(self._folders):
            return
        try:
            self.current = dataset.load(self._folders[row])
            problems = self.current.problems
            self.verdict.setText(
                "Data complete (this does not certify the CAN bus or units)" if not problems
                else "Incomplete: " + "; ".join(problems))
            self.details.setText("\n".join(f"{k}: {v}" for k, v in self.current.summary()))
            self.matlab.setText(f'MATLAB: [data, quality] = import_acquisition("{self.current.folder}");')
            self._draw()
        except (OSError, ValueError, KeyError, TypeError) as exc:
            self.current = None
            self.verdict.setText(f"Cannot read dataset: {exc}")
            self.details.clear()
            self.matlab.clear()
            self._draw()

    def _draw(self, *_):
        name = self.signal.currentData()
        label, divisor, unit = dataset.SIGNALS[name]
        converted = self.converted.isChecked()
        if divisor:
            unit = unit if converted else "raw"
        series = []
        if self.current is not None:
            try:
                series = [(label, run, "solid") for run in self.current.segments(name, converted)]
            except (ValueError, KeyError, TypeError) as exc:
                self.verdict.setText(f"Cannot plot {label.lower()}: {exc}")
        self.plot.draw(series, "Time since capture start (s)", f"{label} ({unit})",
                       (str(self.current and self.current.folder), name, converted),
                       empty="No valid samples to plot")

    def _start(self):
        try:
            options = capture_options(self.rate.currentData(), self.seconds.value(),
                                      self.aligned.isChecked(), self.prepare_disable.isChecked(),
                                      self.inhibited.isChecked())
        except ValueError as exc:
            self.state.setText(str(exc))
            return
        answer = QMessageBox.question(
            self, "Start stationary capture",
            f"Node {self.node.value()} on {self._port}. Confirm the motor is secured and torque is "
            "physically inhibited. This temporarily changes the TPDO3 timer"
            + (" and may send one guarded disable" if options["prepare_disable"] else "") + ".",
            QMessageBox.StandardButton.Yes | QMessageBox.StandardButton.No,
            QMessageBox.StandardButton.No)
        if answer != QMessageBox.StandardButton.Yes:
            return
        root = self.root if self.root.is_dir() else Path.cwd()
        output = root / f"aq-j{self.node.value()}-{datetime.now():%Y%m%d-%H%M%S}"
        self.thread = CaptureThread(self._port, self.node.value(), output, options, self)
        self.thread.outcome.connect(self._finished)
        self.state.setText(f"Capturing into {output.name}…")
        self._controls()
        self.running_changed.emit()
        self.thread.start()

    def _finished(self, code, message):
        thread, self.thread = self.thread, None
        thread.wait()
        output = thread.output
        thread.deleteLater()
        result = "completed" if code == 0 else "ended early"
        self.state.setText(f"Finished: capture {result}. {message}".strip())
        # Require a fresh confirmation before every run.
        self.inhibited.setChecked(False)
        self.open_root(output.parent)
        if output in self._folders:
            self.runs.setCurrentRow(self._folders.index(output))
        self._controls()
        self.running_changed.emit()
