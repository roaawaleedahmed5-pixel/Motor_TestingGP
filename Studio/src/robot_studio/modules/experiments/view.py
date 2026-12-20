"""Integrated fixed-run capture, offline setup, results and history."""
import csv
import json
from collections import deque
from pathlib import Path

from PySide6.QtCore import QSignalBlocker, Qt, QTimer, Signal
from PySide6.QtWidgets import (
    QAbstractItemView, QCheckBox, QComboBox, QFileDialog, QFormLayout, QHBoxLayout,
    QInputDialog, QLabel, QLineEdit, QListWidget, QListWidgetItem, QPlainTextEdit,
    QPushButton, QScrollArea, QSpinBox, QSplitter, QTabWidget, QVBoxLayout, QWidget,
)

from . import storage
from .plot import Plot
from .profiles import preview, regression_profile, waypoint_csv

SIGNALS = {
    "Position (counts)": ("actual_position", "reference_position", "position_time_us"),
    "Velocity (raw)": ("actual_velocity", "reference_velocity", "velocity_time_us"),
    "Voltage (raw)": ("voltage_raw", None, "voltage_time_us"),
    "Current (raw)": ("current_raw", None, None),
    "Statusword": ("statusword", None, "status_time_us"),
}


class ExperimentsView(QWidget):
    clear_token = Signal()
    end_session = Signal()

    def __init__(self, session, mode_view):
        super().__init__()
        self.session = session
        self.mode_view = mode_view
        self._plot_revision = 0
        self._drawn_revision = None
        self._offline_revision = 0
        self._replays = []
        self._last_recorder = None
        self._selection_path = None

        layout = QVBoxLayout(self)
        self.context = QLabel()
        self.context.setWordWrap(True)
        self.notice = QLabel()
        self.notice.setWordWrap(True)
        layout.addWidget(self.context)
        layout.addWidget(self.notice)
        self.tabs = QTabWidget()
        layout.addWidget(self.tabs)
        self._build_setup()
        self._build_live()
        self._build_results()
        self._build_history()
        self.mode_view.mode.currentIndexChanged.connect(self._sync_mode)
        self._sync_mode()
        self._load_history()
        self._timer = QTimer(self)
        self._timer.setInterval(250)
        self._timer.timeout.connect(self._refresh)
        self._timer.start()

    def _build_setup(self):
        self.setup = QWidget()
        layout = QVBoxLayout(self.setup)
        configuration = QWidget()
        setup = QVBoxLayout(configuration)
        form = QFormLayout()
        form.setRowWrapPolicy(QFormLayout.RowWrapPolicy.WrapLongRows)
        self.mode = QComboBox()
        for index in range(self.mode_view.mode.count()):
            self.mode.addItem(self.mode_view.mode.itemText(index), self.mode_view.mode.itemData(index))
        self.mode.currentIndexChanged.connect(self.mode_view.mode.setCurrentIndex)
        form.addRow("Fixed regression", self.mode)
        self.record = QCheckBox("Record the next fixed regression")
        self.run_name = QLineEdit()
        self.run_name.setMaxLength(100)
        self.notes = QLineEdit()
        self.notes.setMaxLength(1000)
        form.addRow(self.record)
        form.addRow("Run name", self.run_name)
        form.addRow("Notes and load condition", self.notes)
        setup.addLayout(form)
        controls = QHBoxLayout()
        self.prepare = QPushButton("Prepare")
        self.start = QPushButton("Start")
        self.stop = QPushButton("Stop")
        self.end = QPushButton("End session")
        self.prepare.clicked.connect(self._prepare_recording)
        self.start.clicked.connect(self.mode_view.start_button.click)
        self.stop.clicked.connect(self.mode_view.stop_button.click)
        self.end.clicked.connect(self.end_session.emit)
        for button in (self.prepare, self.start, self.stop, self.end):
            controls.addWidget(button)
        setup.addLayout(controls)
        self.fixed_profile = QLabel()
        self.fixed_profile.setWordWrap(True)
        setup.addWidget(self.fixed_profile)
        fixed_preview = QPushButton("Plot selected fixed profile")
        fixed_preview.clicked.connect(self._preview_fixed)
        setup.addWidget(fixed_preview)
        note = QLabel("Configure the motor and settling in Mode Testing. Stop is a software request.")
        note.setWordWrap(True)
        setup.addWidget(note)

        offline = QWidget()
        offline_layout = QVBoxLayout(offline)
        offline_layout.addWidget(QLabel("Custom profiles · offline preview"))
        self.definition = QPlainTextEdit(
            '{"mode":7,"unit":"counts","initial":0,"steps":[\n'
            '  {"duration_ms":2000,"target":1000}, {"duration_ms":2000,"target":0}\n'
            ']}')
        self.definition.setMaximumHeight(108)
        offline_layout.addWidget(self.definition)
        buttons = QHBoxLayout()
        for label, action in (("Preview custom profile", self._preview), ("Import waypoint CSV", self._import)):
            button = QPushButton(label)
            button.clicked.connect(action)
            buttons.addWidget(button)
        self.preview_note = QLabel()
        self.preview_note.setWordWrap(True)
        offline_layout.addLayout(buttons)
        offline_layout.addWidget(self.preview_note)
        self.preview_plot = Plot()
        setup.addWidget(offline)
        setup.addStretch()
        scroll = QScrollArea()
        scroll.setWidgetResizable(True)
        scroll.setWidget(configuration)
        split = QSplitter(Qt.Orientation.Horizontal)
        split.addWidget(scroll)
        split.addWidget(self.preview_plot)
        split.setStretchFactor(1, 1)
        split.setSizes([420, 530])
        layout.addWidget(split)
        self.tabs.addTab(self.setup, "Setup")

    def _build_live(self):
        live = QWidget()
        layout = QVBoxLayout(live)
        controls = QHBoxLayout()
        self.basis = QComboBox()
        self.basis.addItems(("Firmware acquisitions", "Host status snapshots", "Shutdown observations"))
        self.signal = QComboBox()
        self.signal.addItems((*SIGNALS, "Position error (counts)", "Velocity error (raw)", "Sampling interval (ms)"))
        self.autoscroll = QCheckBox("Auto range")
        self.autoscroll.setChecked(True)
        self.pause = QCheckBox("Pause plot")
        self.show_actual = QCheckBox("Observed")
        self.show_actual.setChecked(True)
        self.show_reference = QCheckBox("Reference")
        self.show_reference.setChecked(True)
        self.visible_window = QSpinBox()
        self.visible_window.setRange(0, 300)
        self.visible_window.setSpecialValueText("Full run")
        self.visible_window.setSuffix(" s")
        reset = QPushButton("Reset view")
        reset.clicked.connect(self._reset_plot)
        for widget in (self.basis, self.signal, self.visible_window, reset):
            controls.addWidget(widget)
        controls.addStretch()
        layout.addLayout(controls)
        display = QHBoxLayout()
        for widget in (self.autoscroll, self.pause, self.show_actual, self.show_reference):
            display.addWidget(widget)
        display.addStretch()
        layout.addLayout(display)
        self.plot = Plot()
        self.plot.navigated.connect(self._manual_range)
        layout.addWidget(self.plot)
        self.plot_note = QLabel()
        self.plot_note.setWordWrap(True)
        layout.addWidget(self.plot_note)
        for widget in (self.basis, self.signal, self.visible_window, self.autoscroll,
                       self.pause, self.show_actual, self.show_reference):
            signal = (widget.currentIndexChanged if isinstance(widget, QComboBox)
                      else widget.valueChanged if isinstance(widget, QSpinBox) else widget.toggled)
            signal.connect(self._reset_plot)
        self.tabs.addTab(live, "Live & replay")

    def _build_results(self):
        results = QWidget()
        layout = QVBoxLayout(results)
        controls = QHBoxLayout()
        self.window_start = QLineEdit("0")
        self.window_end = QLineEdit()
        self.window_start.setPlaceholderText("Start (host s)")
        self.window_end.setPlaceholderText("End (host s)")
        window = QPushButton("Analyze host-time interval")
        window.clicked.connect(self._analyze_window)
        for widget in (self.window_start, self.window_end, window):
            controls.addWidget(widget)
        layout.addLayout(controls)
        self.results = QPlainTextEdit(readOnly=True)
        self.timeline = QPlainTextEdit(readOnly=True)
        self.timeline.setMaximumBlockCount(800)
        self.timeline.setLineWrapMode(QPlainTextEdit.LineWrapMode.NoWrap)
        split = QSplitter(Qt.Orientation.Vertical)
        split.addWidget(self.results)
        split.addWidget(self.timeline)
        layout.addWidget(split)
        self.tabs.addTab(results, "Results & timeline")

    def _build_history(self):
        panel = QWidget()
        layout = QVBoxLayout(panel)
        self.filter = QLineEdit()
        self.filter.setPlaceholderText("Filter by name, node, mode, date, type or result")
        self.filter.textChanged.connect(self._load_history)
        layout.addWidget(self.filter)
        self.history = QListWidget()
        self.history.setSelectionMode(QAbstractItemView.SelectionMode.ExtendedSelection)
        layout.addWidget(self.history)
        buttons = QHBoxLayout()
        for label, action in (("Replay / compare", self._replay), ("Open results", self._history_results),
                              ("Export", self._export), ("Copy setup", self._copy_setup),
                              ("Add note", self._annotate), ("Refresh", self._load_history)):
            button = QPushButton(label)
            button.clicked.connect(action)
            buttons.addWidget(button)
        layout.addLayout(buttons)
        self.tabs.addTab(panel, "History")

    def _prepare_recording(self):
        self.record.setChecked(True)
        self.mode_view.prepare_button.click()

    def set_context(self, node, connected, busy, state, capabilities):
        capability = "Firmware telemetry" if "MODE_OBSERVE1" in capabilities else "Legacy status capture"
        self.context.setText(f"{'Connected' if connected else 'Disconnected'} | "
                             f"Node {node if node is not None else '—'} | {capability}")
        self.mode.setEnabled(self.mode_view.mode.isEnabled())
        for primary, button in ((self.mode_view.prepare_button, self.prepare),
                                (self.mode_view.start_button, self.start),
                                (self.mode_view.stop_button, self.stop)):
            button.setEnabled(primary.isEnabled())
            button.setToolTip(primary.toolTip())
        self.end.setEnabled(connected and not busy and state in (1, 2, 5, 6, 7))

    def _sync_mode(self):
        self.mode.setCurrentIndex(self.mode_view.mode.currentIndex())
        mode = self.mode.currentData()
        _, points = regression_profile(mode)
        if mode == 7:
            text = "Nominal relative profile · 9.6 s · ±16384 counts"
        else:
            targets = ", ".join(str(point.value) for point in points)
            text = ("Requested velocity (raw): " if mode == 3 else
                    "Position offsets, then two relative deltas (counts): ") + targets
        self.fixed_profile.setText(text)

    def _preview_fixed(self):
        mode = self.mode.currentData()
        unit, points = regression_profile(mode)
        scale = 1000 if mode == 7 else 1
        self._offline_revision += 1
        self.preview_note.setText("Fixed regression preview. Timing for Modes 1 and 3 depends on drive response."
                                  if mode != 7 else "Fixed Mode 7 reference relative to the firmware origin.")
        self.preview_plot.draw([("Fixed request", [(p.time_ms / scale, p.value) for p in points], mode == 7)],
                               "Time (s)" if mode == 7 else "Step", unit, self._offline_revision)

    def _preview(self):
        try:
            if len(self.definition.toPlainText()) > 65_536:
                raise ValueError("Profile JSON exceeds 64 KiB")
            definition = json.loads(self.definition.toPlainText())
            points, summary = preview(definition)
        except (ValueError, RecursionError) as exc:
            self.preview_note.setText(str(exc))
            self.preview_plot.draw([], "", "", None)
            return
        self._offline_revision += 1
        self.preview_note.setText(f"{summary['duration_ms'] / 1000:g} s · {definition['unit']} · "
                                  "Custom execution requires a qualified firmware envelope.")
        self.preview_plot.draw([("Requested preview", [(p.time_ms / 1000, p.value) for p in points], True)],
                               "Planned time (s)", definition["unit"], self._offline_revision)

    def _import(self):
        filename, _ = QFileDialog.getOpenFileName(self, "Import waypoint table", "", "CSV (*.csv)")
        if filename:
            try:
                self.definition.setPlainText(json.dumps(waypoint_csv(filename), indent=2))
                self._preview()
            except (OSError, ValueError, csv.Error) as exc:
                self.preview_note.setText(str(exc))

    def _load_history(self):
        self.history.clear()
        query = self.filter.text().casefold().split()
        for path, entry in storage.history(self.session.root):
            result = (entry.get("firmware_result") or {}).get("state", "interrupted")
            text = (f"{entry['created_at'][:19]} | {entry['name']} | Node {entry['node']} | "
                    f"Mode {entry['mode']} | {entry['type']} | {result} / {entry['capture_state']}")
            if all(word in text.casefold() for word in query):
                item = QListWidgetItem(text)
                item.setData(Qt.ItemDataRole.UserRole, str(path))
                self.history.addItem(item)

    def _selected(self):
        return [Path(item.data(Qt.ItemDataRole.UserRole)) for item in self.history.selectedItems()]

    def _replay(self):
        selected = self._selected()
        if not selected:
            return
        try:
            self._replays = [
                (path.name[:8], storage.json_file(path / "manifest.json")["host_monotonic_origin_ns"],
                 deque(storage.iter_samples(path), maxlen=3600)) for path in selected[:4]
            ]
            self.tabs.setCurrentIndex(1)
            self._reset_plot()
        except (OSError, ValueError, KeyError) as exc:
            self.notice.setText(str(exc))

    def _show_results(self, path):
        self._selection_path = path
        manifest = storage.json_file(path / "manifest.json")
        report = path / "metrics.json"
        metrics = storage.json_file(report) if report.is_file() else {
            "capture_state": manifest["capture_state"], "firmware_result": manifest["firmware_result"]}
        self.results.setPlainText(json.dumps(metrics, indent=2))
        self._show_timeline(storage.iter_events(path), manifest["host_monotonic_origin_ns"])

    def _show_timeline(self, events, origin):
        self.timeline.setPlainText("\n".join(
            f"{(event['host_monotonic_ns'] - origin) / 1e9:8.3f} s  {event['type']}  "
            + "  ".join([*event.get("labels", ()), *(
                f"{key}={value}" for key, value in event.get("fields", {}).items())])
            for event in deque(events, maxlen=800)))

    def _history_results(self):
        if paths := self._selected():
            try:
                self._show_results(paths[0])
                self.tabs.setCurrentIndex(2)
            except (OSError, ValueError, KeyError) as exc:
                self.notice.setText(str(exc))

    def _analyze_window(self):
        if self._selection_path is None:
            return
        try:
            start, end = float(self.window_start.text()), float(self.window_end.text())
            if not 0 <= start < end < float("inf"):
                raise ValueError("Enter finite, increasing host times in seconds.")
            path = self._selection_path
            terminal = storage.json_file(path / "manifest.json").get("firmware_result") or {}
            metrics = storage.analyze(path, terminal, (start, end))
            from uuid import uuid4
            storage.write_json(path / f"analysis-{uuid4().hex}.json", metrics)
            self.results.setPlainText(json.dumps(metrics, indent=2))
        except (OSError, ValueError) as exc:
            self.notice.setText(str(exc))

    def _export(self):
        selected = self._selected()
        if selected and (target := QFileDialog.getExistingDirectory(self, "Export experiment datasets")):
            for path in selected:
                try:
                    recorder = self.session.recorder
                    if recorder and path == recorder.path and not recorder.done.is_set():
                        raise ValueError("Wait until the active dataset has finished writing")
                    storage.export_run(path, target)
                except (OSError, ValueError) as exc:
                    self.notice.setText(str(exc))
                    return
            self.notice.setText(f"Exported {len(selected)} dataset(s) to {target}")

    def _copy_setup(self):
        if not (paths := self._selected()):
            return
        if self.session.capturing or self.mode_view.stop_button.isEnabled():
            self.notice.setText("End the active preparation or run before copying a setup.")
            return
        try:
            config = storage.json_file(paths[0] / "configuration.json")
            self.mode_view.invalidate_preparation()
            self.mode_view.mode.setCurrentIndex(self.mode.findData(config["mode"]))
            settings = config.get("requested_initialization") or {}
            for name, control in self.mode_view.inputs.items():
                if name in settings and (index := control.findData(settings[name])) >= 0:
                    control.setCurrentIndex(index)
            for name, value in (config.get("settling") or {}).items():
                self.mode_view.settling_inputs[name].setValue(value)
            self.run_name.setText(config["name"])
            self.notes.setText(config.get("notes", ""))
            self.record.setChecked(True)
            self.tabs.setCurrentIndex(0)
            self.notice.setText("Setup copied. Review configuration and prepare again.")
        except (OSError, KeyError, ValueError) as exc:
            self.notice.setText(str(exc))

    def _annotate(self):
        if paths := self._selected():
            note, accepted = QInputDialog.getText(self, "Annotate run", "Note")
            if accepted and note.strip():
                try:
                    storage.add_annotation(paths[0], note)
                    self.notice.setText("Annotation saved")
                except OSError as exc:
                    self.notice.setText(str(exc))

    def _manual_range(self):
        with QSignalBlocker(self.autoscroll):
            self.autoscroll.setChecked(False)

    def _reset_plot(self, *_):
        self._plot_revision += 1
        self._refresh_plot()

    def _refresh(self):
        if self.session.poll():
            self.clear_token.emit()
        recorder = self.session.recorder
        if recorder:
            if recorder.error:
                if self.session.capturing:
                    self.session.finish("interrupted", recorder.error)
                    self.clear_token.emit()
                self.notice.setText("Recording error: " + recorder.error)
            elif recorder.done.is_set() and recorder is not self._last_recorder:
                self._last_recorder = recorder
                self.notice.setText(f"Run {recorder.run_id[:8]} · {recorder.result['state']} · "
                                    f"{recorder.result['reason']} · {sum(recorder.drops.values())} host drops")
                self._load_history()
                try:
                    self._show_results(recorder.path)
                except (OSError, KeyError, ValueError) as exc:
                    self.notice.setText(str(exc))
            elif self.session.capturing:
                label = "Start requested" if self.session.start_requested else "Capturing preparation"
                if self.session.last_state:
                    label = " · ".join(self.session.last_state)
                self.notice.setText(f"Run {recorder.run_id[:8]} · {label} · {sum(recorder.drops.values())} host drops")
                if self.tabs.currentIndex() == 2:
                    self._show_timeline(self.session.events, recorder.origin_ns)
        self._refresh_plot()

    def follow_live(self):
        self._replays.clear()
        self._reset_plot()

    def _refresh_plot(self):
        key = (self.session.changed, self._plot_revision)
        if self.pause.isChecked() or key == self._drawn_revision:
            return
        self._drawn_revision = key
        basis = self.basis.currentIndex()
        label = self.signal.currentText()
        groups = self._replays
        if not groups and self.session.recorder:
            groups = [("", self.session.recorder.origin_ns, [sample.row() for sample in self.session.samples])]
        series = []
        for name, origin, rows in groups:
            actual, reference = self._points(rows, origin, basis, label)
            prefix = name + " " if name else ""
            if self.show_actual.isChecked():
                series.append((prefix + "Observed", actual, False))
            if self.show_reference.isChecked():
                series.append((prefix + "Command target / reference", reference, False))
        time_label = ("Firmware time since first observation (s)", "Host time since capture (s)",
                      "Firmware time since verified disable (s)")[basis]
        self.plot.draw(series, time_label, label, self._plot_revision,
                       self.autoscroll.isChecked(), self.visible_window.value())
        self.plot_note.setText("Scroll to zoom, drag to select a view, middle-drag to pan."
                               if any(points for _, points, _ in series) else "No observations for this signal and timebase.")

    @staticmethod
    def _points(rows, origin, basis, label):
        actual, reference = [], []
        first_stamp = None
        previous_stamp = None
        error = label in ("Position error (counts)", "Velocity error (raw)")
        rate = label == "Sampling interval (ms)"
        signal = ({"Position error (counts)": "Position (counts)", "Velocity error (raw)": "Velocity (raw)"}
                  .get(label, label))
        measured, requested, clock = SIGNALS.get(signal, SIGNALS["Position (counts)"])
        for row in rows:
            source = row["source"]
            if basis == 0 and source == "MODE_OBSERVE1":
                stamp = row.get(clock) if clock else row.get("firmware_time_us")
                if stamp not in (None, ""):
                    stamp = int(stamp)
                    if first_stamp is None:
                        first_stamp = stamp
                    x = (stamp - first_stamp) / 1e6
                    if row["validity"] != "fresh":
                        continue
                else:
                    continue
            elif basis == 1 and source == "MODE_STATE":
                x = (int(row["host_monotonic_ns"]) - origin) / 1e9
            elif basis == 2 and row.get("since_verified_disable_us") not in (None, ""):
                x = int(row["since_verified_disable_us"]) / 1e6
            else:
                continue
            value = row.get(measured)
            demand = row.get(requested) if requested else None
            if not error and measured == "actual_position" and demand in (None, ""):
                demand = row.get("target_position")
            if rate:
                if previous_stamp is not None and x > previous_stamp:
                    actual.append((x, (x - previous_stamp) * 1000))
                previous_stamp = x
            elif error:
                if value not in ("", None) and demand not in ("", None):
                    actual.append((x, int(demand) - int(value)))
            else:
                if value not in ("", None):
                    actual.append((x, int(value)))
                if demand not in ("", None):
                    reference.append((x, int(demand)))
        return actual, reference
