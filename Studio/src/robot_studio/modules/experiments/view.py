"""Motor Experiments & Analysis workspace."""
import csv
import json
from concurrent.futures import ThreadPoolExecutor
from datetime import datetime, timezone
from html import escape
from pathlib import Path
from time import monotonic_ns
from uuid import uuid4

from PySide6.QtCore import QItemSelectionModel, QSignalBlocker, Qt, QTimer, Signal
from PySide6.QtWidgets import (
    QAbstractItemView, QCheckBox, QComboBox, QFileDialog, QFormLayout, QGridLayout,
    QHBoxLayout, QHeaderView, QInputDialog, QLabel, QLineEdit, QPlainTextEdit,
    QPushButton, QScrollArea, QSpinBox, QSplitter, QTabWidget, QTableWidget,
    QTableWidgetItem, QVBoxLayout, QWidget,
)

from . import datasets, reporting, storage
from .plot import MEASURED, REFERENCE, Plot, trace_segments
from .profiles import preview, regression_profile, waypoint_csv
from .segment_editor import SegmentEditor

MEASURES = {
    "Position (counts)": ("actual_position", "reference_position", "position_time_us"),
    "Velocity (raw)": ("actual_velocity", "reference_velocity", "velocity_time_us"),
    "Current (raw)": ("current_raw", None, None),
    "Voltage (raw)": ("voltage_raw", None, "voltage_time_us"),
    "Statusword": ("statusword", None, "status_time_us"),
}
EXAMPLES = {
    1: [{"target": 1000, "duration_ms": 1500, "reference": "absolute"},
        {"target": 200, "duration_ms": 1000, "reference": "previous_target"}],
    3: [{"target": 30, "duration_ms": 2000, "ramp_ms": 650}, {"target": 0, "duration_ms": 1500, "ramp_ms": 650}],
    7: [{"target": 1000, "duration_ms": 1800}, {"target": -500, "duration_ms": 2000},
        {"target": 0, "duration_ms": 1600}],
}


def button(text, action):
    widget = QPushButton(text)
    widget.clicked.connect(action)
    return widget


def label(text=""):
    widget = QLabel(text)
    widget.setWordWrap(True)
    return widget


def table(headers):
    widget = QTableWidget(0, len(headers))
    widget.setHorizontalHeaderLabels(headers)
    widget.verticalHeader().hide()
    widget.setAlternatingRowColors(True)
    widget.setEditTriggers(QAbstractItemView.EditTrigger.NoEditTriggers)
    widget.setSelectionBehavior(QAbstractItemView.SelectionBehavior.SelectRows)
    widget.horizontalHeader().setStretchLastSection(True)
    return widget


def put_rows(widget, rows):
    rows = list(rows)
    widget.setRowCount(len(rows))
    for row, values in enumerate(rows):
        for column, value in enumerate(values):
            item = QTableWidgetItem()
            if type(value) in (int, float):
                item.setData(Qt.ItemDataRole.DisplayRole, value)
            else:
                item.setText(reporting.display(value))
            widget.setItem(row, column, item)


class ExperimentsView(QWidget):
    clear_token = Signal()
    end_session = Signal()

    def __init__(self, session, mode_view):
        super().__init__()
        self.session = session
        self.mode_view = mode_view
        self._replays = []
        self._open_paths = []
        self._reports = []
        self._last_recorder = None
        self._selection_path = None
        self._context = (None, False, False, 0, set())
        self._plot_revision = 0
        self._drawn = None
        self._rendered_basis = 0
        self._drafts = {}
        self._setup_mode = 0
        self._job = None
        self._pool = ThreadPoolExecutor(max_workers=1, thread_name_prefix="experiment-offline")
        layout = QVBoxLayout(self)
        self.context, self.notice = label(), label()
        self.notice.hide()
        layout.addWidget(self.context)
        layout.addWidget(self.notice)
        self.tabs = QTabWidget()
        layout.addWidget(self.tabs)
        self._setup()
        self._live()
        self._results()
        self._history()
        self.mode_view.mode.currentIndexChanged.connect(self._sync_mode)
        self._change_profile()
        self._sync_mode()
        self._load_history()
        self._timer = QTimer(self, interval=250)
        self._timer.timeout.connect(self._refresh)
        self._timer.start()

    def _message(self, text):
        self.notice.setText(text)
        self.notice.setVisible(bool(text))

    def _setup(self):
        page = QWidget()
        layout = QVBoxLayout(page)
        bar = QHBoxLayout()
        self.kind = QComboBox()
        for name, mode in (("Fixed regression", 0), ("Custom position", 1), ("Custom velocity", 3),
                           ("Custom interpolated position", 7)):
            self.kind.addItem(name, mode)
        self.qualification = label()
        bar.addWidget(QLabel("Experiment type"))
        bar.addWidget(self.kind, 1)
        bar.addWidget(self.qualification, 1)
        layout.addLayout(bar)
        content = QWidget()
        options = QVBoxLayout(content)
        self.fixed = QWidget()
        form = QFormLayout(self.fixed)
        form.setContentsMargins(0, 0, 0, 0)
        form.setRowWrapPolicy(QFormLayout.RowWrapPolicy.WrapLongRows)
        self.mode = QComboBox()
        for index in range(self.mode_view.mode.count()):
            self.mode.addItem(self.mode_view.mode.itemText(index), self.mode_view.mode.itemData(index))
        self.mode.currentIndexChanged.connect(self.mode_view.mode.setCurrentIndex)
        self.record = QCheckBox("Record experiments")
        self.record.setChecked(True)
        self.run_name, self.notes = QLineEdit(maxLength=100), QLineEdit(maxLength=1000)
        form.addRow("Mode", self.mode)
        form.addRow(self.record)
        form.addRow("Run name", self.run_name)
        form.addRow("Notes and load", self.notes)
        self.initialize = button("Initialize motor", self.mode_view.initialize_button.click)
        self.prepare = button("Prepare", self.mode_view.prepare_button.click)
        self.start = button("Start", self.mode_view.start_button.click)
        self.stop = button("Stop", self.mode_view.stop_button.click)
        self.end = button("End session", self.end_session.emit)
        action_row = QGridLayout()
        for index, item in enumerate((self.initialize, self.prepare, self.start, self.stop, self.end)):
            action_row.addWidget(item, index//3, index%3)
        form.addRow(action_row)
        toggle = QCheckBox("Motor and settling settings")
        form.addRow(toggle)
        panel = QWidget()
        self._mirrors, self._settling_widgets = [], []
        settings = QFormLayout(panel)
        names = ("Supply profile (V)", "Motor heartbeat (ms)", "Consumer timeout (ms)",
                 "Current limit (raw)", "Profile velocity (raw)", "Profile acceleration (raw)",
                 "Settling timeout (ms)", "Settling samples", "Settling interval (ms)")
        originals = (*self.mode_view.inputs.values(), *self.mode_view.settling_inputs.values())
        for name, original in zip(names, originals):
            heading = QLabel(name)
            if isinstance(original, QComboBox):
                copy = QComboBox()
                copy.addItems([original.itemText(i) for i in range(original.count())])
                copy.setCurrentIndex(original.currentIndex())
                copy.currentIndexChanged.connect(original.setCurrentIndex)
                original.currentIndexChanged.connect(copy.setCurrentIndex)
            else:
                copy = QSpinBox()
                copy.setRange(original.minimum(), original.maximum())
                copy.setValue(original.value())
                copy.setSingleStep(original.singleStep())
                copy.valueChanged.connect(original.setValue)
                original.valueChanged.connect(copy.setValue)
                self._settling_widgets.extend((heading, copy))
            settings.addRow(heading, copy)
            self._mirrors.append((original, copy))
        form.addRow(panel)
        panel.hide()
        toggle.toggled.connect(panel.setVisible)
        self.fixed_profile = label()
        form.addRow(self.fixed_profile)
        options.addWidget(self.fixed)
        self.custom = QWidget()
        editor = QVBoxLayout(self.custom)
        editor.setContentsMargins(0, 0, 0, 0)
        self.initial_label = QLabel()
        self.initial = QSpinBox()
        self.repeats = QSpinBox(minimum=1, maximum=20)
        fields = QFormLayout()
        fields.addRow(self.initial_label, self.initial)
        fields.addRow("Repeats", self.repeats)
        self.travel_limit = QLineEdit(placeholderText="Default preview limit")
        self.travel_label = QLabel("Maximum travel (counts)")
        fields.addRow(self.travel_label, self.travel_limit)
        editor.addLayout(fields)
        self.custom_help = label()
        editor.addWidget(self.custom_help)
        self.segments = SegmentEditor()
        editor.addWidget(self.segments)
        self.import_csv = button("Import waypoint CSV", self._import)
        editor.addWidget(self.import_csv)
        self.preview_note = label()
        editor.addWidget(self.preview_note)
        options.addWidget(self.custom)
        options.addStretch()
        scroll = QScrollArea(widgetResizable=True)
        scroll.setWidget(content)
        self.preview_plot, self.preview_velocity = Plot(), Plot()
        plots = QSplitter(Qt.Orientation.Vertical)
        plots.addWidget(self.preview_plot)
        plots.addWidget(self.preview_velocity)
        self.preview_split = plots
        split = QSplitter(Qt.Orientation.Horizontal)
        split.addWidget(scroll)
        split.addWidget(plots)
        split.setSizes([360, 620])
        layout.addWidget(split, 1)
        self._preview_timer = QTimer(self, singleShot=True, interval=170)
        self._preview_timer.timeout.connect(self._preview)
        for changed in (self.segments.changed, self.initial.valueChanged, self.repeats.valueChanged,
                        self.travel_limit.textChanged):
            changed.connect(lambda *_: self._preview_timer.start())
        self.kind.currentIndexChanged.connect(self._change_profile)
        self.tabs.addTab(page, "Experiment Setup")

    def _change_profile(self, *_):
        if self._setup_mode:
            try:
                self._drafts[self._setup_mode] = (self.segments.definition(), self.initial.value(),
                                                 self.repeats.value(), self.travel_limit.text())
            except ValueError:
                pass
        mode = self.kind.currentData()
        self._setup_mode = mode
        self.fixed.setVisible(not mode)
        self.custom.setVisible(bool(mode))
        self.preview_velocity.setVisible(mode == 7)
        if mode == 7:
            self.preview_split.setSizes([240, 240])
        self.qualification.setText("Existing firmware checks apply" if not mode else "Offline only · Live authorization unavailable")
        if mode:
            units = "velocity_raw" if mode == 3 else "counts"
            mode_help = {
                1: "Position targets in counts. Set reference to absolute, previous_target, or experiment_start.",
                3: "Velocity targets in raw units. Set ramp_ms to plan transitions.",
                7: "Smooth position segments in counts. Use even durations in ms, or import waypoints.",
            }
            self.custom_help.setText(mode_help[mode])
            draft, initial, repeats, limit = self._drafts.get(mode, (EXAMPLES[mode], 0, 1, ""))
            self.initial_label.setText(f"Initial {'velocity' if mode == 3 else 'position'} ({units})")
            self.initial.setRange(*((-32768, 32767) if mode == 3 else (-(2**31), 2**31-1)))
            self.initial.setValue(initial)
            self.repeats.setValue(repeats)
            self.travel_limit.setText(limit)
            self.travel_label.setVisible(mode != 3)
            self.travel_limit.setVisible(mode != 3)
            self.segments.populate(mode, draft)
            self.import_csv.setVisible(mode == 7)
        self._preview()
        self.set_context(*self._context)

    def _sync_mode(self):
        with QSignalBlocker(self.mode):
            self.mode.setCurrentIndex(self.mode_view.mode.currentIndex())
        if not self._setup_mode:
            self._preview()
        self.set_context(*self._context)

    def _preview(self):
        mode = self._setup_mode
        if not mode:
            fixed = self.mode.currentData()
            unit, points = regression_profile(fixed)
            if fixed == 1:
                series = [("Absolute offsets from start", trace_segments([(p.time_ms, p.value, i) for i, p in enumerate(points[:8])], 1, staircase=True)[0], "line", REFERENCE[0]),
                          ("Relative deltas from actual", trace_segments([(p.time_ms, p.value, i) for i, p in enumerate(points[8:])], 1, staircase=True)[0], "line", REFERENCE[2])]
                note = "Discrete requests · Steps 1–8 are offsets from start. Steps 9–10 are relative deltas."
            else:
                scale = 1000 if fixed == 7 else 1
                values = [(p.time_ms/scale, p.value) for p in points]
                if fixed == 3:
                    values = trace_segments([(x, y, i) for i, (x, y) in enumerate(values)], 1, staircase=True)[0]
                series = [("Requested", values, "line", REFERENCE[0])]
                note = "9.6 s · 4,800 cycles · Nominal position offset" if fixed == 7 else "Discrete velocity requests · Duration depends on drive response."
            self.fixed_profile.setText(note)
            self.preview_plot.draw(series, "Planned time (s)" if fixed == 7 else "Step",
                                   unit, object(), integer_axis=fixed != 7)
            return
        try:
            config = {"mode": mode, "initial": self.initial.value(), "repeats": self.repeats.value(),
                      "unit": "velocity_raw" if mode == 3 else "counts", "steps": self.segments.definition()}
            if mode != 3 and self.travel_limit.text().strip():
                config["preview_max_travel"] = int(self.travel_limit.text())
            points, summary = preview(config)
        except (ValueError, RecursionError) as exc:
            self.preview_note.setText(str(exc))
            for plot in (self.preview_plot, self.preview_velocity):
                plot.draw([], "", "", None, empty="Enter a valid profile")
            return
        info = [f"{summary['duration_ms']/1000:g} s"]
        if mode != 3:
            info.extend((f"Displacement {summary['displacement_counts']} counts",
                         f"Travel {summary['position_travel_counts']} counts"))
        else:
            info.append("Position and travel require verified scaling")
        if "preview_max_travel" in config:
            info.append(f"Preview limit {config['preview_max_travel']} counts")
        if (peak := summary["peak_reference_rate_per_s"]) is not None:
            info.append(f"Peak rate {peak:.4g} {'counts/s' if mode == 7 else 'raw/s'}")
        if (accel := summary["peak_segment_acceleration_counts_s2"]) is not None:
            info.append(f"Peak acceleration {accel:.4g} counts/s²")
        self.preview_note.setText(" · ".join(info))
        xy = [(p.time_ms/1000, p.value) for p in (points[1:] if mode == 1 else points)]
        self.preview_plot.draw([("Requested", xy, "line", REFERENCE[0])],
                               "Planned time (s)", "Velocity (raw)" if mode == 3 else "Position (counts)", object())
        if mode == 7:
            velocity = [((x+xp)/2, (y-yp)/(x-xp)) for (xp, yp), (x, y) in zip(xy, xy[1:]) if x > xp]
            self.preview_velocity.draw([("Estimated reference velocity", velocity, "line", REFERENCE[0])],
                                       "Planned time (s)", "Velocity (counts/s)", object())
            self.preview_velocity.set_time_range(*self.preview_plot.time_range())

    def _import(self):
        filename, _ = QFileDialog.getOpenFileName(self, "Import waypoint table", "", "CSV (*.csv)")
        if filename:
            try:
                config = waypoint_csv(filename)
                self.initial.setValue(config.pop("initial"))
                self.segments.populate(7, config["steps"])
                self._preview()
            except (OSError, ValueError, csv.Error) as exc:
                self.preview_note.setText(str(exc))

    def set_context(self, node, connected, busy, state, capabilities):
        was_connected = self._context[1]
        self._context = (node, connected, busy, state, capabilities)
        capability = ("Firmware telemetry (Mode 1/3 up to 20 Hz)" if "MODE_OBSERVE20" in capabilities
                      else "Firmware telemetry" if "MODE_OBSERVE1" in capabilities else "Legacy status capture")
        self.context.setText(f"Connected · Node {reporting.display(node)} · {capability}" if connected
                             else "Disconnected · Offline profiles, replay and demonstrations are available.")
        if connected and not was_connected and not self._replays:
            self.basis.setCurrentIndex(0 if "MODE_OBSERVE1" in capabilities else 1)
        self.mode.setEnabled(not busy and state not in (3, 4))
        for primary, twin in ((self.mode_view.initialize_button, self.initialize),
                              (self.mode_view.prepare_button, self.prepare),
                              (self.mode_view.start_button, self.start),
                              (self.mode_view.stop_button, self.stop),
                              (self.mode_view.stop_button, self.live_stop)):
            twin.setEnabled(primary.isEnabled())
            twin.setToolTip(primary.toolTip())
        self.end.setEnabled(connected and not busy and state in (1, 2, 5, 6, 7))
        for primary, twin in self._mirrors:
            twin.setEnabled(primary.isEnabled())
        for widget in self._settling_widgets:
            widget.setVisible(self.mode.currentData() != 7)


    def _live(self):
        live = QWidget()
        layout = QVBoxLayout(live)
        self.dashboard = label("Start a recorded run or select a dataset in Experiment History.")
        self.dashboard_details = label()
        layout.addWidget(self.dashboard)
        layout.addWidget(self.dashboard_details)
        bar = QGridLayout()
        self.basis = QComboBox()
        self.basis.addItems(("Firmware acquisitions", "Host capture time", "Shutdown observations", "Synthetic model time"))
        self.signal = QComboBox()
        self.signal.addItems(("No extra plot", "Position error (counts)", "Velocity error (raw)", "Current (raw)",
                              "Voltage (raw)", "Statusword", "Sampling interval (ms)", "CAN ACK observations",
                              "CAN transmit errors", "Feedback age (ms)"))
        self.autoscroll = QCheckBox("Auto-scroll")
        self.autoscroll.setChecked(True)
        self.pause = QCheckBox("Pause plots")
        self.connect_lines = QCheckBox("Connect observations")
        self.visible_window = QSpinBox(minimum=0, maximum=300, specialValueText="Full run", suffix=" s")
        self.live_stop = button("Stop motor", self.mode_view.stop_button.click)
        for i, widget in enumerate((self.basis, self.signal, self.visible_window, button("Reset view", self._full_run),
                                    self.autoscroll, self.pause, self.live_stop, self.connect_lines)):
            bar.addWidget(widget, i//4, i%4)
        bar.setColumnStretch(1, 1)
        layout.addLayout(bar)
        charts = QSplitter(Qt.Orientation.Vertical)
        self.plot, self.velocity_plot, self.extra_plot = (Plot(show_legend=False) for _ in range(3))
        for plot in (self.plot, self.velocity_plot, self.extra_plot):
            charts.addWidget(plot)
            plot.navigated.connect(self._manual_range)
            plot.range_changed.connect(self._share_range)
        self.extra_plot.hide()
        layout.addWidget(charts, 1)
        self.plot_note = label("Scroll to zoom, drag to select a range, or middle-drag to pan.")
        self.plot_note.setTextFormat(Qt.TextFormat.RichText)
        layout.addWidget(self.plot_note)
        for change in (self.basis.currentIndexChanged, self.signal.currentIndexChanged,
                       self.visible_window.valueChanged, self.autoscroll.toggled, self.pause.toggled, self.connect_lines.toggled):
            change.connect(self._reset_plot)
        self.tabs.addTab(live, "Live Analysis && Replay")

    def _full_run(self):
        self.autoscroll.setChecked(True)
        self.visible_window.setValue(0)
        self._reset_plot()

    def _manual_range(self):
        with QSignalBlocker(self.autoscroll):
            self.autoscroll.setChecked(False)

    def _share_range(self, low, high):
        for plot in (self.plot, self.velocity_plot, self.extra_plot):
            plot.set_time_range(low, high)

    def _reset_plot(self, *_):
        self._plot_revision += 1
        self._refresh_plot()

    def _live_data(self):
        recorder = self.session.recorder
        if recorder is None:
            return []
        manifest = {"name": recorder.configuration["name"], "mode": recorder.configuration["mode"],
                    "node": recorder.configuration["node"], "host_monotonic_origin_ns": recorder.origin_ns,
                    "queue_drops": recorder.drops, "firmware_result": self.session.terminal,
                    "captured_count": recorder.sequence - recorder.drops["sample"]}
        return [(manifest, list(self.session.events), [s.row() for s in self.session.samples], {})]

    def _refresh_plot(self):
        key = (self.session.changed if not self._replays else 0, self._plot_revision)
        if key == self._drawn:
            if self.session.capturing and not self._replays and self.isVisible() and self.tabs.currentIndex() == 1:
                if live := self._live_data():
                    self._update_dashboard(live[0], 1, self._rendered_basis)
            return
        groups = self._replays or self._live_data()
        if self.pause.isChecked():
            if groups:
                self._update_dashboard(groups[0], len(groups), self._rendered_basis)
            return
        self._drawn = key
        basis = self.basis.currentIndex()
        fallback = False
        if (basis == 0 and not self._replays and self.session.capturing and groups
                and groups[0][0]["mode"] in (1, 3, 7)):
            samples = groups[0][2]
            recent_status = next((row for row in reversed(samples) if row["source"] == "MODE_STATE"), None)
            recent_native = next((row for row in reversed(samples) if row["source"] == "MODE_OBSERVE1"
                                  and row["validity"] == "fresh" and row["phase"] in ("running", "stopping")), None)
            if recent_status and (recent_native is None or
                    recent_status["host_monotonic_ns"] - recent_native["host_monotonic_ns"] > 750_000_000):
                basis, fallback = 1, True
        if groups:
            self._update_dashboard(groups[0], len(groups), basis)
        basis_changed = basis != self._rendered_basis
        self._rendered_basis = basis
        manual_range = self.plot.time_range()
        scope = ("Firmware acquisition elapsed (s)", "Host capture elapsed (s)", "Time after verified disable (s)",
                 "Synthetic model elapsed (s)")[basis]
        if basis == 1 and any(m.get("provenance") == "historical activity" for m, *_ in groups):
            scope = "Capture elapsed time (s) · historical logs use wall-clock offsets"
        extra = self.signal.currentText()
        self.extra_plot.setVisible(self.signal.currentIndex() != 0)
        axes = [(self.plot, "Position (counts)"), (self.velocity_plot, "Velocity (raw)")]
        if self.signal.currentIndex():
            axes.append((self.extra_plot, extra))
        ranges = []
        for plot, metric in axes:
            series = []
            marks = []
            for index, group in enumerate(groups):
                points, refs, markers = self._points(group, basis, metric)
                prefix = f"{index+1} " if len(groups) > 1 else ""
                manifest = group[0]
                synthetic = manifest.get("provenance") == "synthetic"
                gap = 0.16 if synthetic else 0.40
                step = (metric == "Position (counts)" and manifest["mode"] == 1) or (
                    metric == "Velocity (raw)" and manifest["mode"] == 3)
                if self.connect_lines.isChecked():
                    for segment in trace_segments(points, gap):
                        series.append((prefix+"Observed", segment, "solid" if len(segment) > 1 else "point",
                                       MEASURED[index]))
                else:
                    series.append((prefix+"Observed", [(x, y) for x, y, _ in points], "point", MEASURED[index]))
                for segment in trace_segments(refs, gap, staircase=step):
                    series.append((prefix+"Requested", segment, "line" if len(segment) > 1 else "target",
                                   REFERENCE[index]))
                if index == 0 and plot is self.plot:
                    marks = markers
                ranges.extend(x for x, _, _ in (*points, *refs))
            plot.draw(series, scope if plot is axes[-1][0] else "", metric,
                      self._plot_revision, self.autoscroll.isChecked() or basis_changed,
                      self.visible_window.value(), markers=marks)
        if ranges and (self.autoscroll.isChecked() or basis_changed):
            low, high = min(ranges), max(ranges)
            pad = max(0.02*(high-low), 0.01)
            edge = max(low, high-self.visible_window.value()) if self.visible_window.value() else low
            self._share_range(max(0, edge-pad) if low >= 0 else edge-pad, high+pad)
        elif not self.autoscroll.isChecked():
            self._share_range(*manual_range)
        if ranges:
            legend = []
            for index, (manifest, *_) in enumerate(groups):
                caption = escape(manifest["name"]) + " " if len(groups) > 1 else ""
                legend.append(f"{caption}<span style='color:{MEASURED[index]}'>Observed</span> "
                              f"<span style='color:{REFERENCE[index]}'>Requested</span>")
            legend.append("<span style='color:#7951a5'>Events</span>")
            if fallback:
                legend.append("Host status fallback | acquisition time and freshness unknown")
            self.plot_note.setText(" &nbsp;|&nbsp; ".join(legend))
            self.plot_note.setToolTip("Scroll to zoom, drag to select a range, or middle-drag to pan.")
        else:
            self.plot_note.setText("No observations for this timebase. Try Host capture time or load a dataset.")

    @staticmethod
    def _points(group, basis, metric):
        manifest, events, rows, _ = group
        origin = manifest["host_monotonic_origin_ns"]
        actual, reference, markers = [], [], []
        clocks = ("position_time_us", "velocity_time_us", "status_time_us", "voltage_time_us", "firmware_time_us")
        firmware = [row for row in rows if row["source"] == ("SYNTHETIC" if basis == 3 else "MODE_OBSERVE1")]
        statuses = [row for row in rows if row["source"] in ("MODE_STATE", "SYNTHETIC")]
        first = min((int(row[clock]) for row in firmware for clock in clocks if row.get(clock) not in ("", None)),
                    default=0)
        if metric in ("CAN ACK observations", "CAN transmit errors"):
            if basis == 1:
                counter = "ack" if metric == "CAN ACK observations" else "tec"
                for event in events:
                    raw = event.get("fields", {}).get(counter)
                    if event["type"] == "TIVA_CAN_STATUS" and str(raw).isdigit():
                        actual.append(((event["host_monotonic_ns"] - origin)/1e9, int(raw), len(actual)))
            return actual, reference, markers
        error = metric in ("Position error (counts)", "Velocity error (raw)")
        rate = metric == "Sampling interval (ms)"
        age = metric == "Feedback age (ms)"
        if error:
            metric = "Position (counts)" if metric.startswith("Position") else "Velocity (raw)"
        measured, requested, clock = MEASURES.get(metric, (None, None, None))
        rows = firmware if basis in (0, 3) else (statuses or firmware) if basis == 1 else rows
        previous = None
        event_sync = []
        for index, row in enumerate(rows):
            seq = reporting.number(row.get("firmware_sequence")) if row["source"] in ("MODE_OBSERVE1", "SYNTHETIC") else None
            seq = index if seq is None else seq
            if basis in (0, 3):
                stamp = row.get(clock or "firmware_time_us")
                if stamp in (None, ""):
                    continue
                if basis == 0 and row["firmware_time_us"] not in (None, "") and (
                        int(row["firmware_time_us"]) - int(stamp) > 250_000) and not age:
                    continue
                x = (int(stamp) - first)/1e6
                event_sync.append((int(row["host_monotonic_ns"]), x))
            elif basis == 1:
                x = (int(row["host_monotonic_ns"]) - origin)/1e9
            else:
                delta = row.get("since_verified_disable_us")
                if delta in ("", None):
                    continue
                x = int(delta)/1e6
            value, demand = row.get(measured), row.get(requested)
            if not error and measured == "actual_position" and demand in (None, ""):
                demand = row.get("target_position")
            if rate:
                if previous is not None and x > previous:
                    actual.append((x, (x-previous)*1000, seq))
                previous = x
            elif age:
                snapshot, acquisition = row.get("firmware_time_us"), row.get("position_time_us")
                if snapshot not in (None, "") and acquisition not in (None, ""):
                    actual.append((x, (int(snapshot)-int(acquisition))/1000, seq))
            elif error:
                if value not in (None, "") and demand not in (None, ""):
                    actual.append((x, int(demand)-int(value), seq))
            else:
                if value not in (None, ""):
                    actual.append((x, int(value), seq))
                if demand not in (None, ""):
                    reference.append((x, int(demand), seq))
        named_events = {"MOTION_PREFLIGHT": "Preflight", "MODE7_STREAM": "Stream ended",
                        "FAILURE": "Operation failed", "HISTORICAL_START_REQUEST": "Start requested",
                        "START_ACKNOWLEDGED": "Start accepted", "DEMO_START": "Demo start",
                        "SYNTHETIC_STEP": "Command step", "SIMULATED_TELEMETRY_GAP": "Telemetry gap"}
        recorded = set()
        for event in sorted(events, key=lambda item: item["host_monotonic_ns"]):
            kind = event["type"]
            fields = event.get("fields") or {}
            if kind in ("MODE_STATE", "DEMO_END"):
                state = fields.get("state")
                name = {"prepared": "Prepared", "completed": "Completed", "stopped": "Stopped", "fault": "Fault"}.get(state)
            else:
                name = named_events.get(kind)
            if not name or name in recorded:
                continue
            stamp = event["host_monotonic_ns"]
            if basis == 1 or (basis == 3 and manifest.get("provenance") == "synthetic"):
                markers.append(((stamp-origin)/1e9, name))
                recorded.add(name)
            elif basis == 0 and event_sync:
                nearest, x = min(event_sync, key=lambda point: abs(point[0]-stamp))
                if abs(nearest-stamp) <= 350_000_000:
                    markers.append((x, name + " (nearby)"))
                    recorded.add(name)
        return actual, reference, markers

    def _update_dashboard(self, group, count, basis):
        manifest, events, rows, metrics = group
        origin = manifest["host_monotonic_origin_ns"]
        if not rows:
            self.dashboard.setText(f"{manifest['name']} · Waiting for observations")
            self.dashboard_details.clear()
            return
        displayed = [r for r in rows if (
            r["source"] == "MODE_OBSERVE1" if basis == 0 else
            r["source"] == "SYNTHETIC" if basis == 3 else
            r["source"] in ("MODE_STATE", "SYNTHETIC") if basis == 1 else
            r.get("since_verified_disable_us") not in (None, ""))]
        displayed = displayed or rows
        latest = displayed[-1]

        def feedback(key):
            return next((r[key] for r in reversed(displayed) if r.get(key) not in (None, "")), None)

        samples = [r for r in displayed if r["source"] == latest["source"]][-24:]
        device_clock = latest["source"] in ("MODE_OBSERVE1", "SYNTHETIC")
        clock = "firmware_time_us" if device_clock else "host_monotonic_ns"
        ticks = sorted({int(r[clock]) for r in samples if r.get(clock) not in (None, "")})
        frequency = (len(ticks)-1) * (1e6 if device_clock else 1e9)/(ticks[-1]-ticks[0]) if len(ticks) > 1 else None
        can = next((e.get("fields", {}) for e in reversed(events) if e["type"] == "TIVA_CAN_STATUS"), {})
        health = f"TEC {can.get('tec', reporting.UNKNOWN)} / REC {can.get('rec', reporting.UNKNOWN)} / ACK {can.get('ack', reporting.UNKNOWN)}" if can else "Unavailable"
        if str(can.get("fault")) == "1":
            health = "Fault · " + health
        elapsed = max(0, (int(rows[-1]["host_monotonic_ns"]) - origin)/1e9)
        outcome = manifest.get("firmware_result") or {}
        provenance = manifest.get("provenance", "live capture").upper()
        total = next((e["fields"].get("total") for e in reversed(events) if e["type"] == "MODE_STATE"), outcome.get("total"))
        selected = f" · {count} overlays" if count > 1 else ""
        self.dashboard.setText(f"{provenance} · {manifest['name']}{selected} · Node {reporting.display(manifest.get('node'))} · "
                               f"Mode {manifest['mode']} · {outcome.get('state', latest['phase'])} · {elapsed:.2f} s · "
                               f"Step {reporting.display(feedback('step'))}{f'/{total}' if total else ''}")
        recorded = manifest.get("captured_count", len(rows))
        counts = (reporting.sequence_gaps(manifest, metrics), reporting.number(feedback("firmware_dropped_total")))
        losses = max((n for n in counts if n is not None), default=None)
        loss_label = reporting.UNKNOWN if losses is None else str(losses)
        if manifest.get("provenance") == "historical activity":
            loss_label += " (source loss unknown)" if losses is not None else ""
        if metrics and basis != 2:
            rate_key = ("synthetic_sampling" if latest["source"] == "SYNTHETIC" else
                        "firmware_sampling" if basis == 0 else "host_status_sampling")
            saved_rate = (metrics.get(rate_key) or {}).get("observed_hz")
            if saved_rate is not None:
                frequency = saved_rate
        freshness = (reporting.UNKNOWN if latest["validity"] == "snapshot_freshness_unknown"
                     else str(latest["validity"]).replace("_", " "))
        if self.session.capturing and not self._replays:
            age_ms = max(0, (monotonic_ns()-int(latest["host_monotonic_ns"]))/1e6)
            freshness += f" · last received {age_ms:.0f} ms ago"
        self.dashboard_details.setText(
            f"Position {reporting.display(feedback('actual_position'))} counts · Velocity {reporting.display(feedback('actual_velocity'))} raw · "
            f"Current {reporting.display(feedback('current_raw'))} raw · Voltage {reporting.display(feedback('voltage_raw'))} raw · CAN {health}\n"
            f"{latest['source']} · {reporting.display(frequency)} Hz · {recorded} samples · {loss_label} sequence gaps · "
            f"{sum((manifest.get('queue_drops') or {}).values())} host drops · {freshness}")


    def _results(self):
        page = QWidget()
        layout = QVBoxLayout(page)
        bar = QGridLayout()
        self.category = QComboBox()
        self.category.addItems(("All metrics", *reporting.CATEGORIES))
        self.category.currentIndexChanged.connect(self._render_metrics)
        self.window_start = QLineEdit(placeholderText="Start (capture s)")
        self.window_end = QLineEdit(placeholderText="End (capture s)")
        bar.addWidget(self.category, 0, 0)
        bar.addWidget(button("Full run", self._full_results), 0, 1)
        bar.addWidget(button("Use host plot range", self._use_plot_range), 0, 2)
        bar.addWidget(self.window_start, 1, 0)
        bar.addWidget(self.window_end, 1, 1)
        bar.addWidget(button("Analyze capture interval", self._analyze_window), 1, 2)
        layout.addLayout(bar)
        self.result_note = label("Open a run from Experiment History to inspect metrics and diagnostics.")
        layout.addWidget(self.result_note)
        self.results = table(("Category", "Metric", "Value", "Unit", "Definition / applicability"))
        self.results.setColumnWidth(0, 152)
        self.results.setColumnWidth(1, 218)
        self.results.horizontalHeader().setTextElideMode(Qt.TextElideMode.ElideRight)
        self.timeline = table(("Capture (s)", "Wall timestamp", "Event", "Details"))
        self.timeline.setColumnWidth(1, 185)
        self.timeline.setColumnWidth(2, 160)
        self.shutdown = table(("Phase", "From disable (s)", "Position (counts)", "Velocity (raw)",
                               "Statusword", "Current (raw)", "NMT", "Source"))
        self.shutdown.setColumnWidth(0, 175)
        self.diagnostics = QTabWidget()
        self.diagnostics.addTab(self.timeline, "Timestamped events")
        self.diagnostics.addTab(self.shutdown, "Shutdown observations")
        shutdown_charts = QSplitter(Qt.Orientation.Vertical)
        self.shutdown_position, self.shutdown_velocity = Plot(), Plot()
        shutdown_charts.addWidget(self.shutdown_position)
        shutdown_charts.addWidget(self.shutdown_velocity)
        self.shutdown_position.range_changed.connect(self.shutdown_velocity.set_time_range)
        self.shutdown_velocity.range_changed.connect(self.shutdown_position.set_time_range)
        self.diagnostics.addTab(shutdown_charts, "Shutdown plots")
        split = QSplitter(Qt.Orientation.Vertical)
        split.addWidget(self.results)
        split.addWidget(self.diagnostics)
        split.setSizes([225, 160])
        layout.addWidget(split, 1)
        self.tabs.addTab(page, "Results && Diagnostics")

    def _history(self):
        panel = QWidget()
        layout = QVBoxLayout(panel)
        self.filter = QLineEdit(placeholderText="Filter by name, node, mode, date, result, or provenance")
        self.filter.textChanged.connect(self._load_history)
        layout.addWidget(self.filter)
        self.history = table(("Run", "Node", "Mode", "Type", "Date", "Capture (s)", "Result", "Quality"))
        self.history.setSelectionMode(QAbstractItemView.SelectionMode.ExtendedSelection)
        self.history.setSortingEnabled(True)
        self.history.setColumnWidth(0, 220)
        self.history.setColumnWidth(4, 130)
        self.history.setColumnWidth(7, 170)
        self._open_timer = QTimer(self, singleShot=True, interval=135)
        self._open_timer.timeout.connect(self._open_selection)
        self.history.itemSelectionChanged.connect(self._history_detail)
        self.history.itemSelectionChanged.connect(lambda: self._open_timer.start())
        self.history.itemDoubleClicked.connect(lambda _: self._replay())
        self.history_note = label()
        self.history_preview = QPlainTextEdit(readOnly=True)
        self.history_preview.setPlaceholderText("Select a run for configuration, results and notes.")
        self.history_preview.setMaximumHeight(135)
        split = QSplitter(Qt.Orientation.Vertical)
        split.addWidget(self.history)
        split.addWidget(self.history_preview)
        split.setSizes([220, 105])
        layout.addWidget(split, 1)
        layout.addWidget(self.history_note)
        bar = QGridLayout()
        actions = (("Replay / overlay", self._replay), ("Results / compare", self._history_results),
                   ("Export", self._export), ("Copy setup", self._copy_setup),
                   ("Add note", self._annotate), ("Import existing log", self._import_log),
                   ("Load demonstrations", self._demos), ("Refresh", self._load_history))
        for i, (name, action) in enumerate(actions):
            bar.addWidget(button(name, action), i//4, i%4)
        layout.addLayout(bar)
        self.tabs.addTab(panel, "Experiment History")

    def _load_history(self):
        selected = set(self._selected()) | set(self._open_paths)
        query = self.filter.text().casefold().split()
        entries = []
        for path, manifest in storage.history(self.session.root):
            try:
                report = path / "metrics.json"
                metrics = storage.json_file(report) if report.exists() else {}
                result = (manifest.get("firmware_result") or {}).get("state", "interrupted")
                quality = reporting.dataset_quality(manifest, metrics)
            except (ValueError, OSError):
                continue
            duration = manifest.get("capture_duration_s")
            if duration is None:
                duration = metrics.get("capture_duration_s")
            if duration is None:
                duration = manifest.get("duration_s") if manifest.get("provenance") == "historical activity" else (
                    metrics.get("host_observation_span_s"))
            values = (manifest["name"], manifest["node"], manifest["mode"],
                      manifest["type"], manifest["created_at"][:19],
                      round(duration, 3) if duration is not None else None, result, quality)
            search = " ".join((*map(str, values), manifest.get("provenance", "live recording"))).casefold()
            if all(term in search for term in query):
                entries.append((path, values))
        header = self.history.horizontalHeader()
        column, order = header.sortIndicatorSection(), header.sortIndicatorOrder()
        with QSignalBlocker(self.history):
            self.history.clearContents()
            self.history.setSortingEnabled(False)
            put_rows(self.history, (row for _, row in entries))
            for i, (path, _) in enumerate(entries):
                self.history.item(i, 0).setData(Qt.ItemDataRole.UserRole, str(path))
            self.history.setSortingEnabled(True)
            if column >= 0:
                self.history.sortItems(column, order)
            for i in range(self.history.rowCount()):
                if Path(self.history.item(i, 0).data(Qt.ItemDataRole.UserRole)) in selected:
                    self.history.selectionModel().select(
                        self.history.model().index(i, 0),
                        QItemSelectionModel.SelectionFlag.Select | QItemSelectionModel.SelectionFlag.Rows)
        self.history_note.setText(f"{len(entries)} runs · Select up to four to compare." if entries else
                                  "No matching runs. Clear the filter, load demonstrations, or import Raw traffic.")
        self._history_detail()

    def _selected(self):
        return [Path(self.history.item(index.row(), 0).data(Qt.ItemDataRole.UserRole))
                for index in self.history.selectionModel().selectedRows()
                if self.history.item(index.row(), 0) is not None]

    def _history_detail(self):
        paths = self._selected()
        if not paths:
            self.history_preview.clear()
            return
        try:
            manifest, config, metrics = reporting.load_report(paths[0])
            result = manifest.get("firmware_result") or {}
            lines = [f"{manifest['name']} · {manifest.get('provenance', 'live recording')}",
                     f"Mode {manifest['mode']} · Node {reporting.display(manifest['node'])} · {result.get('reason', 'Outcome unavailable')}",
                     config.get("sampling_note", ""), config.get("notes", "")]
            settings = config.get("requested_initialization")
            if settings:
                lines.append("Motor settings · " + ", ".join(f"{k.replace('_', ' ')} {v}" for k, v in settings.items()))
            if config.get("settling"):
                lines.append("Settling · " + ", ".join(f"{k.replace('_', ' ')} {v}" for k, v in config["settling"].items()))
            lines.append("Quality · " + reporting.dataset_quality(manifest, metrics))
            notes = paths[0] / "annotations.jsonl"
            if notes.exists():
                lines += [item["note"] for item in (json.loads(line) for line in notes.read_text(encoding="utf8").splitlines())]
            self.history_preview.setPlainText("\n".join(line for line in lines if line))
        except (OSError, ValueError, KeyError) as exc:
            self.history_preview.setPlainText(str(exc))

    def _open_selection(self):
        if paths := self._selected():
            self._activate_runs(paths)

    def _replay(self, paths=None):
        paths = self._selected() if paths is None or isinstance(paths, bool) else paths
        if paths and self._activate_runs(paths):
            self.tabs.setCurrentIndex(1)

    def _history_results(self):
        paths = self._selected()
        if paths and self._activate_runs(paths):
            self.tabs.setCurrentIndex(2)

    def _activate_runs(self, paths):
        paths = list(dict.fromkeys(paths))[:4]
        if set(paths) == set(self._open_paths):
            return True
        try:
            groups = []
            for path in paths:
                manifest, _, metrics = reporting.load_report(path)
                rows = list(storage.iter_samples(path))
                manifest["captured_count"] = len(rows)
                if len(rows) > 3600:
                    rows = [rows[i*(len(rows)-1)//3599] for i in range(3600)]
                groups.append((manifest, list(storage.iter_events(path)), rows, metrics))
            self._open_paths = paths
            self._selection_path = paths[0]
            self._report_paths = paths
            self._replays = groups
            self._reports = [(manifest, metrics) for manifest, _, _, metrics in groups]
            with QSignalBlocker(self.history), QSignalBlocker(self.basis), QSignalBlocker(self.pause):
                self.history.clearSelection()
                for i in range(self.history.rowCount()):
                    if Path(self.history.item(i, 0).data(Qt.ItemDataRole.UserRole)) in paths:
                        self.history.selectionModel().select(
                            self.history.model().index(i, 0),
                            QItemSelectionModel.SelectionFlag.Select | QItemSelectionModel.SelectionFlag.Rows)
                self.pause.setChecked(False)
                if all(m.get("provenance") == "synthetic" for m, *_ in groups):
                    self.basis.setCurrentIndex(3)
                else:
                    device_time = all(any(r["source"] == "MODE_OBSERVE1" for r in rows)
                                      for _, _, rows, _ in groups)
                    self.basis.setCurrentIndex(0 if device_time else 1)
            self._history_detail()
            self._render_metrics()
            self._render_diagnostics(groups[0])
            self._full_run()
            return True
        except (OSError, ValueError, KeyError) as exc:
            self._message(str(exc))
            return False

    def _show_results(self, paths):
        if self._activate_runs(paths):
            self._full_results()

    def _render_diagnostics(self, group):
        manifest, events, samples, metrics = group
        self._show_timeline(events, manifest["host_monotonic_origin_ns"])
        shutdown = (metrics.get("shutdown") or {}).get("rows")
        records = list(reporting.shutdown_rows(events, samples, manifest.get("firmware_result"),
                                               observations=shutdown))
        put_rows(self.shutdown, records or [("No shutdown observations", None, None, None, None, None, None, None)])
        if not events:
            put_rows(self.timeline, [(None, None, "No events", "This dataset has no retained events.")])
        timed = [row for row in records if row[1] is not None]
        for plot, column, unit in ((self.shutdown_position, 2, "Position (counts)"),
                                   (self.shutdown_velocity, 3, "Velocity (raw)")):
            series = []
            for index, phase in enumerate(("Pre-disable hold", "Post-disable check", "Fault-triggering check", "Passive after fault")):
                xy = [(row[1], row[column]) for row in timed if row[0] == phase and row[column] is not None]
                series.append((phase, xy, "target" if index == 2 else "point", MEASURED[index]))
            plot.draw(series, "Time relative to verified disable (s)", unit, object(),
                      markers=[(0, "Disable verified")] if timed else (),
                      empty="Verified-disable timing or feedback unavailable")
        if timed:
            low, high = min(0, *(row[1] for row in timed)), max(0.001, *(row[1] for row in timed))
            pad = max(0.003, (high-low)*0.04)
            for plot in (self.shutdown_position, self.shutdown_velocity):
                plot.set_time_range(low-pad, high+pad)

    def _render_metrics(self, *_):
        if not self._reports:
            return
        rendered = [reporting.report_rows(manifest, metrics) for manifest, metrics in self._reports]
        headers = ["Category", "Metric", *(m["name"] for m, _ in self._reports), "Unit", "Definition / applicability"]
        self.results.setColumnCount(len(headers))
        self.results.setHorizontalHeaderLabels(headers)
        chosen = self.category.currentText()
        rows = []
        for index, (category, name, value, unit, details) in enumerate(rendered[0]):
            if chosen == "All metrics" or chosen == category:
                values = [run[index][2] for run in rendered]
                rows.append((category, name, *values, unit, details))
        put_rows(self.results, rows)
        viewport = self.results.viewport().width()
        count = len(self._reports)
        for index in range(count):
            self.results.setColumnWidth(index+2, max(114, min(210, (viewport-505)//count)))
            for row in range(self.results.rowCount()):
                self.results.item(row, index+2).setToolTip(self.results.item(row, index+2).text())
        self.results.setColumnWidth(count+2, 92)
        run, metrics = self._reports[0]
        scope = "Full run" if metrics.get("host_window_s") is None else "Selected capture-time interval"
        self.result_note.setText(f"{scope} · {run.get('provenance', 'live recording').upper()} · "
                                 "Events and shutdown observations show the first selected run.")

    def _full_results(self):
        if self._replays:
            self._reports = [(manifest, metrics) for manifest, _, _, metrics in self._replays]
            self._render_metrics()

    def _use_plot_range(self):
        if (not self._selection_path or not self._replays or self.basis.currentIndex() != 1
                or self._replays[0][0].get("run_id") != self._selection_path.name):
            self._message("Replay the selected run on Host capture time, then zoom to an interval.")
            return
        start, end = self.plot.time_range()
        self.window_start.setText(f"{max(0, start):.3f}")
        self.window_end.setText(f"{end:.3f}")

    def _analyze_window(self):
        if not self._selection_path:
            return
        try:
            start, end = float(self.window_start.text()), float(self.window_end.text())
            if not 0 <= start < end < float("inf"):
                raise ValueError("Enter increasing, finite capture times in seconds.")
            self._reports = []
            for path in self._report_paths:
                manifest = storage.json_file(path / "manifest.json")
                metrics = storage.analyze(path, manifest.get("firmware_result") or {}, (start, end))
                storage.write_json(path / f"analysis-{uuid4().hex}.json", metrics)
                self._reports.append((manifest, metrics))
            self._render_metrics()
        except (OSError, ValueError, KeyError) as exc:
            self._message(str(exc))

    def _show_timeline(self, events, origin):
        put_rows(self.timeline, [
            (round((e["host_monotonic_ns"]-origin)/1e9, 3), e.get("original_timestamp", "—"), e["type"],
             "  ".join([*e.get("labels", ()), *(f"{k}={v}" for k, v in e.get("fields", {}).items())]))
            for e in sorted(events, key=lambda entry: entry["host_monotonic_ns"])[-800:]
        ])

    def _export(self):
        paths = self._selected()
        if paths and (target := QFileDialog.getExistingDirectory(self, "Export datasets")):
            try:
                for path in paths:
                    recorder = self.session.recorder
                    if recorder and path == recorder.path and not recorder.done.is_set():
                        raise ValueError("Wait for the active dataset to finish writing.")
                    storage.export_run(path, target)
                self._message(f"Exported {len(paths)} dataset(s) to {target}")
            except (OSError, ValueError) as exc:
                self._message(str(exc))

    def _copy_setup(self):
        paths = self._selected()
        if not paths:
            return
        if self.session.capturing or self._context[3] in (2, 3, 4):
            self._message("End the active preparation or run before copying setup.")
            return
        try:
            config = storage.json_file(paths[0] / "configuration.json")
            if config.get("provenance", "live recording") != "live recording":
                self._message("Setup copy is available for recorded live configurations.")
                return
            self.mode_view.invalidate_preparation()
            self.kind.setCurrentIndex(0)
            self.mode_view.mode.setCurrentIndex(self.mode.findData(config["mode"]))
            for key, value in (config.get("requested_initialization") or {}).items():
                original = self.mode_view.inputs.get(key)
                if original and (index := original.findData(value)) >= 0:
                    original.setCurrentIndex(index)
            for key, value in (config.get("settling") or {}).items():
                self.mode_view.settling_inputs[key].setValue(value)
            self.run_name.setText(config["name"])
            self.notes.setText(config.get("notes", ""))
            self.record.setChecked(True)
            self.tabs.setCurrentIndex(0)
            self._message("Setup copied. Review settings and prepare again.")
        except (OSError, ValueError, KeyError) as exc:
            self._message(str(exc))

    def _annotate(self):
        if paths := self._selected():
            note, accepted = QInputDialog.getText(self, "Annotate run", "Note")
            if accepted and note.strip():
                try:
                    storage.add_annotation(paths[0], note)
                    self._history_detail()
                except OSError as exc:
                    self._message(str(exc))

    def _run_job(self, action, *args):
        if self._job is not None:
            self._message("An offline dataset is already being prepared.")
            return
        self._message("Preparing offline datasets…")
        self._job = self._pool.submit(action, *args)

    def _import_log(self):
        filename, _ = QFileDialog.getOpenFileName(self, "Import Robot Studio Raw traffic", "", "Activity logs (*.txt *.log)")
        if filename:
            self._run_job(datasets.import_activity, Path(filename), self.session.root)

    def _demos(self):
        self._run_job(datasets.demonstrations, self.session.root)

    def follow_live(self):
        self._replays.clear()
        self._open_paths.clear()
        self._reports.clear()
        self._selection_path = None
        with QSignalBlocker(self.history):
            self.history.clearSelection()
        for data in (self.results, self.timeline, self.shutdown):
            data.setRowCount(0)
        for plot in (self.shutdown_position, self.shutdown_velocity):
            plot.draw([], "", "", object(), empty="Waiting for shutdown evidence")
        self.result_note.setText("Waiting for the current recording to finish.")
        self._open_timer.stop()
        self.pause.setChecked(False)
        self.basis.setCurrentIndex(0 if "MODE_OBSERVE1" in self._context[-1] else 1)
        self._full_run()

    def _refresh(self):
        if self._job is not None and self._job.done():
            job, self._job = self._job, None
            try:
                paths = job.result()
                self._load_history()
                self._message(f"Loaded {len(paths)} offline datasets.")
                self._replay(paths[:1])
            except (OSError, ValueError, KeyError) as exc:
                self._message(str(exc))
        if self.session.poll():
            self.clear_token.emit()
        recorder = self.session.recorder
        if recorder and recorder.error:
            if self.session.capturing:
                self.session.finish("interrupted", recorder.error)
                self.clear_token.emit()
            self._message("Recording error · " + recorder.error)
        elif recorder and recorder.done.is_set() and recorder is not self._last_recorder:
            self._last_recorder = recorder
            self._load_history()
            if not self._replays:
                try:
                    if self._activate_runs([recorder.path]):
                        self.tabs.setCurrentIndex(2)
                except (OSError, ValueError, KeyError) as exc:
                    self._message(str(exc))
        elif (recorder and self.session.capturing and self.tabs.currentIndex() == 2
              and self._selection_path in (None, recorder.path)):
            self._show_timeline(self.session.events, recorder.origin_ns)
        self._refresh_plot()
