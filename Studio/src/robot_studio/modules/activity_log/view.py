"""Resizable, searchable event and captured serial views."""
from pathlib import Path

from PySide6.QtCore import Qt
from PySide6.QtGui import QBrush, QColor, QFont, QPalette
from PySide6.QtWidgets import (
    QApplication, QAbstractItemView, QComboBox, QFileDialog, QHeaderView,
    QHBoxLayout, QLabel, QLineEdit, QPushButton, QTreeWidget, QTreeWidgetItem,
    QVBoxLayout, QWidget,
)

from .model import ActivityHistory
from ...communication.bus_load import BusLoadMonitor


class ActivityLogView(QWidget):
    def __init__(self, parent=None):
        super().__init__(parent)
        self.history = ActivityHistory()
        self.bus_monitor = BusLoadMonitor()
        layout = QVBoxLayout(self)
        layout.setContentsMargins(0, 0, 0, 0)
        toolbar = QHBoxLayout()
        toolbar.addWidget(QLabel("Activity log"))
        self.view_mode = QComboBox()
        self.view_mode.addItems(["Events", "Raw traffic"])
        toolbar.addWidget(self.view_mode)
        self.search = QLineEdit()
        self.search.setPlaceholderText("Filter log...")
        self.search.setClearButtonEnabled(True)
        toolbar.addWidget(self.search, 1)
        copy_button = QPushButton("Copy view")
        copy_button.clicked.connect(self.copy_view)
        toolbar.addWidget(copy_button)
        save_button = QPushButton("Save raw...")
        save_button.clicked.connect(self.save_raw)
        toolbar.addWidget(save_button)
        self.clear_button = QPushButton("Clear log")
        self.clear_button.clicked.connect(self.clear_log)
        toolbar.addWidget(self.clear_button)
        layout.addLayout(toolbar)
        self.bus_load_text = "CAN load: awaiting telemetry"
        self.table = QTreeWidget()
        self.table.setColumnCount(4)
        self.table.setHeaderLabels(["Time", "Level", "Event", "Details"])
        self.table.setRootIsDecorated(False)
        self.table.setItemsExpandable(False)
        self.table.setUniformRowHeights(True)
        self.table.setAlternatingRowColors(True)
        self.table.setSelectionMode(QAbstractItemView.SelectionMode.ExtendedSelection)
        self.table.setSelectionBehavior(QAbstractItemView.SelectionBehavior.SelectRows)
        header = self.table.header()
        header.setResizeContentsPrecision(100)
        header.setSectionResizeMode(0, QHeaderView.ResizeMode.ResizeToContents)
        header.setSectionResizeMode(1, QHeaderView.ResizeMode.ResizeToContents)
        header.setSectionResizeMode(2, QHeaderView.ResizeMode.ResizeToContents)
        header.setSectionResizeMode(3, QHeaderView.ResizeMode.Stretch)
        layout.addWidget(self.table, 1)
        self.summary = QLabel()
        from PySide6.QtWidgets import QSizePolicy
        self.summary.setSizePolicy(
            QSizePolicy.Policy.Ignored,
            QSizePolicy.Policy.Fixed
        )
        layout.addWidget(self.summary)
        self.view_mode.currentIndexChanged.connect(self.rebuild)
        self.search.textChanged.connect(self.rebuild)
        self._summary()

    def _raw(self):
        return self.view_mode.currentIndex() == 1

    def _entries(self):
        return self.history.raw if self._raw() else self.history.events

    def _item(self, entry):
        detail = entry.detail
        if not self._raw() and detail.split(",", 1)[0] in (
            "MOTION_PREFLIGHT", "MODE7_STREAM", "MODE7_RELEASE_DETAIL",
            "MOTION_PREFLIGHT_RELEASE", "CAN_STATUS", "INIT_ENTRY",
            "INIT_WATCHDOG_HEARTBEAT", "MOTOR_LIFECYCLE", "MODE_FAULT_DISABLE",
            "STUDIO_RT_CORES",
            "SYNC_TPDO_DIAG", "SYNC_AXIS_FAULT",
            "SYNC_CAN_AT_FAULT", "SYNC_CAN_CYCLE_DELTA",
            "SYNC_AXIS_TERMINAL", "SYNC_GUARD_DIAG",
            "SYNC_TPDO_FRAME", "SYNC_HOLD_DIAG", "SYNC_DISABLE",
        ):
            fields = detail.split(",")[1:]
            # Keep the exact original diagnostic in the tooltip and raw view.
            fields.sort(key=lambda f: not f.startswith("reason="))
            detail = " | ".join(f.replace("=", ": ", 1) for f in fields)
        item = QTreeWidgetItem([entry.timestamp[11:23], entry.level, entry.title, detail])
        item.setToolTip(0, entry.timestamp)
        item.setToolTip(3, entry.detail)
        item.setData(0, Qt.ItemDataRole.UserRole, entry.text())
        if entry.level in ("ERROR", "WARN", "PASS"):
            font = QFont(item.font(1))
            font.setBold(True)
            item.setFont(1, font)
            dark = self.table.palette().color(QPalette.ColorRole.Base).lightness() < 128
            colors = ({"ERROR": "#ff9a9a", "WARN": "#f0c674", "PASS": "#91d6a6"} if dark else
                      {"ERROR": "#a61b1b", "WARN": "#8a5900", "PASS": "#17673a"})
            item.setForeground(1, QBrush(QColor(colors[entry.level])))
        return item

    def _summary(self, message=""):
        h = self.history
        self.summary.setText(message or
            f"{self.table.topLevelItemCount()} shown | {len(h.events)} events | "
            f"{len(h.raw)} captured lines | evicted: {h.events_dropped} events, {h.raw_dropped} lines | {self.bus_load_text}")

    def rebuild(self, *_):
        self.table.setUpdatesEnabled(False)
        try:
            self.table.clear()
            self.table.setColumnHidden(1, self._raw())
            self.table.setHeaderLabels(["Time", "Level", "Direction" if self._raw() else "Event", "Details"])
            q = self.search.text()
            self.table.addTopLevelItems([self._item(e) for e in self._entries() if e.matches(q)])
        finally:
            self.table.setUpdatesEnabled(True)
        self.table.scrollToBottom()
        self._summary()

    def _change(self, change, raw=False):
        if change is None or raw != self._raw():
            return
        entry, expired = change
        q = self.search.text()
        scroll = self.table.verticalScrollBar()
        follow = scroll.value() >= scroll.maximum()
        if expired and expired.matches(q) and self.table.topLevelItemCount():
            self.table.takeTopLevelItem(0)
        if entry.matches(q):
            self.table.addTopLevelItem(self._item(entry))
            if follow:
                self.table.scrollToBottom()

    def capture(self, line):
        if line.startswith("STUDIO_BOOT,"):
            self.bus_load_text = "CAN load: awaiting telemetry"

        load = self.bus_monitor.update(line)
        if load is not None:
            self.bus_load_text = (
                f"CAN nominal load: {load['load']:.1f}% | "
                f"TX: {load['tx']:.1f}% | RX: {load['rx']:.1f}% | "
                f"Average: {load['average']:.1f}% | "
                f"Peak: {load['peak']:.1f}%"
            )
        # High-rate telemetry belongs to the monitor, not the activity log.
        if line.startswith("CAN_LOAD,"):
            self._summary()
            return

        raw_change, event_change = self.history.capture(line)
        self._change(raw_change, raw=True)
        self._change(event_change)
        self._summary()

    def append_event(self, level, title, detail=""):
        self._change(self.history.event(level, title, detail))
        self._summary()

    def observe_mode(self, result, node):
        self._change(self.history.observe_mode(result, node))
        self._summary()

    def clear_log(self):
        self.history.clear()
        self.bus_monitor.reset()
        self.bus_load_text = "CAN load: awaiting telemetry"
        self.rebuild()

    def copy_view(self):
        items = self.table.selectedItems()
        if not items:
            items = [self.table.topLevelItem(i) for i in range(self.table.topLevelItemCount())]
        else:
            items.sort(key=self.table.indexOfTopLevelItem)
        QApplication.clipboard().setText("\n".join(item.data(0, Qt.ItemDataRole.UserRole) for item in items))
        self._summary(f"Copied {len(items)} displayed lines")

    def save_raw(self):
        filename, _ = QFileDialog.getSaveFileName(self, "Save captured activity", "studio-activity.log", "Log files (*.log);;Text files (*.txt)")
        if not filename:
            return
        try:
            Path(filename).write_text(self.history.raw_text(), encoding="utf-8")
            self._summary(f"Saved {len(self.history.raw)} captured lines")
        except OSError as exc:
            self._summary("Export failed: " + str(exc))
