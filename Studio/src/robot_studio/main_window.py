from dataclasses import asdict
from importlib.metadata import version
from pathlib import Path
from uuid import uuid4

from PySide6.QtCore import QStandardPaths, QThread, Signal, Qt
from PySide6.QtWidgets import (
    QMainWindow, QWidget, QVBoxLayout, QHBoxLayout, QLabel, QComboBox,
    QPushButton, QMessageBox, QTabWidget, QSplitter, QGroupBox,
)

from .communication.serial_transport import available_ports
from .worker import Worker
from .modules.motor_testing.view import MotorTestingView
from .modules.mode_testing.view import ModeTestingView
from .modules.activity_log.view import ActivityLogView
from .modules.experiments.session import ExperimentSession
from .modules.experiments.view import ExperimentsView
from .modules.simple.view import SimpleView
from .modules.acquisition.view import AcquisitionView
from .modules.sync_testing.view import SyncTestingView
from .modules.dynamic_characterization.integration import CampaignIntegration


class MainWindow(QMainWindow):
    request = Signal(str, str, object)
    observation_token = Signal(object)

    def __init__(self):
        super().__init__()
        self.setWindowTitle("GP Robot Studio")
        self.resize(1100, 760)
        self._connected = False
        self._busy = False
        self._active_action = None
        self._active_args = ()
        self._result = None
        self._mode_node = None
        self._motion_state = 0
        self._capabilities = frozenset()
        self._connection_session = None
        self._initialized_report = None
        self._detection_report = None
        self._prepared_args = ()
        self._last_mode = None
        self._problem = ""
        root = QStandardPaths.writableLocation(QStandardPaths.StandardLocation.AppLocalDataLocation)
        self.experiments = ExperimentSession(Path(root) / "experiments")
        central = QWidget()
        layout = QVBoxLayout(central)
        row = QHBoxLayout()
        self.ports = QComboBox()
        self.refresh = QPushButton("Refresh")
        self.connect_button = QPushButton("Connect")
        row.addWidget(QLabel("Serial port"))
        row.addWidget(self.ports, 1)
        row.addWidget(self.refresh)
        row.addWidget(self.connect_button)
        self.stop_button = QPushButton("STOP")
        self.stop_button.setStyleSheet("QPushButton:enabled { background: #c0392b; color: white; font-weight: bold; }")
        row.addWidget(self.stop_button)
        self.activity_button = QPushButton("Activity log")
        self.activity_button.setCheckable(True)
        self.activity_button.setChecked(True)
        row.addWidget(self.activity_button)
        layout.addLayout(row)
        self.status = QLabel("Disconnected")
        layout.addWidget(self.status)
        self.view = MotorTestingView()
        self.mode_view = ModeTestingView()
        self.tabs = QTabWidget()
        self.experiments_view = ExperimentsView(self.experiments, self.mode_view)
        self.simple_view = SimpleView(self.experiments, self.mode_view, self.experiments_view)
        self.acquisition_view = AcquisitionView()
        self.settings_page = self._settings_page()
        self.tabs.addTab(self.simple_view, "Run Test")
        self.tabs.addTab(self.experiments_view, "Results")
        self.tabs.addTab(self.acquisition_view, "Standstill Capture")
        self.tabs.addTab(self.settings_page, "Motor Settings")
        self.sync_view = SyncTestingView()
        self.tabs.addTab(self.sync_view, "Sync Testing")
        self.sync_view.scan_requested.connect(lambda: self._start("sync_scan"))
        self.sync_view.prepare_requested.connect(self._sync_prepare)
        self.sync_view.start_requested.connect(lambda: self._start("sync_start"))
        self.sync_view.stop_requested.connect(lambda: self._start("sync_stop"))
        self.log = ActivityLogView()
        splitter = QSplitter(Qt.Orientation.Vertical)
        splitter.addWidget(self.tabs)
        splitter.addWidget(self.log)
        self._activity_hidden = {self.experiments_view}    # pages where the log starts closed
        self.activity_button.toggled.connect(self._set_activity_visibility)
        self.tabs.currentChanged.connect(self._show_activity_for_tab)
        self._show_activity_for_tab(0)
        self.simple_view.detect_requested.connect(self._detect)
        self.simple_view.end_requested.connect(lambda: self._start("mode_end"))
        splitter.setStretchFactor(0, 2)
        splitter.setStretchFactor(1, 1)
        splitter.setChildrenCollapsible(False)
        layout.addWidget(splitter, 1)
        self.setCentralWidget(central)

        self.thread = QThread(self)
        self.worker = Worker()
        self.worker.moveToThread(self.thread)
        self.request.connect(self.worker.execute)
        self.observation_token.connect(self.worker.set_observation_token)
        self.worker.experiment_observation.connect(self.experiments.observe)
        self.experiments_view.clear_token.connect(self._clear_capture_token)
        self.experiments_view.setup_copied.connect(self._show_copied_setup)
        self.stop_button.clicked.connect(lambda: self._start("sync_stop") if self.sync_view.active or self.campaign.active else self.mode_view.stop_button.click())
        self.worker.completed.connect(self._completed)
        self.worker.failed.connect(self._failed)
        self.worker.log.connect(self.log.capture)
        self.worker.mode_status.connect(self._mode_status)
        self.worker.sync_status.connect(self._sync_status)
        self.campaign = CampaignIntegration(self)
        self.worker.bus_nodes.connect(self.simple_view.set_motors)
        self.worker.bus_nodes.connect(self.sync_view.set_motors)
        self.thread.started.connect(self.worker.start_monitor)
        self.thread.finished.connect(self.worker.shutdown)
        self.thread.finished.connect(self.worker.deleteLater)
        self.thread.start()

        self.acquisition_view.running_changed.connect(self._controls)
        self.ports.currentTextChanged.connect(lambda _: self._controls())
        self.refresh.clicked.connect(self._refresh_ports)
        self.connect_button.clicked.connect(self._toggle_connection)
        self.recover_button.clicked.connect(self._recover_can)
        self.fault_disable_button.clicked.connect(self._fault_disable)
        self.view.detect_requested.connect(self._detect)
        self.view.apply_requested.connect(self._apply_node)
        self.view.save_requested.connect(self._save_node)
        self.view.new_node.valueChanged.connect(self._controls)
        self.mode_view.initialize_requested.connect(self._initialize_motor)
        self.mode_view.prepare_requested.connect(lambda: self._start('mode_prepare',self.mode_view.prepare_args()))
        self.mode_view.start_requested.connect(lambda: self._start('mode_start'))
        self.mode_view.stop_requested.connect(lambda: self._start('mode_stop'))
        self.mode_view.settings_changed.connect(self._settings_changed)
        self.mode_view.profile_changed.connect(self._controls)
        self._refresh_ports()

    def _settings_page(self):
        """Node ID, motor settings and recovery: needed rarely, kept together."""
        page = QWidget()
        columns = QHBoxLayout(page)
        left = QVBoxLayout()
        left.addWidget(self.view)
        recovery = QGroupBox("Recovery after a CAN or motor fault")
        buttons = QHBoxLayout(recovery)
        self.recover_button = QPushButton("Recover CAN")
        self.fault_disable_button = QPushButton("Fault Disable")
        buttons.addWidget(self.recover_button)
        buttons.addWidget(self.fault_disable_button)
        left.addWidget(recovery)
        left.addStretch()
        columns.addLayout(left, 1)
        columns.addWidget(self.mode_view, 1)
        return page

    def _show_copied_setup(self):
        self.tabs.setCurrentWidget(self.simple_view)
        self.status.setText("Settings copied from the saved run; check them, then Initialize.")

    def _set_activity_visibility(self, visible):
        (self._activity_hidden.discard if visible else self._activity_hidden.add)(self.tabs.currentWidget())
        self.log.setVisible(visible)

    def _show_activity_for_tab(self, _):
        visible = self.tabs.currentWidget() not in self._activity_hidden
        self.activity_button.setChecked(visible)
        self.log.setVisible(visible)
        # Run Test has its own large STOP; every other tab gets this one.
        self.stop_button.setVisible(self.tabs.currentWidget() is not self.simple_view
                                    or (hasattr(self, 'campaign') and self.campaign.active))

    def _refresh_ports(self):
        selected = self.ports.currentText()
        self.ports.clear()
        try:
            self.ports.addItems(available_ports())
        except Exception as exc:
            self.status.setText(str(exc))
        index = self.ports.findText(selected)
        if index >= 0:
            self.ports.setCurrentIndex(index)
        self._controls()

    def _controls(self):
        capturing = self.acquisition_view.running
        campaign_active = self.campaign.active
        group_active = self.sync_view.active or campaign_active
        self.acquisition_view.set_context(self.ports.currentText(), self._connected or self._busy)
        self.ports.setEnabled(not self._connected and not self._busy and not capturing)
        self.refresh.setEnabled(not self._connected and not self._busy and not capturing)
        moving = self._motion_state in (3,4) or group_active
        self.connect_button.setEnabled(not self._busy and not moving and not capturing and (
            self._connected or self.ports.count() > 0))
        self.connect_button.setText("Disconnect" if self._connected else "Connect")
        self.view.detect_button.setEnabled(self._connected and not self._busy and not moving)
        self.recover_button.setEnabled(self._connected and not self._busy and not moving)
        ready = self._connected and not self._busy and not moving and self._result is not None
        self.fault_disable_button.setEnabled(bool(
            ready and self._result.phase in (0, 3) and self._result.nmt == 4))
        edit = ready and self._result.phase in (0, 3)
        self.view.new_node.setEnabled(bool(edit))
        self.view.apply_button.setEnabled(bool(edit and self.view.new_node.value() != self._result.configured_node))
        self.view.save_button.setEnabled(bool(ready and self._result.phase == 1))
        self.mode_view.set_context(self._mode_node,
                                   self._connected and not self._busy and not group_active)
        self.experiments_view.set_context(self._mode_node, self._connected, self._busy or group_active,
                                          self._motion_state, self._capabilities)
        self.sync_view.set_context(self._connected, not capturing
                                   and self._motion_state == 0 and "BUS_SCAN1" in self._capabilities,
                                   "SYNC_GROUP5" in self._capabilities, self._busy or campaign_active)
        self.campaign.refresh()
        if campaign_active:
            self.sync_view.stop.setEnabled(self._connected)
        self.stop_button.setEnabled(self.sync_view.stop.isEnabled() if group_active else self.mode_view.stop_button.isEnabled())
        self.stop_button.setVisible(campaign_active or self.tabs.currentWidget() is not self.simple_view)
        self.tabs.setTabEnabled(self.tabs.indexOf(self.acquisition_view), not group_active)
        self.simple_view.capabilities = self._capabilities
        self.simple_view.set_context(self._mode_node, self._connected, self._busy or group_active,
                                     self._motion_state, self._last_mode, self._problem)

    def _sync_status(self, result):
        self.sync_view.show_status(result)
        self.status.setText(self.sync_view.status.text())
        self._controls()

    def _sync_prepare(self, profile):
        if not self.sync_view.prepare.isEnabled():
            return
        # Same pending-demand attestation as existing Initialize, once for the group.
        if self._confirm("Initialize selected motors",
                         "Confirm each selected motor matches its configured supply, is secured, "
                         "has known entry and independently qualified pending-demand clearance, "
                         "with independent torque isolation and a sole CAN controller. "
                         "Apply temporary common configuration and prepare Mode 7?"):
            self._start("sync_prepare", (profile, self.mode_view.settings(), True))

    def _detect(self):
        node = self.simple_view.chosen_motor()
        self._start("detect", () if node is None else (node,))

    def _toggle_connection(self):
        self._start("disconnect" if self._connected else "connect")

    def _recover_can(self):
        answer = QMessageBox.question(
            self, "Recover CAN transport",
            "Confirm that CAN wiring is restored, the actuator is secured "
            "and independent physical torque isolation is maintained. "
            "Recover the CAN controller only?",
            QMessageBox.StandardButton.Yes | QMessageBox.StandardButton.No,
            QMessageBox.StandardButton.No,
        )
        if answer == QMessageBox.StandardButton.Yes:
            self._start("recover_can")

    def _fault_disable(self):
        if self._result is None or self._result.nmt != 4:
            return
        node = self._result.node
        if self._confirm("Fault disable",
            f"Node {node}: confirm the secured, unloaded actuator is continuously "
            "independently torque isolated, with rated supply and sole controller. "
            "Request terminal disable only? This does not clear retained targets "
            "or authorize motor restart."):
            self._start("fault_disable", (node,))

    def _confirm(self, title, message):
        return QMessageBox.question(
            self, title, message,
            QMessageBox.StandardButton.Yes | QMessageBox.StandardButton.No,
            QMessageBox.StandardButton.No,
        ) == QMessageBox.StandardButton.Yes

    def _apply_node(self):
        if self._result is None or self._result.phase not in (0, 3):
            return
        target = self.view.new_node.value()
        if self._confirm("Apply node ID",
            "Confirm one secured, unloaded motor, independent physical torque "
            "isolation and a sole CAN controller. Apply the new address without saving?"):
            self._start("apply_node", (self._result.node, target))

    def _save_node(self):
        if self._result is None or self._result.phase != 1:
            return
        if self._confirm("Save motor parameters",
            "The save flag can persist ALL current motor parameters, not just the address. "
            "Confirm the same motor remains connected, torque isolation is maintained, "
            "and its current configuration is reviewed. Save now?"):
            self._start("save_node", (self._result.configured_node,))

    def _initialize_motor(self):
        if self._mode_node is None:
            return
        settings = self.mode_view.settings()
        if self._confirm("Initialize motor",
            f"Confirm the actuator nameplate matches the selected {settings.nominal_voltage} V profile. "
            "Confirm a single secured, unloaded motor with known cold, healthy disabled, "
            "or verified clean shutdown followed by heartbeat loss. For retained Mode 7, "
            "independent qualification of pending-demand clearance is required; matching "
            "PDO counts or register readbacks alone do not establish it. Confirm rated supply, "
            "sole controller and continuous independent physical torque isolation. "
            "Confirm pending-demand clearance and apply the temporary common configuration?"):
            self._start("initialize_motor", (self._mode_node, settings, True))

    def _settings_changed(self):
        self._controls()
        self.status.setText("Common settings match verified initialization"
                            if self.mode_view.common_settings_match() else
                            "Common settings changed; initialize again to apply.")

    def _mode_status(self, result):
        # A poll queued before Detect/Initialize/Disconnect belongs to the
        # old session. Its result must not overwrite the new operation.
        if self._active_action and not self._active_action.startswith("mode_"):
            return
        self._motion_state = result.state
        self._last_mode = result
        self.mode_view.show_mode_state(result)
        self.log.observe_mode(result, self._mode_node)
        if result.state == 6:
            self.status.setText("Mode fault: " + result.reason +
                ("; initialize again" if result.reason.startswith("RECOVERABLE_TIMING_") else ""))
        elif result.state == 2:
            self.status.setText("Mode prepared; drive disabled")
        elif result.state in (3,4,5,7):
            self.status.setText({3:"Mode running",4:"Stopping motor",5:"Test complete; drive disabled",7:"Stopped; drive disabled"}[result.state])
        self._controls()

    def _clear_capture_token(self):
        self.observation_token.emit(None)

    def _finish_capture(self, state, reason):
        if self.experiments.capturing:
            self.experiments.finish(state, reason)
            self._clear_capture_token()

    def _begin_capture(self, args, boundary):
        view = self.experiments_view
        if not view.record.isChecked() or not args or self._mode_node is None:
            return
        token = self.experiments.begin({
            "name": view.run_name.text().strip() or f"Mode {args[0]} regression",
            "notes": view.notes.text(),
            "type": "custom velocity profile" if len(args) > 2 else "fixed regression",
            "profile": [{"speed_rpm": rpm, "hold_ms": hold} for rpm, hold in args[2].steps] if len(args) > 2 else None,
            "node": self._mode_node, "mode": args[0],
            "settling": asdict(args[1]) if len(args) > 1 else None,
            "initialization": asdict(self._initialized_report) if self._initialized_report else None,
            "requested_initialization": asdict(self.mode_view.settings()),
            "detection": asdict(self._detection_report) if self._detection_report else None,
            "desktop_version": version("robot-studio"), "firmware_revision": None,
            "connection_session": self._connection_session, "protocol_version": 3,
            "capabilities": sorted(self._capabilities),
            "status_poll_period_ms": 250,
            "native_observation_target_hz": (20 if args[0] in (1, 3) and
                                             "MODE_OBSERVE20" in self._capabilities else 5),
            "encoder_resolution": None, "gear_ratio": None,
            "units": {"position": "counts", "velocity": "raw", "current": "raw", "voltage": "raw"},
        }, boundary)
        self.observation_token.emit(token)
        view.follow_live()

    def _start(self, action, args=(), *, campaign_internal=False):
        if self.campaign.active and not campaign_internal:
            if action == "sync_stop":
                self.campaign.cancel()
            return
        if self._busy:
            return
        if self.sync_view.active and action not in ("sync_start", "sync_stop"):
            return
        if action == "sync_scan" and not self.sync_view.scan.isEnabled():
            return
        if action == "mode_prepare" and not self.mode_view.prepare_button.isEnabled():
            return
        if action == "mode_start" and not self.mode_view.start_button.isEnabled():
            return
        if action == "mode_prepare":
            self._finish_capture("interrupted", "New preparation requested")
            self._begin_capture(args, "MODE_PREPARE")
        elif action == "mode_start":
            if not self.experiments.capturing:
                self._begin_capture(self._prepared_args, "MODE_START")
            self.experiments.start_requested = True
            if self.experiments.capturing and self.tabs.currentWidget() is self.experiments_view:
                self.experiments_view.follow_live()
                self.experiments_view.tabs.setCurrentWidget(self.experiments_view.live_page)
        elif not action.startswith("mode_"):
            self._finish_capture("interrupted", action)
        self.experiments.event("OPERATOR_REQUEST", action=action)
        self._busy = True
        self._problem = ""
        self._active_action, self._active_args = action, tuple(args)
        if action == "mode_prepare" or not action.startswith("mode_"):
            self.log.history.reset_mode()
        if action == "mode_prepare":
            self.mode_view.invalidate_preparation()
        if not action.startswith("mode_"):
            self._initialized_report = None
            self._prepared_args = ()
            if action != "initialize_motor":
                self._detection_report = None
            self._result = None
            self._mode_node = None
            self._motion_state = 0
            self._last_mode = None
            self.view.clear()
            self.mode_view.clear()
        self.status.setText({"connect": "Connecting...", "disconnect": "Disconnecting...",
                             "detect": "Detecting motor...", "sync_scan": "Scanning motors...",
                             "sync_prepare": "Preparing motor group...", "sync_start": "Starting group...",
                             "sync_stop": "Stopping motor group...",
                             "recover_can": "Recovering CAN...",
                             "fault_disable": "Verifying fault disable...",
                             "apply_node": "Applying address...", "save_node": "Saving parameters...",
                             "initialize_motor": "Initializing motor...", "mode_prepare": "Preparing mode...",
                             "mode_start": "Starting mode...", "mode_stop": "Stopping mode...",
                             "mode_end": "Ending motor session..."}[action])
        if action == "mode_prepare" and args and args[0] == 7:
            self.status.setText("Preparing Mode 7...")
        detail = self.status.text()
        if action == "mode_prepare" and args:
            detail = f"Mode {args[0]} preparation"
            if len(args) > 1:
                s = args[1]
                detail += f" | settling {s.timeout_ms} ms, {s.samples} samples, {s.interval_ms} ms interval"
        elif action == "initialize_motor" and args:
            detail = f"Node {args[0]} initialization"
        self.log.append_event("INFO", "Request", detail)
        self._controls()
        self.request.emit(action, self.ports.currentText(), args)

    def _completed(self, action, result):
        if action != self._active_action:
            self.log.append_event("WARN", "Stale completion ignored", action)
            return
        submitted_args = self._active_args
        self._active_action, self._active_args = None, ()
        self._busy = False
        if action == "connect":
            self._connected = True
            self._connection_session = uuid4().hex
            self._capabilities = result
            self.simple_view.set_motors(())
            self.sync_view.set_motors(())
            self.status.setText("Connected to Studio firmware v3")
        elif action == "disconnect":
            self._connected = False
            self._connection_session = None
            self._capabilities = frozenset()
            self.status.setText("Disconnected")
        elif action == "sync_scan":
            self.simple_view.set_motors(result)
            self.sync_view.set_motors(result)
            self.status.setText(f"Scan complete: {len(result)} motor(s)")
        elif action in ("sync_prepare", "sync_start", "sync_stop"):
            self.sync_view.show_status(result)
            self.status.setText(self.sync_view.status.text())
        elif action == "recover_can":
            self.status.setText("CAN transport qualified; motor lock may remain; detect separately")
        elif action == "fault_disable":
            self.status.setText("Disable registers verified; pending-demand clearance unverified")
        elif action.startswith("mode_"):
            if action == "mode_prepare":
                self._prepared_args = submitted_args
                self.mode_view.mark_prepared(result, submitted_args)
            if action == "mode_start":
                self.experiments.event("START_ACKNOWLEDGED",
                                       meaning="Firmware accepted request; motion unverified")
            self._mode_status(result)
            if action == "mode_start" and result.state == 3:
                self.status.setText("Start accepted; awaiting motor feedback")
            if action == "mode_end":
                self._prepared_args = ()
                self._initialized_report = None
                self._finish_capture("ended", result.reason)
                if result.state == 0:
                    self.status.setText("Motor session ended")
        elif action == "initialize_motor":
            self._initialized_report = result
            self._motion_state = 1
            self._mode_node = result.node
            self.status.setText("Common configuration verified; drive not enabled")
        else:
            self._result = result
            self._detection_report = result
            self._mode_node = result.node if result.phase in (0, 3) else None
            self.view.show_detection(result)
            self.status.setText({1: "Address applied; Save separately",
                                 2: "Saved; repower required",
                                 3: "New address verified"}.get(result.phase, "Detection complete"))
        if action == "initialize_motor":
            self.mode_view.show_initialization(result)
            self.log.append_event("PASS", "Motor initialized",
                f"Node {result.node} | NMT {result.nmt} | heartbeat {result.producer} ms | "
                f"consumer {result.consumer & 0xffff} ms | current limit {result.current_limit} raw | "
                f"CW 0x{result.cw:04X} | SW 0x{result.sw:04X} | SYNC {result.sync}")
        elif action in ("detect", "apply_node", "save_node"):
            self.log.append_event("PASS", self.status.text(),
                f"Node {result.node} | configured {result.configured_node} | NMT {result.nmt} | "
                f"mode {result.mode} | SW 0x{result.statusword:04X}")
        elif not action.startswith("mode_"):
            self.log.append_event("INFO", self.status.text())
        self._controls()
        if action == "save_node":
            QMessageBox.information(self, "Node address saved",
                "Safely repower the motor to activate the saved node ID. "
                "Keep the ESP32 running and maintain independent physical torque isolation. "
                "Then press Detect Motor to verify the change.")

    def _failed(self, action, message, connected):
        if message == "CHOOSE_MOTOR":
            message = "Several motors are on the bus. Choose the motor to test, then click Detect motor"
        self._active_action, self._active_args = None, ()
        self._busy = False
        self._connected = connected
        self._problem = message
        if action.startswith("sync_"):
            self.sync_view.status.setText("Error: " + message)
        if action == "sync_scan":
            self.sync_view.set_motors(())
            self.simple_view.set_motors(())
        self.experiments.event("FAILURE", action=action, reason=message)
        if not connected or action in ("mode_prepare", "mode_start", "mode_status", "mode_end"):
            self._finish_capture("interrupted", message)
        if not connected:
            self._capabilities = frozenset()
            self._connection_session = None
        if connected and action in ("mode_prepare", "mode_start", "mode_stop", "mode_end"):
            self.mode_view.invalidate_preparation()
            self.status.setText("Error: " + message)
            self.log.append_event("ERROR", action.replace("_", " ").capitalize(), message)
            self._controls()
            return
        self._motion_state = 0
        self._last_mode = None
        self._result = None
        self._mode_node = None
        self.view.clear()
        self.mode_view.clear()
        self.status.setText("Error: " + message)
        self.log.append_event("ERROR", action.replace("_", " ").capitalize(), message)
        self._controls()

    def closeEvent(self, event):
        if self.acquisition_view.running:
            self.status.setText("A capture is running; wait for it to finish before closing.")
            event.ignore()
            return
        if self._busy or self._motion_state in (3,4) or self.sync_view.active or self.campaign.active:
            self.status.setText("Operation in progress; stop the motor before closing.")
            event.ignore()
            return
        self._finish_capture("interrupted", "Studio closed")
        self.thread.quit()
        self.thread.wait()
        if self.experiments.recorder is not None:
            self.experiments.recorder.done.wait(2.0)
        event.accept()
