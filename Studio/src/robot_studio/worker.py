"""Application coordinator; queued Qt slots and a single serial owner."""
import time

from PySide6.QtCore import QObject, QTimer, Signal, Slot
from .communication.connection import Connection
from .communication.protocol import (
    DeviceError, recover_command, parse_recovery,
    fault_disable_command, parse_fault_disabled,
)
from .modules.motor_testing.service import MotorService
from .modules.mode_testing.service import ModeTestingService
from .modules.sync_testing.service import SyncTestingService


class Worker(QObject):
    completed = Signal(str, object)
    failed = Signal(str, str, bool)
    log = Signal(str)
    mode_status = Signal(object)
    bus_nodes = Signal(object)
    sync_status = Signal(object)
    sync_telemetry = Signal(str)
    sync_terminal_collected = Signal()
    experiment_observation = Signal(str, object, object, object)

    def __init__(self):
        super().__init__()
        self._connection = Connection(self._log_line)
        self._observation_token = None
        self._observed_mode = None
        self._motor = MotorService(self._connection)
        self._modes = ModeTestingService(self._connection)
        self._sync = SyncTestingService(self._connection)
        self._sync_session = False
        self._sync_phase = 0
        self._sync_finalize_deadline = None
        self._sync_index = 0
        self._sync_terminal = set()
        self._timer = None
        self._action = None
        self._mode_session = False
        self._queued = None
        self._chain = []
        self._next_status = 0.0

    def _observe(self, kind, value):
        self.experiment_observation.emit(kind, value, time.monotonic_ns(), time.time_ns())

    def _log_line(self, line):
        if (self._sync_session and
                line.startswith("SYNC_FINALIZE,")):
            if self._sync_finalize_deadline is None:
                self._sync_finalize_deadline = time.monotonic() + 85.0
            self._connection.extend_pending_deadline(
                self._sync_finalize_deadline)
        if line.startswith(("SYNC_", "TIVA_CAN_STATUS,", "INIT_GAIN_")):
            self.sync_telemetry.emit(line)
        self.log.emit(line)
        if self._observation_token is not None:
            self._observe("raw", line)

    @Slot(object)
    def set_observation_token(self, token):
        self._observation_token = token

    @Slot()
    def start_monitor(self):
        self._timer = QTimer(self)
        self._timer.setInterval(10)
        self._timer.timeout.connect(self._poll)
        self._timer.start()

    def _failure(self, action, exc):
        self._sync_finalize_deadline = None
        self._action = None
        self._chain = []
        queued, self._queued = self._queued, None
        if not isinstance(exc, DeviceError):
            self._mode_session = False
            self._sync_session = False
            try:
                self._connection.close()
            except Exception as close_error:
                self.log.emit(str(close_error))
        elif action == "sync_status":
            self._sync_session = False
            self._connection.close()
        elif action not in ("mode_prepare", "mode_start", "mode_stop", "mode_end"):
            self._mode_session = False
        self.failed.emit(queued[0] if queued else action, str(exc), self._connection.connected)

    @Slot()
    def _poll(self):
        try:
            completion = self._connection.poll()
            if completion is not None and self._chain:
                # One action, several requests: bus scan then detect, or a custom table.
                if self._action == "detect" and completion.value is not None:
                    self.bus_nodes.emit(completion.value)
                self._chain.pop(0)()
                return
            if completion is not None:
                action, self._action = self._action, None
                if action is None:
                    raise RuntimeError("Response without an active operation")
                if action == "initialize_motor":
                    self._mode_session = True
                    self._next_status = 0.0
                if action.startswith("mode_"):
                    self._observed_mode = completion.value.mode
                if self._observation_token is not None and action.startswith("mode_"):
                    self._observe("status", completion.value)
                if action in ("sync_prepare", "sync_start", "sync_stop", "sync_status"):
                    value = completion.value
                    if action == "sync_prepare":
                        self._sync_finalize_deadline = None
                        self._sync_terminal.clear()
                        self._sync_index = 0
                    self._sync_phase = value.state
                    self.sync_status.emit(value)
                    if value.state in (1, 2, 3, 4):
                        self._sync_session = True
                    else:
                        self._sync_terminal.add(value.node)
                        self._sync_session = len(self._sync_terminal) < value.count
                    if value.count:
                        self._sync_index = (self._sync_index + 1) % value.count
                    if action != "sync_status":
                        self.completed.emit(action, value)
                    if value.state in (5, 6, 7) and not self._sync_session:
                        self._sync_finalize_deadline = None
                        self.sync_terminal_collected.emit()
                elif action == "mode_status":
                    self.mode_status.emit(completion.value)
                    self._mode_session = (completion.value.state not in (0, 6) or
                                          completion.value.reason=="RECOVERABLE_TIMING_FAULT")
                elif action and action.startswith("mode_"):
                    self._mode_session = (completion.value.state not in (0,6) or
                                          completion.value.reason=="RECOVERABLE_TIMING_FAULT")
                    self.completed.emit(action, completion.value)
                elif action == "disconnect":
                    self._connection.close()
                    self._mode_session = False
                    self.completed.emit(action, None)
                elif action == "connect":
                    self.completed.emit(action, frozenset(self._connection.capabilities))
                else:
                    self.completed.emit(action, completion.value)
                if self._queued is not None:
                    queued, self._queued = self._queued, None
                    self.execute(*queued)
            elif (self._sync_session and not self._connection.pending and
                  self._action is None and time.monotonic() >= self._next_status):
                self._next_status = time.monotonic() + 0.10
                self._action = "sync_status"
                if self._sync_phase == 1:
                    self._sync.request("STATUS", self._sync_index, timeout=85)
                elif self._sync_finalize_deadline is not None:
                    remaining = self._sync_finalize_deadline - time.monotonic()
                    if remaining <= 0:
                        raise TimeoutError("Synchronization finalization timed out")
                    self._sync.request(
                        "STATUS", self._sync_index,
                        timeout=remaining, retries=0)
                else:
                    self._sync.request(
                        "STATUS", self._sync_index,
                        timeout=0.6, retries=2)
            elif (self._mode_session and not self._connection.pending and
                  self._action is None and time.monotonic() >= self._next_status):
                self._next_status = time.monotonic() + 0.25
                self._action = "mode_status"
                token = (self._observation_token
                         if "MODE_OBSERVE1" in self._connection.capabilities else None)
                rate = (20 if token is not None and self._observed_mode in (1, 3)
                        and "MODE_OBSERVE20" in self._connection.capabilities else None)
                extra = rate == 20 and "MODE_OBSERVE_AUX1" in self._connection.capabilities
                self._modes.operation("STATUS", observation_token=token, observation_rate=rate,
                                      observation_auxiliary=extra)
        except Exception as exc:
            self._failure(self._action or "connection", exc)

    @Slot()
    def shutdown(self):
        if self._timer is not None:
            self._timer.stop()
        self._action = None
        self._queued = None
        self._chain = []
        self._mode_session = False
        try:
            self._connection.close()
        except Exception as exc:
            self.log.emit(str(exc))

    @Slot(str, str, object)
    def execute(self, action, port, args):
        if self._action in ("mode_status", "sync_status") and self._queued is None:
            self._queued = (action, port, args)
            return
        if self._action is not None or self._connection.pending:
            # The GUI must receive a terminal outcome for every submitted
            # operation. Do not silently leave its busy flag latched.
            self.failed.emit(action, "Another serial operation is pending", self._connection.connected)
            return
        if action.startswith("sync_") and self._mode_session:
            self.failed.emit(action, "End motor session before scanning", self._connection.connected)
            return
        if self._sync_session and action not in ("sync_start", "sync_stop"):
            self.failed.emit(action, "Group session in progress", self._connection.connected)
            return
        self._action = action
        if action not in ("initialize_motor", "mode_prepare", "mode_start", "mode_stop", "mode_end", "disconnect"):
            self._mode_session = False
        try:
            if action == "connect":
                self._connection.connect(port)
            elif action == "disconnect":
                if self._mode_session:
                    self._modes.operation("END")
                    return
                self._connection.close()
                self._action = None
                self.completed.emit(action, None)
                return
            elif action == "recover_can":
                self._connection.request(recover_command, parse_recovery, 10)
            elif action == "fault_disable":
                self._connection.request(
                    lambda request_id: fault_disable_command(request_id, *args),
                    parse_fault_disabled, 45)
            elif action == "apply_node":
                self._motor.apply_node(*args)
            elif action == "save_node":
                self._motor.save_node(*args)
            elif action == "initialize_motor":
                self._modes.initialize(*args)
            elif action == "mode_prepare" and len(args) > 2 and args[2] is not None:
                self._chain = self._modes.profile_requests(*args)
                self._chain.pop(0)()
            elif action in ("mode_prepare", "mode_start", "mode_stop", "mode_end"):
                self._modes.operation(action[5:].upper(), *args)
            elif action in ("sync_prepare", "sync_start", "sync_stop"):
                if "SYNC_GROUP5" not in self._connection.capabilities:
                    raise DeviceError("SYNC_GROUP_UNSUPPORTED")
                if action == "sync_prepare":
                    if (args[0].gains or args[0].read_gains) and "SYNC_GAINS1" not in self._connection.capabilities:
                        raise DeviceError("SYNC_GAINS_UNSUPPORTED")
                    self._chain = self._sync.prepare_requests(*args)
                    self._chain.pop(0)()
                else:
                    self._sync.request("START" if action == "sync_start" else "STOP")
            elif action == "sync_scan":
                if "BUS_SCAN1" not in self._connection.capabilities:
                    raise DeviceError("BUS_SCAN_UNSUPPORTED")
                self._motor.scan()
            elif action == "detect":
                if "BUS_SCAN1" in self._connection.capabilities:
                    wanted = args[0] if args else None
                    self._chain = [lambda: self._motor.select(wanted), self._motor.detect]
                    self._motor.scan()
                else:
                    self._motor.detect()
            else:
                raise RuntimeError("Invalid action")
            if not self._connection.pending:
                raise RuntimeError("Operation did not start a request")
        except Exception as exc:
            self._failure(action, exc)
