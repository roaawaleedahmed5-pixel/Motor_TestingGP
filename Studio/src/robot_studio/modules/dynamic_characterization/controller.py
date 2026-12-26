"""Event-driven campaign orchestration using the existing worker."""

from PySide6.QtCore import QObject, QTimer, Signal

from .executor import CampaignExecutor


class CampaignController(QObject):
    prepare_requested = Signal(object)
    prepared = Signal()
    stop_requested = Signal()
    progress_changed = Signal(str)
    finished = Signal(str)

    def __init__(self, parent=None):
        super().__init__(parent)
        self.executor = None
        self._cancelled = False
        self._terminal_ready = False
        self._prepared_notified = False

        self._telemetry_timer = QTimer(self)
        self._telemetry_timer.setSingleShot(True)
        self._telemetry_timer.setInterval(5000)
        self._telemetry_timer.timeout.connect(self._telemetry_timeout)

    @property
    def active(self):
        return self.executor is not None and self.executor.active

    def start(self, campaign, folder):
        if self.active:
            raise RuntimeError("Campaign already active")

        self.start_executor(CampaignExecutor(campaign, folder))

    def start_executor(self, executor):
        if self.active:
            raise RuntimeError("Campaign already active")
        self.executor = executor
        self._cancelled = False
        self._prepare_next()

    def _prepare_next(self):
        self._terminal_ready = False
        self._prepared_notified = False
        profile = self.executor.begin()
        index, total = self.executor.progress

        self.progress_changed.emit(
            f"Experiment {index + 1}/{total} | "
            f"{profile.desired_rpm} RPM | "
            f"{profile.period_ms} ms | Preparing"
        )

        trials = getattr(self.executor, "trials", [])

        if trials:
            latest = trials[-1]["cost"]
            best = min(t["cost"] for t in trials)

            self.progress_changed.emit(
                f"Experiment {index + 1}/{total} | "
                f"Latest cost: {latest:.6f} | "
                f"Best cost: {best:.6f}"
            )

        self.prepare_requested.emit(profile)

    def observe_log(self, line):
        if not self.active:
            return

        try:
            self.executor.observe_log(line)
        except (ValueError, KeyError, OverflowError) as exc:
            self.progress_changed.emit(
                f"Invalid telemetry: {exc}"
            )

        self._evaluate()

    def observe_status(self, status):
        if not self.active:
            return

        if status.node not in self.executor.current.profile.nodes:
            return

        self.executor.observe_status(status)

        if status.state == 3 and self.executor.phase == "preparing":
            self.executor.mark_running()
            self.progress_changed.emit("Experiment running")

    def operation_ready(self, status):
        if not self.active or self._cancelled:
            return

        if (
            status.state == 2
            and status.prepared == status.count
            and self.executor.phase == "preparing"
            and not self._prepared_notified
        ):
            self._prepared_notified = True
            self.progress_changed.emit(
                "Prepared; awaiting start authorization"
            )
            hook = getattr(self.executor, "ready_action", None)
            if hook is None:
                self.prepared.emit()
                return
            try:
                action = hook()
            except Exception as exc:
                self.executor.abort_reason = str(exc)
                action = "abort"
            if action == "start":
                self.prepared.emit()
            else:
                self.progress_changed.emit(
                    self.executor.abort_reason or "Verified gains; closing disabled session"
                )
                self.stop_requested.emit()

    def terminal_collected(self):
        if not self.active:
            return

        self._terminal_ready = True
        self._evaluate()

        if self.active and self._terminal_ready:
            self._telemetry_timer.start()

    def _evaluate(self):
        if not self.active or not self._terminal_ready:
            return

        if self._cancelled:
            self._finish("cancelled")
            return

        outcome = self.executor.outcome()

        if outcome is not None:
            self._finish(outcome)

    def _telemetry_timeout(self):
        if self.active and self._terminal_ready:
            self._finish("incomplete_telemetry")

    def cancel(self):
        if not self.active:
            return

        self._cancelled = True
        self.progress_changed.emit("Cancellation requested")

        if self._terminal_ready:
            self._finish("cancelled")
        else:
            self.stop_requested.emit()

    def fail(self, reason):
        if not self.active:
            return

        self.progress_changed.emit(str(reason))

        # Accept only an already verified, fully collected result.
        # Never automatically prepare another experiment after link loss.
        if not self._cancelled and self.executor.outcome() == "complete":
            self._telemetry_timer.stop()
            self._terminal_ready = False
            try:
                self.executor.finish("complete")
            except Exception as exc:
                self.executor.phase = "failed"
                self.finished.emit(f"Experiment processing failed: {exc}")
                return

            self.finished.emit(
                "Completed result saved; campaign paused after communication loss"
            )
            return

        self._finish("communication_failure")

    def _finish(self, outcome):
        self._telemetry_timer.stop()
        self._terminal_ready = False

        try:
            advance = self.executor.finish(outcome)
        except Exception as exc:
            self.executor.phase = "failed"
            if hasattr(self.executor, "abort_reason"):
                self.executor.abort_reason = str(exc)
                # Preserve the last atomically committed checkpoint.
                # Processing may have partially mutated optimizer state.
            self.finished.emit(f"Experiment processing failed: {exc}")
            return

        if advance and not self._cancelled:
            self._prepare_next()
        else:
            self.finished.emit(outcome)
