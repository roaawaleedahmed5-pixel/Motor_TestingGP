"""Connect the characterization campaign to the existing Studio serial owner."""
from dataclasses import asdict
from datetime import datetime
import json
from pathlib import Path
from uuid import uuid4

from PySide6.QtCore import QObject, QTimer, Slot
from PySide6.QtWidgets import QGroupBox, QGridLayout, QLabel, QLineEdit, QPushButton, QSpinBox

from .controller import CampaignController
from .dynamic_characterization import Campaign
from ..sync_testing.service import MODE7_HOLD_MS


class CampaignPanel(QGroupBox):
    def __init__(self, parent=None):
        super().__init__("Dynamic characterization", parent)
        layout = QGridLayout(self)
        self.speeds = QLineEdit(",".join(map(str, Campaign.speeds)))
        self.periods = QLineEdit(",".join(map(str, Campaign.periods)))
        self.reps = QSpinBox()
        self.reps.setRange(1, 2147483647)
        self.reps.setValue(Campaign.repetitions)
        self.run = QPushButton("Run characterization")
        self.run.setEnabled(False)
        self.status = QLabel("Select motors and angles in the table above.")
        self.status.setWordWrap(True)
        layout.addWidget(QLabel("Rotor RPMs"), 0, 0)
        layout.addWidget(self.speeds, 0, 1)
        layout.addWidget(QLabel("Periods (ms)"), 0, 2)
        layout.addWidget(self.periods, 0, 3)
        layout.addWidget(QLabel("Repeats"), 0, 4)
        layout.addWidget(self.reps, 0, 5)
        layout.addWidget(self.run, 1, 0, 1, 2)
        layout.addWidget(self.status, 1, 2, 1, 4)

    def campaign(self, view):
        selected = view.selected_angles()
        speeds = tuple(int(v.strip()) for v in self.speeds.text().split(","))
        periods = tuple(int(v.strip()) for v in self.periods.text().split(","))
        return Campaign(tuple(n for n, _ in selected),
                        tuple(a for _, a in selected),
                        view.tracking.value() or None,
                        speeds, periods, self.reps.value())

    def refresh(self, ready, active):
        self.run.setEnabled(ready and not active)
        for widget in (self.speeds, self.periods, self.reps):
            widget.setEnabled(not active)


class CampaignIntegration(QObject):
    def __init__(self, window):
        super().__init__(window)
        self.window = window
        self.panel = window.sync_view.campaign_panel
        self.controller = CampaignController()
        self._pending = None
        self._sent_prepare = False
        self._cancel_requested = False
        self._settings = None
        self._folder = None
        self.panel.run.clicked.connect(self.start)
        self.controller.prepare_requested.connect(self._prepare)
        self.controller.prepared.connect(self._start_motion)
        self.controller.stop_requested.connect(self._stop)
        self.controller.progress_changed.connect(self.panel.status.setText)
        self.controller.finished.connect(self._finished)
        window.worker.sync_telemetry.connect(self._log)
        window.worker.sync_status.connect(self._status)
        window.worker.sync_terminal_collected.connect(self._terminal)
        window.worker.failed.connect(self._failure)

    @property
    def active(self):
        return self.controller.active

    def refresh(self):
        self.panel.refresh(self.window.sync_view.prepare.isEnabled(), self.active)
        if self.active and self._pending is not None:
            QTimer.singleShot(0, self._dispatch)

    @Slot()
    def start(self):
        w = self.window
        if self.active or not w.sync_view.prepare.isEnabled():
            return
        try:
            campaign = self.panel.campaign(w.sync_view)
            plan = campaign.experiments()
            if not plan:
                raise ValueError("Select motors, speeds and periods")
            settings = w.mode_view.settings()
            seconds = sum(e.profile.duration_ms + 2 * MODE7_HOLD_MS for e in plan) / 1000
            axes = "\n".join(
                f"J{node}: {angle:+g} deg"
                for node, angle in zip(campaign.nodes, campaign.angles)
            )
            profiles = "\n".join(
                f"{e.number}: {e.profile.desired_rpm} RPM | "
                f"{e.profile.period_ms} ms | "
                f"{e.profile.duration_ms / 1000:.3f} s | "
                f"counts={e.profile.offsets}"
                for e in plan
            )

            if not w._confirm(
                "Run characterization",
                f"{len(plan)} experiments; planned motion {seconds/60:.1f} min, plus preparation. "
                f"\n\nConfigured displacement:\n{axes}\n\n"
                f"Experiment profiles:\n{profiles}\n\n"
                "The selected motors repeat the entered out-and-back angles. "
                "Confirm the existing motor initialization and motion prerequisites "
                "for the entire supervised sequence, including known entry, configured "
                "supply, independent pending-demand clearance, torque isolation during "
                "preparation, secured actuators, and sole CAN controller. "
                "Further experiments follow only verified clean completion. Stop All cancels."):
                return
            folder = Path(__file__).resolve().parents[4] / "diagnostics" / "dynamic_characterization"
            self._folder = folder / (datetime.now().strftime("%Y%m%d_%H%M%S") + "_" + uuid4().hex[:8])
            self._folder.mkdir(parents=True, exist_ok=False)
            self._settings = settings
            (self._folder / "campaign.json").write_text(json.dumps({
                "campaign": asdict(campaign),
                "settings": asdict(settings),
                "experiments": [asdict(e) for e in plan],
            }, indent=2), encoding="utf-8")
            self._cancel_requested = False
            self.controller.start(campaign, self._folder)
            w._controls()
        except (ValueError, OSError, RuntimeError) as exc:
            self.panel.status.setText(str(exc))

    def _prepare(self, profile):
        self._sent_prepare = False
        self._pending = ("sync_prepare", (profile, self._settings, True))
        self.refresh()

    def _start_motion(self):
        self._pending = ("sync_start", ())
        self.refresh()

    def cancel(self):
        if self.active and not self._cancel_requested:
            self._cancel_requested = True
            self.controller.cancel()

    def _stop(self):
        if not self._sent_prepare:
            self._pending = None
            self.controller.terminal_collected()
            return
        self._pending = ("sync_stop", ())
        self.refresh()

    @Slot(str)
    def _log(self, line):
        self.controller.observe_log(line)

    @Slot()
    def _terminal(self):
        self.controller.terminal_collected()

    @Slot(object)
    def _status(self, result):
        self.controller.observe_status(result)
        self.controller.operation_ready(result)

    @Slot()
    def _dispatch(self):
        w = self.window
        if not self.active or self._pending is None or w._busy or not w._connected:
            return
        action, args = self._pending
        if action == "sync_prepare":
            if w.sync_view.active:
                return
            self._sent_prepare = True
        elif action == "sync_start" and (self._cancel_requested or w.sync_view.state != 2):
            return
        elif action == "sync_stop" and not w.sync_view.active:
            return
        self._pending = None
        w._start(action, args, campaign_internal=True)

    @Slot(str, str, bool)
    def _failure(self, action, message, connected):
        if not self.active:
            return
        self._pending = None
        self.controller.fail(message)
        if connected and self.window.sync_view.active and action != "sync_stop":
            self.window._start("sync_stop")

    def _finished(self, message):
        self._pending = None
        self.panel.status.setText(f"{message} | {self._folder}")
        self.window._controls()
