"""Connect the characterization campaign to the existing Studio serial owner."""
from dataclasses import asdict
from datetime import datetime
import json
from pathlib import Path
from uuid import uuid4

from PySide6.QtCore import QObject, QTimer, Slot
from PySide6.QtWidgets import QGroupBox, QGridLayout, QLabel, QLineEdit, QPushButton, QSpinBox, QFileDialog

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
        self.candidate_path = QLineEdit()
        self.candidate_path.setPlaceholderText("Optional qualified group-gain JSON")
        self.browse = QPushButton("Choose file")
        self.browse.clicked.connect(self._choose_candidates)
        self.iterations = QSpinBox()
        self.iterations.setRange(1, 2147483647)
        self.iterations.setValue(30)
        self.gain_lower = QLineEdit()
        self.gain_upper = QLineEdit()
        self.gain_lower.setPlaceholderText("Optional: Kp, Ti, Position Kp")
        self.gain_upper.setPlaceholderText("Optional: Kp, Ti, Position Kp")
        self.gain_lower.setToolTip("Lower bounds: Velocity Kp, Ti, Position Kp")
        self.gain_upper.setToolTip("Upper bounds: Velocity Kp, Ti, Position Kp")
        layout.addWidget(QLabel("Lower gains"), 4, 0)
        layout.addWidget(self.gain_lower, 4, 1, 1, 2)
        layout.addWidget(QLabel("Upper gains"), 4, 3)
        layout.addWidget(self.gain_upper, 4, 4, 1, 2)
        self.tune = QPushButton("Auto-tune selected trajectory")
        self.tune.setEnabled(False)
        layout.addWidget(self.candidate_path, 2, 0, 1, 3)
        layout.addWidget(self.browse, 2, 3)
        layout.addWidget(QLabel("Candidate runs"), 2, 4)
        layout.addWidget(self.iterations, 2, 5)
        layout.addWidget(self.tune, 3, 0, 1, 3)
        self.resume = QPushButton("Resume Bayesian checkpoint")
        self.resume.setEnabled(False)
        layout.addWidget(self.resume, 3, 3, 1, 3)

    def _choose_candidates(self):
        filename, _ = QFileDialog.getOpenFileName(
            self, "Qualified candidate configurations", "", "JSON (*.json)")
        if filename:
            self.candidate_path.setText(filename)

    def campaign(self, view):
        selected = view.selected_angles()
        speeds = tuple(int(v.strip()) for v in self.speeds.text().split(","))
        periods = tuple(int(v.strip()) for v in self.periods.text().split(","))
        return Campaign(tuple(n for n, _ in selected),
                        tuple(a for _, a in selected),
                        None,
                        speeds, periods, self.reps.value())

    def refresh(self, ready, active):
        self.run.setEnabled(ready and not active)
        self.tune.setEnabled(ready and not active)
        self.resume.setEnabled(ready and not active)
        for widget in (self.speeds, self.periods, self.reps, self.candidate_path,
                       self.browse, self.iterations,
                       self.gain_lower, self.gain_upper):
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
        self.panel.tune.clicked.connect(self.start_tuning)
        self.panel.resume.clicked.connect(self.resume_tuning)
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
        self.panel.tune.setEnabled(self.panel.tune.isEnabled() and
                                   "SYNC_GAINS1" in self.window._capabilities)
        self.panel.resume.setEnabled(
            self.panel.resume.isEnabled() and
            "SYNC_GAINS1" in self.window._capabilities
        )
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

    @Slot()
    def start_tuning(self):
        w = self.window
        if self.active or not w.sync_view.prepare.isEnabled():
            return
        try:
            if "SYNC_GAINS1" not in w._capabilities:
                raise ValueError("Firmware must advertise SYNC_GAINS1")
            from .online_tuning import OnlineTuningExecutor, load_candidates
            profile = w.sync_view._profile()
            path = self.panel.candidate_path.text().strip()
            candidates = load_candidates(path, profile.nodes) if path else ()
            budget = self.panel.iterations.value()
            envelopes = None

            lower_text = self.panel.gain_lower.text().strip()
            upper_text = self.panel.gain_upper.text().strip()

            if not candidates and bool(lower_text) != bool(upper_text):
                raise ValueError("Enter both optional bounds or leave both blank")

            if not candidates and lower_text and upper_text:
                from .gain_parameters import GainParameters
                from .search_envelope import GainSearchEnvelope

                def parse_bounds(widget):
                    values = tuple(
                        int(v.strip())
                        for v in widget.text().split(",")
                    )
                    if len(values) != 3:
                        raise ValueError("Enter three gain bounds")
                    return GainParameters(*values)

                envelope = GainSearchEnvelope(
                    parse_bounds(self.panel.gain_lower),
                    parse_bounds(self.panel.gain_upper),
                )
                envelopes = tuple(
                    envelope for _ in profile.nodes
                )
            axes = "\n".join(f"J{n}: {a:+g} deg"
                             for n, a in w.sync_view.selected_angles())
            if not w._confirm(
                "Auto-tune trajectory",
                f"{axes}\nRotor RPM: {profile.desired_rpm}; period: {profile.period_ms} ms.\n"
                f"Baseline, up to {min(budget, len(candidates)) if candidates else budget} candidate runs, "
                "one independent validation, then verified disabled configuration.\n"
                "Blank bounds use automatic local gain exploration around the best measured configuration. Experimental gains are not stability-certified. "
                "Confirm the existing initialization and independent torque-cutoff "
                "prerequisites for the entire supervised sequence. Stop All cancels. "
                "No automatic restart after a fault. Gains are not saved to flash."):
                return
            self._settings = w.mode_view.settings()
            folder = Path(__file__).resolve().parents[4] / "diagnostics" / "dynamic_characterization"
            self._folder = folder / (datetime.now().strftime("%Y%m%d_%H%M%S") + "_tune_" + uuid4().hex[:8])
            self._cancel_requested = False
            engine = OnlineTuningExecutor(
                profile, self._folder, candidates, budget,
                envelopes=envelopes,
                settings=self._settings,
            )
            self.controller.start_executor(engine)
            w._controls()
        except (ImportError, ValueError, TypeError, OSError, RuntimeError) as exc:
            self.panel.status.setText(str(exc))

    @Slot()
    def resume_tuning(self):
        w = self.window
        if self.active or not w.sync_view.prepare.isEnabled():
            return

        try:
            if "SYNC_GAINS1" not in w._capabilities:
                raise ValueError("Firmware must advertise SYNC_GAINS1")

            from .online_tuning import OnlineTuningExecutor

            root = Path(__file__).resolve().parents[4] / "diagnostics" / "dynamic_characterization"

            filename, _ = QFileDialog.getOpenFileName(
                w, "Resume Bayesian checkpoint",
                str(root), "Autotuning checkpoint (autotuning.json)"
            )

            if not filename:
                return

            engine = OnlineTuningExecutor.from_checkpoint(filename)

            settings = w.mode_view.settings()
            settings.values()

            if engine.initialization_settings is None:
                raise ValueError(
                    "Checkpoint lacks original initialization settings"
                )

            if asdict(settings) != engine.initialization_settings:
                raise ValueError(
                    "Initialization settings differ from saved checkpoint"
                )

            if w.sync_view._profile() != engine.profile:
                raise ValueError(
                    "Match the saved motor selection and trajectory before resuming"
                )

            completed = sum(
                t["kind"] == "candidate" for t in engine.trials
            )

            if not w._confirm(
                "Resume Bayesian optimization",
                f"Completed candidates: {completed}/{engine.iterations}\\n"
                f"Resume experiment: {engine.current.number} ({engine.kind})\\n"
                f"Saved observations: {len(engine.optimizer.observations)}\\n\\n"
                "Confirm independently verified fault recovery, stationary disabled "
                "actuators, pending-demand clearance, original trajectory reference "
                "and existing initialization and torque-cutoff prerequisites. "
                "Use the original motor setup and operating conditions. "
                "The interrupted experiment restarts from its beginning."
            ):
                return

            self._settings = w.mode_view.settings()
            self._folder = engine.folder
            self._pending = None
            self._sent_prepare = False
            self._cancel_requested = False

            self.controller.start_executor(engine)
            w._controls()

        except (ImportError, ValueError, TypeError, KeyError,
                OSError, RuntimeError) as exc:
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
