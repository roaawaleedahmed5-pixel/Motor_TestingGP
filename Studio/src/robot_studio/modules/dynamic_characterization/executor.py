from pathlib import Path
from .recorder import TrajectoryRecorder
import json
"""Event-driven characterization campaign state."""

from dataclasses import asdict

from .analytics import (
    parse_diagnostic,
    tracking_metrics,
    export_results,
)


class CampaignExecutor:
    def __init__(self, campaign, folder):
        self.plan = campaign.experiments()
        self.folder = Path(folder)
        self.index = 0
        self.results = []
        self.terminal = {}
        self.metrics = {}
        self.diagnostics = []
        self.recorder = TrajectoryRecorder()
        self.phase = "idle"

    @property
    def current(self):
        return self.plan[self.index]

    @property
    def active(self):
        return self.phase in ("preparing", "running")

    @property
    def progress(self):
        return self.index, len(self.plan)

    def mark_running(self):
        if self.phase != "preparing":
            raise RuntimeError("Campaign is not preparing")
        self.phase = "running"

    def begin(self):
        if self.phase != "idle":
            raise RuntimeError("Campaign cannot begin in " + self.phase)
        self.recorder.reset()
        self.terminal.clear()
        self.metrics.clear()
        self.diagnostics.clear()
        self.phase = "preparing"
        return self.current.profile

    def observe_log(self, line):
        if self.phase in ("preparing", "running"):
            self.recorder.observe(line)
        if self.phase not in ("preparing", "running"):
            return

        diagnostic = parse_diagnostic(line)
        if diagnostic is None:
            return

        kind, fields = diagnostic
        self.diagnostics.append(line)

        if kind == "SYNC_TRACK_STATS":
            result = tracking_metrics(fields)
            if result is not None:
                self.metrics[result["node"]] = result

    def observe_status(self, status):
        if not self.active:
            return

        if status.node not in self.current.profile.nodes:
            return

        if status.state in (5, 6, 7):
            self.terminal[status.node] = status

    def outcome(self):
        nodes = set(self.current.profile.nodes)

        if not nodes.issubset(self.terminal):
            return None

        if any(s.state != 5 or not s.disable_verified
               for s in self.terminal.values()):
            return "failed"

        if not nodes.issubset(self.metrics):
            return None

        return "complete"

    def finish(self, outcome):
        folder = Path(self.folder)
        folder.mkdir(parents=True, exist_ok=True)
        base = f"experiment_{self.current.number:03d}"
        prefix = base
        attempt = 1
        while any(folder.glob(f"{prefix}*")):
            attempt += 1
            prefix = f"{base}_attempt_{attempt:03d}"
        self.recorder.export(folder / f"{prefix}_trajectory.csv")
        (folder / f"{prefix}_quality.json").write_text(
            json.dumps(self.recorder.quality(), indent=2),
            encoding="utf-8"
        )
        experiment = self.current
        profile = experiment.profile

        for node in profile.nodes:
            status = self.terminal.get(node)

            row = {
                "experiment": experiment.number,
                "attempt": attempt,
                "repetition": experiment.repetition,
                "node": node,
                "desired_rpm": profile.desired_rpm,
                "period_ms": profile.period_ms,
                "duration_ms": profile.duration_ms,
                "tracking_tolerance_deg": None,
                "outcome": outcome,
                **self.metrics.get(node, {}),
            }

            if status is not None:
                row.update({
                    "terminal_state": status.state,
                    "disable_verified": status.disable_verified,
                    "reason": status.reason,
                    "cycles": status.cycles,
                })

                if status.feedback_valid and status.reference is not None:
                    row["return_error_counts"] = (
                        status.actual - status.reference
                    )

            self.results.append(row)

        self.folder.mkdir(parents=True, exist_ok=True)

        (self.folder / f"{prefix}.log").write_text(
            "\n".join(self.diagnostics),
            encoding="utf-8",
        )

        records = []
        for line in self.diagnostics:
            parsed = parse_diagnostic(line)
            if parsed is not None:
                kind, fields = parsed
                records.append({"kind": kind, **fields})

        (folder / f"{prefix}_diagnostics.json").write_text(
            json.dumps(records, indent=2),
            encoding="utf-8",
        )

        export_results(self.folder, self.results)

        if outcome != "complete":
            self.phase = "failed"
            return False

        self.index += 1

        if self.index == len(self.plan):
            self.phase = "complete"
            return False

        self.phase = "idle"
        return True
