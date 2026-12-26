"""Joint-tuple Bayesian tuning over an explicitly qualified candidate pool.

Only the existing campaign worker owns the serial connection. The optimizer
never emits CAN or serial commands and never changes the selected trajectory.
"""
from dataclasses import asdict, replace
from pathlib import Path
import json
import math
import os

from .dynamic_characterization import Experiment
from .executor import CampaignExecutor
from .gain_parameters import GainParameters
from .objective import TrackingObjective
from .optimizer import BayesianOptimizer
from .convergence import ConvergenceMonitor, ConvergenceSettings
from .identification import identify_baseline
from .candidates import generate_group_candidates
from .adaptive_search import AdaptiveGainSearch
from ..sync_testing.service import counts_to_degrees, SyncProfile


def load_candidates(path, nodes):
    """Each JSON entry maps every selected node to three raw AVATAR gains."""
    data = json.loads(Path(path).read_text(encoding="utf-8-sig"))
    if not isinstance(data, dict) or set(data) != {"candidates"}:
        raise ValueError("Expected a JSON object with a candidates array")
    if not isinstance(data["candidates"], list):
        raise ValueError("Expected a candidates array")
    keys = {str(n) for n in nodes}
    result = []
    for entry in data["candidates"]:
        if not isinstance(entry, dict) or set(entry) != keys:
            raise ValueError("Each candidate must specify every selected node")
        gains = []
        for node in nodes:
            values = entry[str(node)]
            if not isinstance(values, list) or len(values) != 3 or any(
                    type(v) is not int for v in values):
                raise ValueError("Use three integer raw gains per node")
            gains.append(GainParameters(*values))
        group = tuple(gains)
        if group not in result:
            result.append(group)
    return tuple(result)


def coordinates(group):
    return tuple(float(x) for g in group for x in g.normalized())


class _InitialPlan:
    def __init__(self, profile):
        self.profile = profile

    def experiments(self):
        return (Experiment(1, 1, self.profile),)


class OnlineTuningExecutor(CampaignExecutor):
    """Baseline, sequential ranked trials, independent repeat, disabled commit."""

    def __init__(self, profile, folder, candidates, iterations,
                 envelopes=None, *, settings=None, _restoring=False):
        if iterations < 1:
            raise ValueError("Iteration budget must be positive")
        if profile.gains or profile.read_gains:
            raise ValueError("Start with an ordinary Sync profile")
        if not any(profile.offsets):
            raise ValueError("Select a nonzero characterization trajectory")
        super().__init__(_InitialPlan(replace(profile, read_gains=True)), folder)
        self.profile = profile
        self.nodes = profile.nodes
        self.candidates = tuple(candidates)
        self.envelopes = envelopes
        self.adaptive = AdaptiveGainSearch() if not self.candidates and envelopes is None else None
        self._evaluated_groups = {}
        self.iterations = iterations
        self.convergence = ConvergenceMonitor()
        self.identification = None
        self.stop_reason = None
        self.optimizer = BayesianOptimizer(dimensions=3 * len(self.nodes))
        self.kinds = ["baseline"]
        self.original = None
        self.original_objectives = None
        self.readback = {}
        self.verified = {}
        self.trials = []
        self.selection = None
        self.validation = None
        self.configured = None
        self.abort_reason = None
        self.interruptions = []
        self.initialization_settings = (
            asdict(settings) if settings is not None else None
        )
        if not _restoring:
            self._save()

    @classmethod
    def from_checkpoint(cls, path):
        path = Path(path)
        state = json.loads(path.read_text(encoding="utf-8"))

        if state.get("checkpoint_version") != 1:
            raise ValueError("Unsupported checkpoint version")

        if state.get("committed") or state["phase"] == "complete":
            raise ValueError("Campaign already completed")

        if state.get("uses_envelopes", True):
            raise ValueError("Envelope checkpoint restoration not supported")

        def decode_profile(data):
            data = dict(data)
            data["nodes"] = tuple(data["nodes"])
            data["offsets"] = tuple(data["offsets"])
            data["gains"] = tuple(
                GainParameters(**g) for g in data["gains"]
            )
            return SyncProfile(**data)

        profile = decode_profile(state["profile"])
        nodes = profile.nodes

        def unpack(group):
            if group is None:
                return None
            if set(group) != {str(n) for n in nodes}:
                raise ValueError("Checkpoint node mismatch")
            return tuple(GainParameters(*group[str(n)]) for n in nodes)

        engine = cls(
            profile,
            path.parent,
            tuple(unpack(g) for g in state["candidate_pool"]),
            state["iteration_budget"],
            _restoring=True,
        )

        engine.optimizer = BayesianOptimizer.from_checkpoint(
            state["optimizer"]
        )

        if engine.optimizer.dimensions != 3 * len(nodes):
            raise ValueError("Optimizer dimension mismatch")

        engine.plan = tuple(
            Experiment(
                e["number"],
                e["repetition"],
                decode_profile(e["profile"]),
            )
            for e in state["experiment_plan"]
        )

        engine.kinds = list(state["experiment_kinds"])
        engine.index = state["experiment_index"]

        if not 0 <= engine.index < len(engine.plan):
            raise ValueError("Invalid checkpoint index")

        if len(engine.kinds) != len(engine.plan):
            raise ValueError("Invalid experiment plan")

        if engine.kind != state["current_kind"]:
            raise ValueError("Checkpoint phase mismatch")

        for experiment in engine.plan:
            if replace(experiment.profile, gains=(), read_gains=False) != profile:
                raise ValueError("Checkpoint trajectory mismatch")

        engine.original = unpack(state["baseline"])
        engine.selection = unpack(state["selected"])
        engine.configured = unpack(state["verified_written"])
        engine.trials = list(state["trials"])
        engine.results = list(state["results"])
        engine.validation = state["validation"]
        engine.identification = state["identification"]
        engine.stop_reason = state["stop_reason"]
        engine.interruptions = list(state["interruptions"])
        engine.initialization_settings = state.get(
            "initialization_settings"
        )

        objectives = state["original_objectives"]
        engine.original_objectives = (
            tuple(TrackingObjective(**o) for o in objectives)
            if objectives is not None else None
        )

        engine._evaluated_groups = {
            tuple(e["coordinates"]): unpack(e["gains"])
            for e in state["evaluated_groups"]
        }

        adaptive = state["adaptive_search"]
        engine.adaptive = (
            AdaptiveGainSearch(**adaptive)
            if adaptive is not None else None
        )

        convergence = state["convergence"]
        engine.convergence = ConvergenceMonitor(
            ConvergenceSettings(**convergence["settings"])
        )
        engine.convergence.streak = convergence["streak"]

        if engine.kind != "baseline" and engine.original is None:
            raise ValueError("Missing original motor gains")

        if engine.kind == "commit":
            raise ValueError("Interrupted commit requires manual reconciliation")

        if state["phase"] in ("preparing", "running"):
            engine.interruptions.append({
                "experiment": engine.current.number,
                "kind": engine.kind,
                "outcome": "interrupted_session",
                "reason": "Restored unfinished checkpoint",
            })

        engine.phase = "idle"
        engine.abort_reason = None

        # Restoration is offline only. The controller must independently
        # qualify hardware recovery before starting another experiment.
        return engine

    @property
    def kind(self):
        return self.kinds[self.index]

    @property
    def progress(self):
        budget = (
            self.iterations
            if self.envelopes is not None or self.adaptive is not None
            else min(self.iterations, len(self.candidates))
        )
        return self.index, max(len(self.plan), budget + 3)

    def begin(self):
        self.readback.clear()
        self.verified.clear()
        profile = super().begin()
        self._save()
        return profile

    def observe_log(self, line):
        super().observe_log(line)
        kind, _, raw = line.strip().partition(",")
        if kind not in ("INIT_GAIN_BASELINE", "INIT_GAIN_VERIFIED"):
            return
        fields = dict(item.split("=", 1) for item in raw.split(","))
        node = int(fields["node"])
        if node not in self.nodes:
            return
        gains = GainParameters(*(int(fields[k]) for k in ("kpv", "ti", "kpp")))
        target = self.readback if kind == "INIT_GAIN_BASELINE" else self.verified
        if node in target and target[node] != gains:
            self.abort_reason = f"Conflicting gain readback on J{node}"
        target[node] = gains
        self.diagnostics.append(line)

    def _group(self, values):
        return tuple(values[n] for n in self.nodes)

    def ready_action(self):
        """Called only after the existing firmware reports all axes prepared."""
        if self.abort_reason:
            return "abort"
        if set(self.readback) != set(self.nodes):
            self.abort_reason = "Missing baseline readback; no motion started"
            return "abort"
        if self.kind == "baseline":
            observed = self._group(self.readback)
            if self.original is not None and observed != self.original:
                self.abort_reason = "Original baseline gains changed"
                return "abort"
            self.original = observed
            # Check the documented parity semantics against actual drive values.
            for group in self.candidates:
                if len(group) != len(self.nodes):
                    self.abort_reason = "Candidate axis count mismatch"
                    return "abort"
                for g, b in zip(group, self.original):
                    if ((g.velocity_kp ^ b.velocity_kp) & 1 or
                            (g.position_kp ^ b.position_kp) & 1):
                        self.abort_reason = "Candidate changes a gain parity bit"
                        return "abort"
            self.candidates = tuple(g for g in self.candidates if g != self.original)
            self._save()  # Original gains durable before the first motion/write.
            return "start"
        expected = self.current.profile.gains
        if set(self.verified) != set(self.nodes) or self._group(self.verified) != expected:
            self.abort_reason = "Missing/mismatched verified gains; no motion started"
            return "abort"
        self.configured = expected
        self._save()
        return "stop" if self.kind == "commit" else "start"

    def outcome(self):
        if self.abort_reason or self.kind == "commit":
            if not set(self.nodes).issubset(self.terminal):
                return None
            if any(s.state != 7 or not s.disable_verified
                   for s in self.terminal.values()):
                return "failed"
            return "failed" if self.abort_reason else "configured"
        return super().outcome()

    def _append(self, kind, gains):
        self.kinds.append(kind)
        self.plan += (Experiment(len(self.plan) + 1, 1,
                                 replace(self.profile, gains=gains, read_gains=False)),)
        self.index += 1
        self.phase = "idle"
        self._save()
        return True

    def _save(self):
        self.folder.mkdir(parents=True, exist_ok=True)
        def pack(group):
            return None if group is None else {str(n): list(g.as_tuple())
                                                for n, g in zip(self.nodes, group)}
        report = {
            "checkpoint_version": 1,
            "initialization_settings": self.initialization_settings,
            "uses_envelopes": self.envelopes is not None,
            "results": self.results,
            "profile": asdict(self.profile), "iteration_budget": self.iterations,
            "optimizer": self.optimizer.checkpoint(),
            "convergence": {
                "settings": asdict(self.convergence.settings),
                "streak": self.convergence.streak,
            },
            "experiment_index": self.index,
            "experiment_kinds": self.kinds,
            "experiment_plan": [asdict(e) for e in self.plan],
            "current_kind": self.kind,
            "current_gains": pack(self.current.profile.gains or None),
            "original_objectives": (
                [asdict(o) for o in self.original_objectives]
                if self.original_objectives is not None else None
            ),
            "evaluated_groups": [
                {"coordinates": list(point), "gains": pack(group)}
                for point, group in self._evaluated_groups.items()
            ],
            "interruptions": self.interruptions,
            "candidate_pool": [pack(g) for g in self.candidates],
            "baseline": pack(self.original), "trials": self.trials,
            "selected": pack(self.selection), "verified_written": pack(self.configured),
            "validation": self.validation, "phase": self.phase,
            "abort_reason": self.abort_reason,
            "identification": self.identification,
            "search_mode": "adaptive_local" if self.adaptive is not None else "explicit_pool",
            "adaptive_search": asdict(self.adaptive) if self.adaptive is not None else None,
            "stop_reason": self.stop_reason,
            "committed": self.kind == "commit" and self.phase == "complete",
        }
        target = self.folder / "autotuning.json"
        tmp = target.with_suffix(".tmp")
        with tmp.open("w", encoding="utf-8") as stream:
            json.dump(report, stream, indent=2, allow_nan=False)
            stream.flush()
            os.fsync(stream.fileno())
        tmp.replace(target)

    def finish(self, outcome):
        kind = self.kind
        index = self.index
        # Preserve campaign CSV, trajectory, diagnostics, and terminal record.
        # Super mutates index on complete; a dynamic plan owns its own indexing.
        super().finish(outcome)
        self.index = index
        if outcome == "configured" and kind == "commit":
            self.phase = "complete"
            self._save()
            return False
        if outcome != "complete":
            self.phase = "failed"
            self.abort_reason = self.abort_reason or outcome
            self.interruptions.append({
                "experiment": self.current.number,
                "kind": kind,
                "outcome": outcome,
                "reason": self.abort_reason,
            })
            self._save()
            return False
        if kind == "baseline" and self.original is None:
            raise ValueError("Missing baseline gains")
        rows = self.results[-len(self.nodes):]
        objectives = tuple(TrackingObjective.from_result(row, counts_to_degrees)
                           for row in rows)
        if kind == "baseline":
            self.original_objectives = objectives
            self.identification = identify_baseline(self.recorder.samples, self.nodes)
            group = self.original

            if not self.candidates and self.envelopes is not None:
                self.candidates = generate_group_candidates(
                    self.original,
                    self.envelopes,
                )
        else:
            group = self.current.profile.gains
        cost = sum(o.cost(b, abs(counts_to_degrees(n, 1)))
                   for n, o, b in zip(self.nodes, objectives,
                                      self.original_objectives)) / len(self.nodes)
        if not math.isfinite(cost):
            raise ValueError("Non-finite tracking cost")
        self.trials.append({"kind": kind, "experiment": self.current.number,
                            "gains": {str(n): list(g.as_tuple()) for n, g in zip(self.nodes, group)},
                            "cost": cost, "objectives": [asdict(o) for o in objectives]})
        if kind == "validation":
            self.validation = cost
            # No performance cutoff; retain the original group if the repeat
            # did not improve on the observed baseline objective.
            if cost >= self.trials[0]["cost"]:
                self.selection = self.original
            return self._append("commit", self.selection)
        point = coordinates(group)
        previous_best = self.optimizer.best
        self.optimizer.observe(point, cost)
        self._evaluated_groups[point] = group
        if self.adaptive is not None:
            if previous_best is not None:
                self.adaptive.observe(cost < previous_best.cost)
            center = self._evaluated_groups[self.optimizer.best.parameters]
            self.candidates = self.adaptive.candidates(center, self.original)
        tested = {o.parameters for o in self.optimizer.observations}
        remaining = {coordinates(g): g for g in self.candidates if coordinates(g) not in tested}
        trial_count = sum(t["kind"] == "candidate" for t in self.trials)
        if remaining and trial_count < self.iterations:
            next_point = self.optimizer.propose(list(remaining))
            if not self.convergence.update(len(self.optimizer.observations),
                    self.optimizer.best.cost, self.optimizer.last_expected_improvement):
                return self._append("candidate", remaining[tuple(next_point)])
            self.stop_reason = "expected_improvement_convergence"
        if self.stop_reason is None:
            self.stop_reason = ("iteration_budget" if trial_count >= self.iterations else
                                "candidate_pool_exhausted" if self.candidates else
                                "no_qualified_gain_model")
        self.selection = self._evaluated_groups[self.optimizer.best.parameters]
        return self._append("validation", self.selection)
