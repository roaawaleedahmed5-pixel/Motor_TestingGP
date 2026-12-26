"""Independent per-motor Bayesian optimization sessions."""

from dataclasses import dataclass

from .optimizer import BayesianOptimizer
from .candidates import CandidatePool
from .objective import TrackingObjective
from .convergence import ConvergenceMonitor


@dataclass(frozen=True)
class TuningSettings:
    max_iterations: int = 30
    candidate_samples: int = 4096
    seed: int = 42

    def __post_init__(self):
        if self.max_iterations < 1:
            raise ValueError("Invalid iteration budget")
        if self.candidate_samples < 1:
            raise ValueError("Invalid candidate count")


class MotorAutotuner:
    def __init__(
        self,
        node,
        baseline,
        resolution_deg,
        admissible,
        settings=None,
    ):
        self.node = node
        self.baseline = baseline
        self.resolution_deg = resolution_deg
        self.admissible = admissible
        self.settings = settings or TuningSettings()

        self.optimizer = BayesianOptimizer(
            seed=self.settings.seed
        )
        self.pool = CandidatePool(
            baseline, seed=self.settings.seed
        )

        self.baseline_objective = None
        self.pending = None
        self.records = []
        self.cancelled = False
        self.convergence = ConvergenceMonitor()
        self.converged = False
        self.validation = None
        self.validating = False
        self.stop_reason = None

    @property
    def iteration(self):
        return len(self.records)

    @property
    def complete(self):
        return (
            self.cancelled
            or self.validation is not None
        )

    @property
    def best(self):
        if not self.records:
            return self.baseline

        return min(
            self.records,
            key=lambda record: record["cost"],
        )["gains"]

    def propose(self):
        if self.complete:
            return None

        if self.pending is not None:
            raise RuntimeError("Experiment already pending")

        if (
            self.converged
            or self.iteration >= self.settings.max_iterations
        ):
            self.validating = True
            self.stop_reason = (
                "converged" if self.converged
                else "iteration_budget"
            )
            candidate = self.best
        elif not self.records:
            candidate = self.baseline
        else:
            candidates = self.pool.generate(
                self.admissible,
                self.settings.candidate_samples,
            )
            candidate = self.pool.encode(
                self.optimizer.propose(candidates)
            )

        if (
            not self.validating
            and self.optimizer.last_expected_improvement is not None
        ):
            self.converged = self.convergence.update(
                self.iteration,
                self.optimizer.best.cost,
                self.optimizer.last_expected_improvement,
            )

            if self.converged:
                self.validating = True
                self.stop_reason = "converged"
                candidate = self.best

        if not self.admissible(candidate):
            raise RuntimeError("Candidate not qualified")

        self.pending = candidate
        return candidate

    def observe(self, applied, objective):
        if self.pending is None:
            raise RuntimeError("No pending experiment")

        if applied != self.pending:
            raise RuntimeError("Applied gains mismatch")

        if not isinstance(objective, TrackingObjective):
            raise TypeError("Invalid tracking objective")

        if self.baseline_objective is None:
            self.baseline_objective = objective

        cost = objective.cost(
            self.baseline_objective,
            self.resolution_deg,
        )

        if self.validating:
            self.validation = {
                "gains": applied,
                "objective": objective,
                "cost": cost,
            }
            self.pending = None
            self.validating = False
            return cost

        self.optimizer.observe(
            applied.normalized(),
            cost,
        )

        self.records.append({
            "iteration": self.iteration + 1,
            "gains": applied,
            "objective": objective,
            "cost": cost,
        })

        self.pending = None
        return cost

    @property
    def selected(self):
        if self.validation is None or not self.records:
            return self.baseline

        baseline_cost = self.records[0]["cost"]

        if self.validation["cost"] < baseline_cost:
            return self.validation["gains"]

        return self.baseline

    def cancel(self):
        self.cancelled = True
        self.pending = None

    def report(self):
        from dataclasses import asdict

        return {
            "node": self.node,
            "iterations": self.iteration,
            "cancelled": self.cancelled,
            "converged": self.converged,
            "stop_reason": self.stop_reason,
            "selected_gains": asdict(self.selected),
            "validation": (
                {
                    "gains": asdict(self.validation["gains"]),
                    "objective": asdict(self.validation["objective"]),
                    "cost": self.validation["cost"],
                }
                if self.validation is not None else None
            ),
            "baseline_gains": asdict(self.baseline),
            "best_gains": asdict(self.best),
            "best_cost": (
                min(r["cost"] for r in self.records)
                if self.records else None
            ),
            "history": [
                {
                    "iteration": r["iteration"],
                    "gains": asdict(r["gains"]),
                    "objective": asdict(r["objective"]),
                    "cost": r["cost"],
                }
                for r in self.records
            ],
        }
