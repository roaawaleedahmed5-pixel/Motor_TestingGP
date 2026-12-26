"""Noise-aware optimization convergence assessment."""

from dataclasses import dataclass
import math


@dataclass(frozen=True)
class ConvergenceSettings:
    minimum_observations: int = 8
    consecutive_checks: int = 3
    relative_improvement: float = 0.01

    def __post_init__(self):
        if self.minimum_observations < 4:
            raise ValueError("Insufficient observations")
        if self.consecutive_checks < 1:
            raise ValueError("Invalid convergence window")
        if not 0 < self.relative_improvement < 1:
            raise ValueError("Invalid improvement fraction")


class ConvergenceMonitor:
    def __init__(self, settings=None):
        self.settings = settings or ConvergenceSettings()
        self.streak = 0

    def update(
        self,
        observations,
        best_cost,
        expected_improvement,
        measurement_noise=0.0,
    ):
        values = (
            best_cost,
            expected_improvement,
            measurement_noise,
        )

        if any(
            v is None or not math.isfinite(v) or v < 0
            for v in values
        ):
            self.streak = 0
            return False

        if observations < self.settings.minimum_observations:
            self.streak = 0
            return False

        threshold = max(
            self.settings.relative_improvement * best_cost,
            measurement_noise,
        )

        if expected_improvement <= threshold:
            self.streak += 1
        else:
            self.streak = 0

        return self.streak >= self.settings.consecutive_checks
