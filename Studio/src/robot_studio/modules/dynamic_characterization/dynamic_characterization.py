"""Reusable Mode 7 dynamic characterization campaign."""

from dataclasses import dataclass
from itertools import product

from ..sync_testing.service import (
    SyncProfile,
    degrees_to_counts,
    minimum_duration_ms,
    MODE7_DURATION_MARGIN,
)


@dataclass(frozen=True)
class Experiment:
    number: int
    repetition: int
    profile: SyncProfile


@dataclass(frozen=True)
class Campaign:
    nodes: tuple[int, ...]
    angles: tuple[float, ...]
    tracking_deg: float
    speeds: tuple[int, ...] = (100, 300, 600)
    periods: tuple[int, ...] = (2, 4)
    repetitions: int = 1

    def experiments(self):
        if self.repetitions < 1:
            raise ValueError("At least one repetition required")

        offsets = tuple(
            degrees_to_counts(node, angle)
            for node, angle in zip(self.nodes, self.angles)
        )

        experiments = []

        for rpm, period, repetition in product(
            self.speeds,
            self.periods,
            range(1, self.repetitions + 1),
        ):
            duration = minimum_duration_ms(
                self.nodes,
                offsets,
                MODE7_DURATION_MARGIN,
                period,
                rpm,
            )

            profile = SyncProfile.from_degrees(
                self.nodes,
                self.angles,
                duration,
                period,
                rpm,
                self.tracking_deg,
            )

            experiments.append(
                Experiment(len(experiments) + 1, repetition, profile)
            )

        return tuple(experiments)
