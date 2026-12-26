"""Generate and deduplicate encoded controller candidates."""

import numpy as np
from scipy.stats.qmc import Sobol

from .gain_parameters import GainParameters


class CandidatePool:
    def __init__(self, baseline, seed=42):
        self.baseline = baseline
        self.sampler = Sobol(
            d=3, scramble=True, seed=seed
        )

    def encode(self, normalized):
        return GainParameters.from_normalized(
            normalized, self.baseline
        )

    def generate(self, admissible, samples=4096):
        """Return encoded candidates approved by the caller.

        The admissibility policy is independent of tracking
        performance and must establish suitable controller
        stability and operating conditions.
        """

        if not callable(admissible):
            raise TypeError("Admissibility policy required")

        if samples < 1:
            raise ValueError("Invalid sample count")

        points = self.sampler.random(samples)

        candidates = {}

        for point in points:
            gains = self.encode(point)

            if admissible(gains):
                candidates[gains.as_tuple()] = gains.normalized()

        if not candidates:
            raise RuntimeError("No admissible candidates")

        return np.asarray(list(candidates.values()))


def generate_group_candidates(baseline, envelopes, samples=4096, seed=42):
    baseline = tuple(baseline)
    envelopes = tuple(envelopes)

    if not baseline or len(baseline) != len(envelopes):
        raise ValueError("Gain envelope axis count mismatch")

    for gains, envelope in zip(baseline, envelopes):
        envelope.validate_baseline(gains)

    sampler = Sobol(
        d=3 * len(baseline),
        scramble=True,
        seed=seed,
    )

    groups = {}

    for point in sampler.random(samples):
        group = []

        for i, (original, envelope) in enumerate(
            zip(baseline, envelopes)
        ):
            low = envelope.lower.normalized()
            high = envelope.upper.normalized()

            x = low + point[3*i:3*i+3] * (high-low)
            gains = GainParameters.from_normalized(x, original)

            if not envelope.contains(gains):
                break

            group.append(gains)

        if len(group) == len(baseline):
            group = tuple(group)

            if group != baseline:
                groups[group] = None

    if not groups:
        raise ValueError("No distinct candidates in gain envelope")

    return tuple(groups)
