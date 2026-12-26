"""Local, measurement-driven candidate proposals, not a stability certificate."""
from dataclasses import dataclass

from .gain_parameters import GainParameters, preserve_parity


@dataclass
class AdaptiveGainSearch:
    # Search algorithm step sizes, not motion supervision thresholds.
    fraction: float = 0.05
    expansion: float = 1.25
    contraction: float = 0.5
    maximum_fraction: float = 0.20
    minimum_fraction: float = 0.005

    def observe(self, improved):
        factor = self.expansion if improved else self.contraction
        self.fraction = min(self.maximum_fraction,
                            max(self.minimum_fraction, self.fraction * factor))

    def candidates(self, center, original):
        """Vary one encoded gain at a time around the best measured group.

        Try both directions at two step sizes. Preserve the original mode bits.
        Previously tested tuples are removed by the executor.
        """
        center, original = tuple(center), tuple(original)
        if not center or len(center) != len(original):
            raise ValueError("Gain axis count mismatch")
        lower = GainParameters(0, 2, 60).as_tuple()
        upper = GainParameters(10000, 2000, 30000).as_tuple()
        result = {}
        for axis, (gain, baseline) in enumerate(zip(center, original)):
            raw = gain.as_tuple()
            for index, value in enumerate(raw):
                quantum = 1 if index == 1 else 2
                for scale in (0.5, 1.0):
                    step = max(quantum, quantum * round(
                        max(value, quantum) * self.fraction * scale / quantum))
                    for sign in (-1, 1):
                        proposal = value + sign * step
                        values = list(raw)
                        if index == 1:
                            values[index] = min(upper[index], max(lower[index], proposal))
                        else:
                            values[index] = preserve_parity(
                                proposal, baseline.as_tuple()[index],
                                lower[index], upper[index])
                        group = list(center)
                        group[axis] = GainParameters(*values)
                        group = tuple(group)
                        if group != center:
                            result[group] = None
        return tuple(result)
