from dataclasses import dataclass
from .gain_parameters import GainParameters

@dataclass(frozen=True)
class GainSearchEnvelope:
    lower: GainParameters
    upper: GainParameters

    def __post_init__(self):
        if any(a > b for a, b in zip(
            self.lower.as_tuple(),
            self.upper.as_tuple()
        )):
            raise ValueError("Invalid gain search envelope")

    def contains(self, gains):
        return all(
            lo <= value <= hi
            for lo, value, hi in zip(
                self.lower.as_tuple(),
                gains.as_tuple(),
                self.upper.as_tuple()
            )
        )

    def validate_baseline(self, baseline):
        if not self.contains(baseline):
            raise ValueError("Baseline outside gain search envelope")
