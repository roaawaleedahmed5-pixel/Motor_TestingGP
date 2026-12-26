"""Continuous trajectory tracking objective."""

from dataclasses import dataclass
import math


@dataclass(frozen=True)
class TrackingObjective:
    rms: float
    peak: float
    return_error: float

    def __post_init__(self):
        for value in (self.rms, self.peak, self.return_error):
            if not math.isfinite(value) or value < 0:
                raise ValueError("Invalid tracking measurement")

    @classmethod
    def from_result(cls, result, counts_to_degrees):
        if result.get("outcome") != "complete":
            raise ValueError("Incomplete experiment")
        if not result.get("disable_verified"):
            raise ValueError("Unverified terminal state")

        return cls(
            rms=float(result["rms_deg"]),
            peak=float(result["peak_deg"]),
            return_error=abs(counts_to_degrees(
                result["node"],
                result["return_error_counts"],
            )),
        )

    def cost(self, baseline, resolution_deg):
        if resolution_deg <= 0:
            raise ValueError("Invalid encoder resolution")

        return (
            0.70 * self.rms /
            max(baseline.rms, resolution_deg)
            + 0.20 * self.peak /
            max(baseline.peak, resolution_deg)
            + 0.10 * self.return_error /
            max(baseline.return_error, resolution_deg)
        )
