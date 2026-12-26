"""AVATAR cascaded controller parameter representation."""

from dataclasses import dataclass
import numpy as np


@dataclass(frozen=True)
class GainParameters:
    velocity_kp: int
    velocity_ti_ms: int
    position_kp: int

    def __post_init__(self):
        for value, low, high in zip(
            self.as_tuple(),
            (0, 2, 60),
            (10000, 2000, 30000),
        ):
            if not low <= value <= high:
                raise ValueError("Gain outside manufacturer range")

    def as_tuple(self):
        return (
            self.velocity_kp,
            self.velocity_ti_ms,
            self.position_kp,
        )

    def registers(self):
        return {
            (0x60F9, 1): self.velocity_kp,
            (0x60F9, 2): self.velocity_ti_ms,
            (0x60FB, 1): self.position_kp,
        }

    def normalized(self):
        low = np.array([0, np.log(2), np.log(60)])
        high = np.array([
            np.log1p(10000),
            np.log(2000),
            np.log(30000),
        ])
        values = np.array([
            np.log1p(self.velocity_kp),
            np.log(self.velocity_ti_ms),
            np.log(self.position_kp),
        ])
        return (values - low) / (high - low)


    @classmethod
    def from_normalized(cls, values, baseline):
        x = np.asarray(values, dtype=float)

        if x.shape != (3,) or not np.all(np.isfinite(x)):
            raise ValueError("Invalid normalized gains")

        if np.any(x < 0) or np.any(x > 1):
            raise ValueError("Normalized gains outside domain")

        velocity = np.expm1(x[0] * np.log1p(10000))

        integration = np.exp(
            np.log(2) + x[1] * np.log(2000 / 2)
        )

        position = np.exp(
            np.log(60) + x[2] * np.log(30000 / 60)
        )

        return cls(
            preserve_parity(
                velocity, baseline.velocity_kp, 0, 10000
            ),
            int(np.clip(round(integration), 2, 2000)),
            preserve_parity(
                position, baseline.position_kp, 60, 30000
            ),
        )


def preserve_parity(value, reference, low, high):
    parity = reference % 2

    first = low + ((parity - low) % 2)
    last = high - ((high - parity) % 2)

    result = 2 * round((value - parity) / 2) + parity

    return int(np.clip(result, first, last))
