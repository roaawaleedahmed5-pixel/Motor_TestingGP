"""Offline group profile planning; no serial or GUI dependencies."""
from dataclasses import dataclass
from ...motor_config import MOTOR_CONFIG


@dataclass(frozen=True)
class SyncProfile:
    """A common-duration out-and-back trajectory in relative encoder counts."""
    nodes: tuple[int, ...]
    offsets: tuple[int, ...]
    duration_ms: int

    def __post_init__(self):
        if not 2 <= len(self.nodes) <= len(MOTOR_CONFIG):
            raise ValueError("Select at least two configured motors")
        if len(set(self.nodes)) != len(self.nodes) or any(n not in MOTOR_CONFIG for n in self.nodes):
            raise ValueError("Motor IDs must be unique and configured")
        if len(self.offsets) != len(self.nodes) or any(type(v) is not int or not -(2**31) <= v < 2**31 for v in self.offsets):
            raise ValueError("Provide one signed encoder-count offset per motor")
        if type(self.duration_ms) is not int or self.duration_ms <= 0:
            raise ValueError("Duration must be positive")

    def at(self, elapsed_ms):
        """Offline smoothstep profile; no motor commands or timing guarantee."""
        x = min(1.0, max(0.0, elapsed_ms / self.duration_ms))
        u = 2 * x if x <= 0.5 else 2 * (1 - x)
        scale = u * u * (3 - 2 * u)
        return tuple(round(offset * scale) for offset in self.offsets)
