"""Offline group profile planning; no serial or GUI dependencies."""
from dataclasses import dataclass
import math
from ...motor_config import MOTOR_CONFIG, ENCODER_COUNTS_PER_MOTOR_REV

# Group duration is independent of the fixed single-axis regression.
MODE7_MIN_ROUND_TRIP_MS = 4000
MODE7_MAX_ROUND_TRIP_MS = (2**31 - 1) // 4 * 4
MODE7_PERIODS_MS = (2, 4)
MODE7_DEFAULT_PERIOD_MS = 2
MODE7_DURATION_STEP_MS = 4
MODE7_HOLD_MS = 800
# Existing Mode 7 velocity supervision, expressed in motor-shaft RPM.
MODE7_DEFAULT_RPM = 600
# Automatic timing reserves 10% extra duration against the existing speed threshold.
MODE7_DURATION_MARGIN = 1.10

def counts_per_output_rev(node):
    config = MOTOR_CONFIG[node]
    return config.get("counts_per_output_rev",
                      ENCODER_COUNTS_PER_MOTOR_REV * config["gear_ratio"])


def degrees_to_counts(node, degrees):
    return round(degrees * counts_per_output_rev(node) / 360)


def counts_to_degrees(node, counts):
    return counts * 360 / counts_per_output_rev(node)


def minimum_duration_ms(nodes, offsets, duration_margin=1.0, period_ms=2, desired_rpm=MODE7_DEFAULT_RPM):
    # Cubic smoothstep has 1.5x average peak velocity; there are two legs.
    # Include the existing group speed supervision, not the fixed amplitude.
    duration = max((abs(offset) * 180000 / counts_per_output_rev(node)
                    * MOTOR_CONFIG[node]["gear_ratio"] / min(desired_rpm, MOTOR_CONFIG[node]["max_rpm"])
                    for node, offset in zip(nodes, offsets)), default=0)
    step = 2 * period_ms
    return max(MODE7_MIN_ROUND_TRIP_MS, math.ceil(duration * duration_margin / step) * step)


@dataclass(frozen=True)
class SyncProfile:
    """A common-duration out-and-back trajectory in relative encoder counts."""
    nodes: tuple[int, ...]
    offsets: tuple[int, ...]
    duration_ms: int
    period_ms: int = 2
    desired_rpm: int = MODE7_DEFAULT_RPM
    tracking_deg: float | None = None
    gains: tuple = ()

    def __post_init__(self):
        if self.gains:
            from ..dynamic_characterization.gain_parameters import GainParameters
            if len(self.gains) != len(self.nodes):
                raise ValueError("Provide gains for every selected motor")
            if any(not isinstance(g, GainParameters) for g in self.gains):
                raise ValueError("Invalid gain configuration")
        if not 2 <= len(self.nodes) <= len(MOTOR_CONFIG):
            raise ValueError("Select at least two configured motors")
        if len(set(self.nodes)) != len(self.nodes) or any(n not in MOTOR_CONFIG for n in self.nodes):
            raise ValueError("Motor IDs must be unique and configured")
        if len(self.offsets) != len(self.nodes) or any(type(v) is not int or not -(2**31-1) <= v < 2**31 for v in self.offsets):
            raise ValueError("Provide one signed encoder-count offset per motor")
        if type(self.period_ms) is not int or self.period_ms not in MODE7_PERIODS_MS:
            raise ValueError("Select a 2 ms or 4 ms synchronization period")
        if not 0 < self.desired_rpm <= min(MOTOR_CONFIG[n]["max_rpm"] for n in self.nodes):
            raise ValueError("Desired RPM must be within selected motor ratings")
        if self.tracking_deg is not None:
            if not math.isfinite(self.tracking_deg) or self.tracking_deg <= 0:
                raise ValueError("Enter a positive tracking tolerance")
            if any(not 1 <= degrees_to_counts(n, self.tracking_deg) <= 2147483647
                   for n in self.nodes):
                raise ValueError("Tracking tolerance exceeds encoder representation")
        step = 2 * self.period_ms
        if (type(self.duration_ms) is not int or not MODE7_MIN_ROUND_TRIP_MS <= self.duration_ms <= MODE7_MAX_ROUND_TRIP_MS
                or self.duration_ms % step):
            raise ValueError(f"Use a round-trip duration of at least 4000 ms in {step} ms increments")

    @classmethod
    def from_degrees(cls, nodes, degrees, duration_ms, period_ms=2, desired_rpm=MODE7_DEFAULT_RPM, tracking_deg=None):
        nodes, degrees = tuple(nodes), tuple(degrees)
        if len(nodes) != len(degrees) or any(n not in MOTOR_CONFIG for n in nodes):
            raise ValueError("Select configured motors and supply their output angles")
        if any(not math.isfinite(a)
               for n, a in zip(nodes, degrees)):
            raise ValueError("Angle must be finite")
        return cls(nodes, tuple(degrees_to_counts(n,a) for n,a in zip(nodes,degrees)), duration_ms, period_ms, desired_rpm, tracking_deg)

    @property
    def minimum_duration(self):
        return minimum_duration_ms(self.nodes, self.offsets, period_ms=self.period_ms, desired_rpm=self.desired_rpm)

    @property
    def automatic_duration(self):
        return minimum_duration_ms(self.nodes, self.offsets, MODE7_DURATION_MARGIN, self.period_ms, self.desired_rpm)

    def at(self, elapsed_ms):
        """Offline smoothstep profile; no motor commands or timing guarantee."""
        x = min(1.0, max(0.0, elapsed_ms / self.duration_ms))
        u = 2 * x if x <= 0.5 else 2 * (1 - x)
        scale = u * u * (3 - 2 * u)
        return tuple(round(offset * scale) for offset in self.offsets)


@dataclass(frozen=True)
class SyncStatus:
    state: int
    count: int
    prepared: int
    cycles: int
    total: int
    node: int
    target: int
    actual: int
    statusword: int
    feedback_valid: bool
    disable_verified: bool
    reason: str
    reference: int | None = None


def parse_sync_status(line, request_id):
    from ...communication.protocol import _response_parts, _uint, ProtocolError
    parts = _response_parts(line, request_id)
    if len(parts) not in (16, 17) or parts[3] != "SYNC_STATE":
        raise ProtocolError("Invalid synchronization response")
    def signed(value):
        try:
            n = int(value)
        except ValueError as exc:
            raise ProtocolError("Invalid synchronization position") from exc
        if not -(2**31) <= n < 2**31:
            raise ProtocolError("Invalid synchronization position")
        return n
    state, count, prepared, cycles, total, node = (
        _uint(v, limit) for v, limit in zip(parts[4:10], (7, 6, 6, 2**32-1, 2**32-1, 126))
    )
    if prepared > count or cycles > total:
        raise ProtocolError("Invalid group progress")
    return SyncStatus(state, count, prepared, cycles, total, node,
                      signed(parts[10]), signed(parts[11]), _uint(parts[12], 65535),
                      bool(_uint(parts[13], 1)), bool(_uint(parts[14], 1)), parts[15],
                      signed(parts[16]) if len(parts) == 17 else None)


class SyncTestingService:
    """Only the shared serial worker owns the connection."""
    def __init__(self, connection):
        self.connection = connection

    def request(self, name, *fields, timeout=5, retries=0):
        from ...communication.protocol import _command
        self.connection.request(
            lambda rid: ",".join((_command("SYNC_" + name, rid), *(str(f) for f in fields))),
            parse_sync_status, timeout,
            **({"retries": retries} if name == "STATUS" and retries else {}))

    def prepare_requests(self, profile, settings, confirmed):
        from dataclasses import replace
        def add(node, offset):
            axis = replace(settings, nominal_voltage=MOTOR_CONFIG[node]["voltage"])
            fields = (node, offset, axis.nominal_voltage, *axis.values(), int(confirmed), MOTOR_CONFIG[node]["max_rpm"],
                      2048 if profile.tracking_deg is None else
                      degrees_to_counts(node, profile.tracking_deg))
            if profile.gains:
                fields += profile.gains[
                    profile.nodes.index(node)
                ].as_tuple()
            return lambda: self.request("ADD", *fields)
        return [lambda: self.request("CLEAR", profile.duration_ms, profile.period_ms),
                *(add(node, offset) for node, offset in zip(profile.nodes, profile.offsets)),
                lambda: self.request("PREPARE")]
