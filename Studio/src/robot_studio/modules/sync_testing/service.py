"""Offline group profile planning; no serial or GUI dependencies."""
from dataclasses import dataclass
from ...motor_config import MOTOR_CONFIG

# Desktop mirror of the existing firmware motion_profile_valid() envelope.
MODE7_MAX_OFFSET = 16384
MODE7_MIN_ROUND_TRIP_MS = 4000
MODE7_MAX_ROUND_TRIP_MS = 8000
MODE7_DURATION_STEP_MS = 4
MODE7_HOLD_MS = 800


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


def parse_sync_status(line, request_id):
    from ...communication.protocol import _response_parts, _uint, ProtocolError
    parts = _response_parts(line, request_id)
    if len(parts) != 16 or parts[3] != "SYNC_STATE":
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
                      bool(_uint(parts[13], 1)), bool(_uint(parts[14], 1)), parts[15])


class SyncTestingService:
    """Only the shared serial worker owns the connection."""
    def __init__(self, connection):
        self.connection = connection

    def request(self, name, *fields, timeout=5):
        from ...communication.protocol import _command
        self.connection.request(
            lambda rid: ",".join((_command("SYNC_" + name, rid), *(str(f) for f in fields))),
            parse_sync_status, timeout)

    def prepare_requests(self, profile, settings, confirmed):
        from dataclasses import replace
        def add(node, offset):
            axis = replace(settings, nominal_voltage=MOTOR_CONFIG[node]["voltage"])
            fields = (node, offset, axis.nominal_voltage, *axis.values(), int(confirmed))
            return lambda: self.request("ADD", *fields)
        return [lambda: self.request("CLEAR", profile.duration_ms),
                *(add(node, offset) for node, offset in zip(profile.nodes, profile.offsets)),
                lambda: self.request("PREPARE")]
