"""Canonical observations with explicit provenance and independent timebases."""
from dataclasses import asdict, dataclass, replace
import re


STATES = ("inactive", "initialized", "prepared", "running", "stopping",
          "completed", "fault", "stopped")
DIAGNOSTICS = {
    "TIVA_CAN_STATUS", "MODE_CAN_REPORT", "MOTION_PREFLIGHT", "MOTION_PREFLIGHT_RELEASE", "MODE7_STREAM",
    "MODE7_RELEASE_DETAIL", "MODE7_TRANSPORT_DETAIL", "MODE7_FINAL_HOLD",
    "MODE7_FINAL_SAMPLE", "MODE7_PASSIVE_VEL", "MODE7_PASSIVE_STATUS",
    "MODE7_PASSIVE_HEARTBEAT", "MODE7_PASSIVE_END", "MODE7_PASSIVE_SUMMARY", "MODE7_SHUTDOWN_OBSERVATION",
    "MODE7_HOLD_CADENCE", "MOTOR_LIFECYCLE", "INIT_ENTRY", "MODE_FAULT_DISABLE", "STUDIO_TEL_END",
}


def signed(raw, bits):
    return raw if raw < 1 << (bits - 1) else raw - (1 << bits)


@dataclass(frozen=True)
class Sample:
    run_id: str
    node: int | None
    mode: int
    source: str
    phase: str
    host_monotonic_ns: int
    host_wall_ns: int
    capture_sequence: int = -1
    firmware_sequence: int | None = None
    firmware_time_us: int | None = None
    position_time_us: int | None = None
    velocity_time_us: int | None = None
    status_time_us: int | None = None
    voltage_time_us: int | None = None
    reference_time_us: int | None = None
    firmware_dropped_total: int | None = None
    since_verified_disable_us: int | None = None
    step: int | None = None
    actual_position: int | None = None
    actual_velocity: int | None = None
    reference_position: int | None = None
    reference_velocity: int | None = None
    target_position: int | None = None
    controlword: int | None = None
    statusword: int | None = None
    current_raw: int | None = None
    voltage_raw: int | None = None
    nmt: int | None = None
    validity: str = "unknown"
    pwm_raw: int | None = None
    current_time_us: int | None = None
    pwm_time_us: int | None = None

    def identified(self, sequence):
        return replace(self, capture_sequence=sequence)

    def row(self):
        return asdict(self)


def status_sample(run_id, node, mode, result, monotonic_ns, wall_ns):
    if result.mode != mode:
        return None
    return Sample(run_id, node, mode, "MODE_STATE", STATES[result.state],
                  monotonic_ns, wall_ns, step=result.step, actual_position=signed(result.position, 32),
                  actual_velocity=signed(result.velocity, 16), statusword=result.statusword,
                  validity="snapshot_freshness_unknown")


def diagnostic(line, monotonic_ns, wall_ns):
    prefix, *parts = line.split(",")
    if prefix not in DIAGNOSTICS:
        return None
    fields = {}
    labels = []
    for part in parts:
        name, separator, value = part.partition("=")
        if separator:
            fields[name] = value
        else:
            labels.append(part)
    return {"type": prefix, "host_monotonic_ns": monotonic_ns, "host_wall_ns": wall_ns,
            "labels": labels, "fields": fields}


def shutdown_sample(run_id, node, mode, event):
    source = event["type"]
    if mode != 7 or source not in {"MODE7_FINAL_SAMPLE", "MODE7_PASSIVE_VEL",
                                   "MODE7_PASSIVE_STATUS", "MODE7_PASSIVE_HEARTBEAT"}:
        return None
    fields = event["fields"]

    def get(name, base=10):
        return int(fields[name], base) if name in fields else None

    try:
        delta = get("t_us" if source == "MODE7_FINAL_SAMPLE" else "t_observed_us")
        if delta is None or delta < 0:
            return None
        return Sample(run_id, node, mode, source, "after_verified_disable",
                      event["host_monotonic_ns"], event["host_wall_ns"],
                      firmware_sequence=get("i"), since_verified_disable_us=delta,
                      actual_position=get("pos"), actual_velocity=get("vel"),
                      statusword=get("sw", 16),
                      current_raw=get("current") if fields.get("current_valid") == "1" else None,
                      nmt=get("nmt"), validity="reported_observation")
    except ValueError:
        return None


AUXILIARY_PREFIX = "STUDIO_AUX,1,"
AUXILIARY_WIDTHS = (8, 8, 2, 2, 16, 8, 8, 4, 4)


def auxiliary_sample(run_id, node, mode, token, line, monotonic_ns, wall_ns):
    """Current and PWM read with the STUDIO_TEL group of the same sequence."""
    payload = line[len(AUXILIARY_PREFIX):]
    if not line.startswith(AUXILIARY_PREFIX) or not re.fullmatch(
            "[0-9a-f]{%d}" % sum(AUXILIARY_WIDTHS), payload):
        raise ValueError("Malformed current/PWM telemetry")
    values = []
    offset = 0
    for width in AUXILIARY_WIDTHS:
        values.append(int(payload[offset:offset + width], 16))
        offset += width
    wire_token, seq, wire_node, wire_mode, stamp, current_age, pwm_age, current, pwm = values
    if (wire_token, wire_node, wire_mode) != (token, node, mode):
        raise ValueError("Current/PWM telemetry does not match this experiment")
    # The first firmware with this line marked both ages unknown although the
    # values were read. Keep the values; an unknown read time stays empty.
    current_time, pwm_time = (None if age == 0xFFFFFFFF else stamp - age for age in (current_age, pwm_age))
    if any(time is not None and time < 0 for time in (current_time, pwm_time)):
        raise ValueError("Invalid current/PWM timestamp")
    return Sample(run_id, node, mode, "MODE_OBSERVE_AUX1", "auxiliary", monotonic_ns, wall_ns,
                  firmware_sequence=seq, firmware_time_us=stamp, current_raw=signed(current, 16),
                  pwm_raw=signed(pwm, 16), current_time_us=current_time,
                  pwm_time_us=pwm_time, validity="fresh")


OBSERVATION_PREFIX = "STUDIO_TEL,1,"
OBSERVATION_WIDTHS = (8, 8, 2, 2, 2, 4, 16, 8, 8, 8, 8, 8, 8, 4, 4, 4, 8, 4)


def firmware_sample(run_id, node, mode, token, line, monotonic_ns, wall_ns):
    if not line.startswith(OBSERVATION_PREFIX):
        raise ValueError("Unsupported telemetry framing")
    payload = line[len(OBSERVATION_PREFIX):]
    if not re.fullmatch("[0-9a-f]{%d}" % sum(OBSERVATION_WIDTHS), payload):
        raise ValueError("Malformed telemetry payload")
    values = []
    offset = 0
    for width in OBSERVATION_WIDTHS:
        values.append(int(payload[offset:offset + width], 16))
        offset += width
    (wire_token, seq, wire_node, wire_mode, state, step, stamp, pos_age,
     vel_age, status_age, voltage_age, ref_age, pos, vel, sw, voltage, ref, drops) = values
    if (wire_token, wire_node, wire_mode) != (token, node, mode):
        raise ValueError("Telemetry does not match this experiment")
    max_step = {0: 0, 1: 10, 3: 32, 7: 4800}.get(mode)   # Mode 3: fixed 16 or custom up to 32
    if (max_step is None or state not in range(1, 8) or step > max_step or
            (mode == 0 and state not in (1, 6))):
        raise ValueError("Invalid telemetry state or step")

    def time_at(age):
        if age == 0xFFFFFFFF:
            return None
        if age > stamp:
            raise ValueError("Invalid acquisition timestamp")
        return stamp - age

    pos_time, vel_time, sw_time, voltage_time, ref_time = map(
        time_at, (pos_age, vel_age, status_age, voltage_age, ref_age))
    if mode == 3 and (vel_time is None or ref_time is not None and ref_time > vel_time):
        ref_time = None
    if mode in (1, 7) and (pos_time is None or ref_time is not None and ref_time > pos_time):
        ref_time = None
    primary_age = pos_age if mode != 3 else vel_age
    return Sample(run_id, node, mode, "MODE_OBSERVE1", STATES[state], monotonic_ns, wall_ns,
                  firmware_sequence=seq, firmware_time_us=stamp, position_time_us=pos_time,
                  velocity_time_us=vel_time, status_time_us=sw_time, voltage_time_us=voltage_time,
                  reference_time_us=ref_time, step=step,
                  actual_position=signed(pos, 32) if pos_time is not None else None,
                  actual_velocity=signed(vel, 16) if vel_time is not None else None,
                  reference_position=signed(ref, 32) if mode == 7 and ref_time is not None else None,
                  reference_velocity=signed(ref, 32) if mode == 3 and ref_time is not None else None,
                  target_position=signed(ref, 32) if mode == 1 and ref_time is not None else None,
                  statusword=sw if sw_time is not None else None,
                  voltage_raw=voltage if voltage_time is not None else None,
                  firmware_dropped_total=drops,
                  validity="fresh" if primary_age <= 250_000 else "stale")
