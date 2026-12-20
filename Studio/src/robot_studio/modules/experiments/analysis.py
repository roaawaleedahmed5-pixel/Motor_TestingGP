"""Metrics over observed data with explicit timing and coverage rules."""
from dataclasses import dataclass
from math import sqrt
from statistics import mean, median, pstdev


@dataclass(frozen=True)
class Pair:
    time_s: float
    reference: float
    measured: float
    sequence: int


def tracking(pairs, max_gap_s):
    if max_gap_s <= 0:
        raise ValueError("Maximum gap must be positive")
    if not pairs:
        return {"availability": "insufficient data"}
    errors = [p.reference - p.measured for p in pairs]
    covered_s = iae = ise = 0.0
    for left, right, e0, e1 in zip(pairs, pairs[1:], errors, errors[1:]):
        dt = right.time_s - left.time_s
        if right.sequence != left.sequence + 1 or not 0 < dt <= max_gap_s:
            continue
        covered_s += dt
        iae += dt * (abs(e0) + abs(e1)) / 2
        ise += dt * (e0**2 + e1**2) / 2
    return {"availability": "available", "samples": len(pairs),
            "mae": mean(map(abs, errors)), "rmse": sqrt(mean(e**2 for e in errors)),
            "peak_absolute_error": max(map(abs, errors)), "last_observed_error": errors[-1],
            "integrated_coverage_s": covered_s,
            "iae": iae if covered_s else None, "ise": ise if covered_s else None}


def step_response(pairs, onset_s, end_s, initial, target, hold_s, max_gap_s, completed):
    """Use observed threshold crossings and the final 20% of the step."""
    if hold_s <= 0 or max_gap_s <= 0 or end_s <= onset_s:
        raise ValueError("Invalid step analysis window")
    delta = target - initial
    if not delta:
        return {"availability": "not applicable"}
    pairs = [p for p in pairs if onset_s <= p.time_s <= end_s]
    if (not completed or len(pairs) < 2 or pairs[0].time_s - onset_s > max_gap_s
            or end_s - pairs[-1].time_s > max_gap_s or any(
                b.sequence != a.sequence + 1 or not 0 < b.time_s - a.time_s <= max_gap_s
                for a, b in zip(pairs, pairs[1:]))):
        return {"availability": "insufficient data"}
    fractions = [(p.measured - initial) / delta for p in pairs]
    low = next((p.time_s for p, f in zip(pairs, fractions) if f >= 0.1), None)
    high = next((p.time_s for p, f in zip(pairs, fractions) if f >= 0.9), None)
    last_bad = max((i for i, f in enumerate(fractions) if abs(f - 1) > 0.02), default=-1)
    settled = pairs[last_bad + 1].time_s if last_bad + 1 < len(pairs) else None
    steady = [p.measured for p in pairs if p.time_s >= end_s - 0.2 * (end_s - onset_s)]
    return {"availability": "available",
            "rise_s": high - low if low is not None and high is not None and high > low else None,
            "overshoot_percent": max(0, max(fractions) - 1) * 100,
            "settling_s": settled - onset_s if settled is not None and pairs[-1].time_s - settled >= hold_s else None,
            "steady_state_mean": mean(steady) if len(steady) >= 2 else None,
            "steady_state_stddev": pstdev(steady) if len(steady) >= 2 else None,
            "steady_state_error": target - mean(steady) if len(steady) >= 2 else None}


def sampling(times_s):
    intervals = [b - a for a, b in zip(times_s, times_s[1:]) if b > a]
    return {"interval_count": len(intervals),
            "median_interval_s": median(intervals) if intervals else None,
            "interval_stddev_s": pstdev(intervals) if intervals else None,
            "maximum_interval_s": max(intervals, default=None),
            "observed_hz": len(intervals) / sum(intervals) if intervals else None}


def calculate(samples, events, result):
    position_pairs = []
    velocity_pairs = []
    observations = []
    confirmed_times = []
    synthetic_times = []
    last_snapshot_us = None
    lost = duplicates = reordered = 0
    last_sequence = None
    for row in samples:
        if row["source"] == "MODE_STATE":
            observations.append(row)
        if row["source"] not in ("MODE_OBSERVE1", "SYNTHETIC"):
            continue
        seq = int(row["firmware_sequence"])
        if last_sequence is not None and seq <= last_sequence:
            duplicates += seq == last_sequence
            reordered += seq < last_sequence
            continue
        lost += seq - (last_sequence if last_sequence is not None else -1) - 1
        last_sequence = seq
        if row["validity"] not in ("fresh", "synthetic"):
            continue
        clock = "velocity_time_us" if int(row["mode"]) == 3 else "position_time_us"
        stamp = int(row[clock])
        if last_snapshot_us is not None and stamp <= last_snapshot_us:
            continue
        last_snapshot_us = stamp
        source_times = synthetic_times if row["source"] == "SYNTHETIC" else confirmed_times
        source_times.append(stamp / 1e6)
        for name, pairs in (("position", position_pairs), ("velocity", velocity_pairs)):
            reference = row.get(f"reference_{name}")
            measured = row.get(f"actual_{name}")
            if reference not in ("", None) and measured not in ("", None):
                pairs.append(Pair(stamp / 1e6, int(reference), int(measured), seq))
    reports = {}
    for event in events:
        if "fields" in event and event["type"] not in {
                "MODE7_FINAL_SAMPLE", "MODE7_PASSIVE_VEL", "MODE7_PASSIVE_STATUS",
                "MODE7_PASSIVE_HEARTBEAT"}:
            if event["type"] == "TIVA_CAN_STATUS":
                reports.setdefault("first_can_status", event["fields"])
            reports[event["type"]] = event["fields"]
    mode7 = reports.get("MODE7_STREAM", {})
    total = result.get("total")
    cycles = mode7.get("cycles")
    can_before = reports.get("first_can_status", {})
    can_after = reports.get("TIVA_CAN_STATUS", {})
    ack_before, ack_after = can_before.get("ack"), can_after.get("ack")
    ack_delta = None
    if can_before is not can_after and ack_before and ack_after and ack_after.isdecimal() and ack_before.isdecimal():
        ack_delta = int(ack_after) - int(ack_before)
        if ack_delta < 0:
            ack_delta = None
    host_span = (int(observations[-1]["host_monotonic_ns"]) -
                 int(observations[0]["host_monotonic_ns"])) / 1e9 if len(observations) >= 2 else None
    terminal_hold = reports.get("MODE7_FINAL_HOLD", {})
    lifecycle = reports.get("MOTOR_LIFECYCLE", {})
    disable = terminal_hold.get("disable_verified")
    if disable is None and lifecycle.get("disable") == "verified":
        disable = "1"
    if disable is None and result.get("authoritative") and result.get("state") in {"completed", "stopped"}:
        disable = "1"
    step = {"availability": "insufficient data", "reason": "No independently timestamped qualified step boundary"}
    if synthetic_times and "SYNTHETIC_STEP" in reports:
        pairs = velocity_pairs if not position_pairs else position_pairs
        if pairs and pairs[-1].reference != 0 and synthetic_times[-1] > 1.0:
            step = step_response(pairs, 1.0, 6.0, 0, pairs[-1].reference, 0.35, 0.26,
                                 result.get("state") == "completed")
            step["reason"] = "Known synthetic step at 1 s"
    return {"firmware_result": result, "status_observations": len(observations),
            "host_observation_span_s": host_span,
            "initial_position_snapshot": observations[0]["actual_position"] if observations else None,
            "disable_verified": disable == "1" if disable is not None else None,
            "host_status_sampling": sampling([int(r["host_monotonic_ns"]) / 1e9 for r in observations]),
            "firmware_sampling": sampling(confirmed_times), "synthetic_sampling": sampling(synthetic_times),
            "observed_sequence_gaps": lost,
            "duplicate_sequences": duplicates, "out_of_order_sequences": reordered,
            "firmware_export": reports.get("STUDIO_TEL_END"),
            "final_position_snapshot": observations[-1]["actual_position"] if observations else None,
            "final_velocity_snapshot": observations[-1]["actual_velocity"] if observations else None,
            "position_tracking": tracking(position_pairs, 0.5),
            "velocity_tracking": tracking(velocity_pairs, 0.5),
            "step_response": step,
            "trajectory_completion_percent": 100 * int(cycles) / total
            if total and str(cycles).isdecimal() else None,
            "sampled_ack_observation_delta": ack_delta,
            "diagnostics": reports}
