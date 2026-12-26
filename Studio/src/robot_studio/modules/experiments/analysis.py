"""Metrics over observed data with explicit timing and coverage rules."""
from dataclasses import dataclass
from math import sqrt

from .telemetry import shutdown_sample, signed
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


def number(value):
    if isinstance(value, bool) or value in (None, ""):
        return None
    try:
        return int(value)
    except (ValueError, TypeError):
        return None


def _shutdown(events, samples, result):
    """Keep hold, checked SDO, and passive bus evidence on their own terms."""
    rows = []
    hold = next((entry.get("fields", {}) for entry in reversed(events)
                 if entry["type"] == "MODE7_FINAL_HOLD"), {})
    stream = next((entry for entry in reversed(events) if entry["type"] == "MODE7_STREAM"), {})
    if hold and (number(hold.get("frames")) or hold.get("frames") is None):
        age = number(hold.get("age_us"))
        disable = number(hold.get("disable_us"))
        offset = -(age + disable) if str(hold.get("disable_verified")) == "1" and (
            age is not None and age >= 0 and disable is not None and disable > 0) else None
        rows.append({"phase": "Pre-disable hold", "time_us": offset,
                     "position": number(hold.get("pos")), "velocity": number(hold.get("vel")),
                     "source": "MODE7_FINAL_HOLD", "estimated_time": offset is not None})
    post = []
    shutdown_sources = {"MODE7_FINAL_SAMPLE", "MODE7_PASSIVE_VEL", "MODE7_PASSIVE_STATUS",
                        "MODE7_PASSIVE_HEARTBEAT", "SYNTHETIC_SHUTDOWN"}
    for row in samples:
        offset = number(row.get("since_verified_disable_us"))
        if offset is None or row["source"] not in shutdown_sources:
            if row.get("phase") == "stopping" and row["source"] in ("MODE_STATE", "MODE_OBSERVE1"):
                rows.append({"phase": "Stopping snapshot (unaligned)", "time_us": None,
                             "position": number(row.get("actual_position")), "velocity": number(row.get("actual_velocity")),
                             "statusword": number(row.get("statusword")), "current": number(row.get("current_raw")),
                             "nmt": number(row.get("nmt")), "source": row["source"]})
            continue
        post.append({"phase": "Passive after fault" if row["source"].startswith("MODE7_PASSIVE")
                     else "Post-disable check", "time_us": offset,
                     "position": number(row.get("actual_position")), "velocity": number(row.get("actual_velocity")),
                     "statusword": number(row.get("statusword")), "current": number(row.get("current_raw")),
                     "nmt": number(row.get("nmt")), "source": row["source"], "index": number(row.get("firmware_sequence"))})
    # Keep any additional records retained only in the diagnostic stream.
    identities = {(row["source"], row["time_us"], row["index"]) for row in post}
    for entry in events:
        sample = shutdown_sample("", None, 7, entry)
        if sample is None:
            continue
        identity = sample.source, sample.since_verified_disable_us, sample.firmware_sequence
        if identity not in identities:
            identities.add(identity)
            post.append({"phase": "Passive after fault" if sample.source.startswith("MODE7_PASSIVE")
                         else "Post-disable check", "time_us": sample.since_verified_disable_us,
                         "position": sample.actual_position, "velocity": sample.actual_velocity,
                         "statusword": sample.statusword, "current": sample.current_raw, "nmt": sample.nmt,
                         "source": sample.source, "index": sample.firmware_sequence})
    post.sort(key=lambda row: row["time_us"])
    checks = [row for row in post if row["source"] == "MODE7_FINAL_SAMPLE" and row["velocity"] is not None]
    reason = result.get("reason")
    trigger = None
    if reason == "MODE7_STATIONARY_VELOCITY" and checks:
        last = checks[-1]
        indexes = [row["index"] for row in checks]
        # This firmware records the failing check before returning the velocity
        # fault. Require a matching stream report and contiguous check trace.
        if (reason in stream.get("labels", ()) and indexes == list(range(len(indexes))) and
                abs(last["velocity"]) > 1 and (
                    result.get("fault_position") is None or
                    (last["position"], last["velocity"]) ==
                    (result["fault_position"], result.get("fault_velocity")))):
            trigger = last
            trigger["phase"] = "Fault-triggering check"
    if trigger is None and reason == "MODE7_STATIONARY_VELOCITY" and result.get("fault_velocity") is not None:
        rows.append({"phase": "Fault snapshot", "time_us": None, "source": "MODE_STATE",
                     "position": result.get("fault_position"), "velocity": result["fault_velocity"]})
    passive = [row for row in post if row["phase"] == "Passive after fault"]
    passive_velocity = [row for row in passive if row["velocity"] is not None]
    passive_position = [row for row in passive if row["position"] is not None]
    positions = [row for row in post if row["position"] is not None]
    end = next((entry.get("fields", {}) for entry in reversed(events)
                if entry["type"] == "MODE7_PASSIVE_END"), {})
    summary = next((entry.get("fields", {}) for entry in reversed(events)
                    if entry["type"] in ("MODE7_SHUTDOWN_OBSERVATION", "MODE7_PASSIVE_SUMMARY")), {})
    def span(entries):
        return (entries[-1]["time_us"] - entries[0]["time_us"])/1e6 if len(entries) > 1 else None

    return {"rows": rows + post,
            "trigger_velocity": trigger["velocity"] if trigger else (
                result.get("fault_velocity") if reason == "MODE7_STATIONARY_VELOCITY" else None),
            "trigger_time_s": trigger["time_us"]/1e6 if trigger else None,
            "post_disable_displacement_counts": positions[-1]["position"] - positions[0]["position"]
            if len(positions) > 1 else None,
            "passive_displacement_counts": passive_position[-1]["position"] - passive_position[0]["position"]
            if len(passive_position) > 1 else None,
            "last_passive_velocity_raw": passive_velocity[-1]["velocity"] if passive_velocity else None,
            "post_disable_span_s": span(post), "passive_span_s": span(passive),
            "passive_window_us": number(end.get("window_us")), "passive_dropped": number(end.get("dropped")),
            "stationary_evidence": summary.get("result")}


def _run_can(events):
    """CAN counters of this run: the firmware reports them after Prepare and at the end."""
    names = ("tx_ok", "tx_att", "ack", "bit1", "bit0", "stuff", "form", "crc")
    before = after = marker = None
    for event in events:
        if event["type"] == "MODE_CAN_REPORT":
            marker = next(iter(event.get("labels", ())), None)
        elif event["type"] == "TIVA_CAN_STATUS" and marker:
            values = {name: number(event["fields"].get(name)) for name in names}
            if marker == "PREPARED":
                before, after = values, None
            elif before and after is None:
                after = values
            marker = None
    if not before or not after or None in (*before.values(), *after.values()):
        return None
    delta = {name: after[name] - before[name] for name in names}
    if min(delta.values()) < 0:
        return None     # the controller restarted in between
    return {"messages": delta["tx_att"], "ack_errors": delta["ack"],
            "not_delivered": delta["tx_att"] - delta["tx_ok"], "bit_errors": delta["bit1"] + delta["bit0"],
            "receive_errors": delta["stuff"] + delta["form"] + delta["crc"]}


def run_can(metrics):
    """One line on the CAN health of a run. Older firmware did not record it."""
    run = (metrics.get("can") or {}).get("run")
    if not run:
        return "Not recorded"
    text = f"{run['ack_errors']} in {run['messages']} messages"
    for key, name in (("not_delivered", "not delivered"), ("bit_errors", "bit errors"),
                      ("receive_errors", "receive errors")):
        if run[key]:
            text += f", {run[key]} {name}"
    return text


def _can_metrics(events):
    counters = [(e["host_monotonic_ns"], e["fields"]) for e in events if e["type"] == "TIVA_CAN_STATUS"]
    fields = ("ack", "tec", "rec", "peak_tec", "peak_rec", "tx_ok", "tx_att", "rx_hw")
    result = {key: next((value for _, counters_at_time in reversed(counters)
                        if (value := number(counters_at_time.get(key))) is not None), None)
              for key in fields}
    start = next((e["host_monotonic_ns"] for e in events if e["type"] in (
        "HISTORICAL_START_REQUEST", "DEMO_START") or (e["type"] == "OPERATOR_REQUEST" and
        e["fields"].get("action") == "mode_start")), None)
    end = next((e["host_monotonic_ns"] for e in events if e["type"] == "MODE_STATE" and
                e["fields"].get("state") in ("completed", "fault", "stopped") and
                start is not None and e["host_monotonic_ns"] > start), None)
    result["run"] = _run_can(events)
    result["ack_delta"] = None
    if start is not None and end is not None:
        prior = next(((t, number(v.get("ack"))) for t, v in reversed(counters) if t <= start), None)
        later = next(((t, number(v.get("ack"))) for t, v in counters if t >= end), None)
        if prior and later and start-prior[0] <= 1_000_000_000 and later[0]-end <= 1_000_000_000:
            readings = [number(v.get("ack")) for t, v in counters if prior[0] <= t <= later[0]]
            reset = any(e["type"] == "CONTROLLER_SESSION_START" and prior[0] < e["host_monotonic_ns"] <= later[0]
                        for e in events)
            if not reset and all(v is not None for v in readings) and readings == sorted(readings):
                result["ack_delta"] = readings[-1] - readings[0]
                result["ack_delta_span_s"] = (later[0]-prior[0])/1e9
    return result


def calculate(samples, events, result, configuration=None, *, sliced=False):
    position_pairs = []
    velocity_pairs = []
    observations = []
    confirmed_times = []
    synthetic_times = []
    last_snapshot_us = None
    lost = duplicates = reordered = 0
    last_sequence = None
    native_rows = native_invalid = auxiliary_rows = 0
    events = sorted(events, key=lambda event: event["host_monotonic_ns"])
    configuration = configuration or {}
    usable = []
    shutdown = []
    freshness = set()
    observed_bounds = []
    for row in samples:
        if row.get("since_verified_disable_us") not in (None, "") or row.get("phase") == "stopping":
            shutdown.append(row)
        if row["source"] in ("MODE_STATE", "MODE_OBSERVE1", "SYNTHETIC"):
            freshness.add({"snapshot_freshness_unknown": "Unknown", "fresh": "Firmware reported fresh",
                           "stale": "Firmware reported stale", "synthetic": "Synthetic"}.get(row.get("validity"), "Unknown"))
            observed_bounds.append(int(row["host_monotonic_ns"]))
            if row.get("validity") not in ("stale", "invalid"):
                usable.append(row)
        auxiliary_rows += row["source"] == "MODE_OBSERVE_AUX1"
        if row["source"] == "MODE_STATE":
            observations.append(row)
        if row["source"] not in ("MODE_OBSERVE1", "SYNTHETIC"):
            continue
        if row["source"] == "MODE_OBSERVE1":
            native_rows += 1
            if row.get("validity") != "fresh" or any(
                    number(row.get(f)) is None for f in ("position_time_us", "velocity_time_us",
                        "status_time_us", "voltage_time_us", "actual_position",
                        "actual_velocity", "statusword", "voltage_raw")):
                native_invalid += 1
        seq = number(row.get("firmware_sequence"))
        if seq is None:
            continue
        if last_sequence is not None and seq <= last_sequence:
            duplicates += seq == last_sequence
            reordered += seq < last_sequence
            continue
        if last_sequence is not None:
            lost += seq-last_sequence-1
        elif not sliced and configuration.get("provenance") != "historical activity":
            lost += seq
        last_sequence = seq
        if row["validity"] not in ("fresh", "synthetic"):
            continue
        clock = "velocity_time_us" if int(row["mode"]) == 3 else "position_time_us"
        stamp = number(row.get(clock))
        if stamp is None:
            continue
        if last_snapshot_us is not None and stamp <= last_snapshot_us:
            continue
        last_snapshot_us = stamp
        source_times = synthetic_times if row["source"] == "SYNTHETIC" else confirmed_times
        source_times.append(stamp / 1e6)
        for name, pairs in (("position", position_pairs), ("velocity", velocity_pairs)):
            reference = row.get(f"reference_{name}")
            measured = row.get(f"actual_{name}")
            if reference not in ("", None) and measured not in ("", None):
                if name == "velocity" and row["source"] == "MODE_OBSERVE1":
                    reference = int(reference) * 10     # requested in rpm, measured in 0.1 rpm
                acquired = number(row.get(f"{name}_time_us"))
                if acquired is not None and (not pairs or acquired/1e6 > pairs[-1].time_s):
                    pairs.append(Pair(acquired / 1e6, int(reference), int(measured), seq))
    reports = {}
    for event in events:
        if "fields" in event and event["type"] not in {
                "MODE7_FINAL_SAMPLE", "MODE7_PASSIVE_VEL", "MODE7_PASSIVE_STATUS",
                "MODE7_PASSIVE_HEARTBEAT"}:
            if event["type"] == "TIVA_CAN_STATUS":
                reports.setdefault("first_can_status", event["fields"])
            reports[event["type"]] = event["fields"]
    mode7 = reports.get("MODE7_STREAM", {})
    if configuration.get("provenance") == "historical activity" and result.get("state") == "unknown":
        diagnostic = next((entry for entry in reversed(events) if entry["type"] == "MODE7_STREAM"), {})
        reason = next((item for item in diagnostic.get("labels", ()) if item.startswith("MODE7_")), None)
        if reason:
            result = {**result, "state": "fault", "reason": reason, "reported_by": "MODE7_STREAM"}
    total = result.get("total")
    cycles = mode7.get("cycles")
    can = _can_metrics(events)
    ordered = sorted(usable, key=lambda row: int(row["host_monotonic_ns"]))
    applicable_mode = configuration.get("mode") or next((int(r["mode"]) for r in ordered), None)
    def observed(key, reverse=False):
        for row in reversed(ordered) if reverse else ordered:
            value = number(row.get(key))
            if value is not None:
                return value, row["source"]
        return None, None

    initial, initial_source = observed("actual_position")
    final, final_source = observed("actual_position", True)
    final_velocity, _ = observed("actual_velocity", True)
    init_raw = number((configuration.get("initialization") or {}).get("position"))
    if init_raw is not None:
        init_raw = signed(init_raw, 32)
    cycles_number = number(cycles)
    matched_stream = cycles_number is not None and cycles_number > 0 and (
        number(mode7.get("rpdo")) == number(mode7.get("sync")) == cycles_number and
        number(mode7.get("pending")) == 0)
    span = configuration.get("capture_duration_s")
    if span is None:
        stamps = observed_bounds + [int(r["host_monotonic_ns"]) for r in shutdown]
        stamps.extend(event["host_monotonic_ns"] for event in events)
        span = (max(stamps)-min(stamps))/1e9 if len(stamps) > 1 else None
    starts = [e["host_monotonic_ns"] for e in events if e["type"] == "HISTORICAL_START_REQUEST" or (
        e["type"] == "OPERATOR_REQUEST" and e["fields"].get("action") == "mode_start")]
    terminal_time = next((e["host_monotonic_ns"] for e in events if starts and e["type"] == "MODE_STATE"
                          and e["host_monotonic_ns"] > starts[0] and e["fields"].get("state")
                          in ("completed", "fault", "stopped")), None)
    terminal_latency = (terminal_time-starts[0])/1e9 if terminal_time is not None else None
    host_span = (int(observations[-1]["host_monotonic_ns"]) -
                 int(observations[0]["host_monotonic_ns"])) / 1e9 if len(observations) >= 2 else None
    terminal_hold = reports.get("MODE7_FINAL_HOLD", {})
    lifecycle = reports.get("MOTOR_LIFECYCLE", {})
    disable = terminal_hold.get("disable_verified")
    if disable is None and lifecycle.get("disable") == "verified":
        disable = "1"
    shutdown_result = _shutdown(events, shutdown, result)
    if disable is None and any(row["source"].startswith("MODE7_PASSIVE") for row in shutdown_result["rows"]):
        disable = "1"
    if disable is None and result.get("authoritative") and result.get("state") in {"completed", "stopped"}:
        disable = "1"
    step = {"availability": "insufficient data", "reason": "No independently timestamped qualified step boundary"}
    if applicable_mode == 7:
        step = {"availability": "not applicable", "reason": "Interpolated trajectory"}
    if synthetic_times and "SYNTHETIC_STEP" in reports:
        pairs = velocity_pairs if not position_pairs else position_pairs
        if pairs and pairs[-1].reference != 0 and synthetic_times[-1] > 1.0:
            step = step_response(pairs, 1.0, 6.0, 0, pairs[-1].reference, 0.35, 0.26,
                                 result.get("state") == "completed")
            step["reason"] = "Known synthetic step at 1 s"
    dynamic_quality = None
    if configuration.get("native_observation_target_hz") == 20 and not sliced:
        footer = reports.get("STUDIO_TEL_END", {})
        expected = number(footer.get("attempted"))
        dropped = number(footer.get("dropped"))
        complete = (expected is not None and expected > 0 and dropped == 0 and
                    native_rows == expected and last_sequence == expected-1 and
                    not (lost or duplicates or reordered or native_invalid))
        dynamic_quality = {"target_hz": 20, "completed_groups_reported": expected,
                           "firmware_dropped_groups": dropped,
                           "received_native_groups": native_rows,
                           "invalid_groups": native_invalid,
                           "footer_received": expected is not None,
                           "all_groups_received": complete,
                           "current_pwm_groups": auxiliary_rows,
                           "current_available": auxiliary_rows > 0,
                           "pwm_available": auxiliary_rows > 0}
    return {"firmware_result": result, "status_observations": len(observations),
            "dynamic_capture_quality": dynamic_quality,
            "host_observation_span_s": host_span,
            "initial_position_snapshot": initial, "initial_position_source": initial_source,
            "initialization_position": init_raw, "final_position_source": final_source,
            "capture_duration_s": span, "motion_duration_s": cycles_number * 0.002 if matched_stream else None,
            "start_request_to_terminal_s": terminal_latency, "feedback_freshness": ", ".join(sorted(freshness)) or "Unknown",
            "shutdown": shutdown_result, "can": can, "evidence_version": 3,
            "disable_verified": disable == "1" if disable is not None else None,
            "host_status_sampling": sampling([int(r["host_monotonic_ns"]) / 1e9 for r in observations]),
            "firmware_sampling": sampling(confirmed_times), "synthetic_sampling": sampling(synthetic_times),
            "observed_sequence_gaps": lost if last_sequence is not None else None,
            "duplicate_sequences": duplicates if last_sequence is not None else None,
            "out_of_order_sequences": reordered if last_sequence is not None else None,
            "firmware_export": reports.get("STUDIO_TEL_END"),
            "final_position_snapshot": final,
            "final_velocity_snapshot": final_velocity,
            "position_tracking": tracking(position_pairs, 0.5),
            "velocity_tracking": tracking(velocity_pairs, 0.5),
            "step_response": step,
            "trajectory_completion_percent": 100 * int(cycles) / total
            if total and str(cycles).isdecimal() else None,
            "sampled_ack_observation_delta": can["ack_delta"],
            "diagnostics": reports}
