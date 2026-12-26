"""Engineering display definitions shared by results, comparison and history."""
from ...communication.protocol import gear_ratio
from . import storage
from .analysis import _shutdown, number, run_can

UNAVAILABLE = "Unavailable"
NOT_APPLICABLE = "Not applicable"
UNKNOWN = "Unknown"
CATEGORIES = ("Experiment summary", "Position performance", "Velocity performance", "Trajectory tracking",
              "Timing performance", "CAN communication quality", "Shutdown verification", "Dataset quality")


def display(value):
    if value is None or value == "":
        return UNAVAILABLE
    if isinstance(value, bool):
        return "Yes" if value else "No"
    if isinstance(value, float):
        return f"{value:.5g}"
    return str(value)


def dataset_quality(manifest, metrics):
    historical = manifest.get("provenance") == "historical activity"
    missing = sequence_gaps(manifest, metrics)
    exported = number((metrics.get("firmware_export") or {}).get("dropped"))
    counts = [count for count in (missing, exported) if count is not None]
    reported = max(counts, default=None)
    status = "Incomplete" if manifest.get("capture_state") == "incomplete" else "Captured"
    if reported is None or historical:
        return f"{status} · source loss unknown" + (f" · {reported} observed gaps" if reported is not None else "")
    lost = sum((manifest.get("queue_drops") or {}).values())
    return f"{status} · {lost} host drops, {reported} sequence gaps"


def output_speeds(row, measured, requested):
    """Measured (0.1 motor rpm) and requested (motor rpm) speed as output rpm.

    Demonstration data is already in output rpm. A node with an unknown gear
    ratio is shown at the motor side.
    """
    measured, requested = (None if value in (None, "") else float(value) for value in (measured, requested))
    if row.get("source") in ("SYNTHETIC", "SYNTHETIC_SHUTDOWN"):
        return measured, requested
    gear = gear_ratio(row.get("node")) or 1
    return (measured / 10 / gear if measured is not None else None,
            requested / gear if requested is not None else None)


def sequence_gaps(manifest, metrics):
    if metrics.get("evidence_version") in (2, 3):
        return metrics.get("observed_sequence_gaps")
    # Older reports encoded absent sequence evidence as zero.
    if metrics.get("observed_sequence_gaps") or any(
        (metrics.get(key) or {}).get("interval_count") for key in ("firmware_sampling", "synthetic_sampling")
    ):
        return metrics.get("observed_sequence_gaps")
    return None


def load_report(path):
    manifest = storage.json_file(path / "manifest.json")
    config = storage.json_file(path / "configuration.json")
    report = path / "metrics.json"
    metrics = storage.json_file(report) if report.is_file() else {}
    if metrics.get("evidence_version") != 3:     # 3: requested speed in the unit of the measured one
        metrics = storage.analyze(path, manifest.get("firmware_result") or {})
    if (manifest.get("firmware_result") or {}).get("state") == "unknown" and (
            metrics.get("firmware_result") or {}).get("reported_by") == "MODE7_STREAM":
        manifest = {**manifest, "firmware_result": metrics["firmware_result"]}
    return manifest, config, metrics


def report_rows(manifest, metrics):
    terminal = metrics.get("firmware_result") or manifest.get("firmware_result") or {}
    diagnostics = metrics.get("diagnostics") or {}
    rate = metrics.get("firmware_sampling") or {}
    timing = diagnostics.get("MODE7_STREAM") or {}
    release = diagnostics.get("MODE7_RELEASE_DETAIL") or {}
    can = metrics.get("can") or {}
    run = can.get("run") or {}
    hold = diagnostics.get("MODE7_FINAL_HOLD") or {}
    shutdown = metrics.get("shutdown") or {}
    export = metrics.get("firmware_export") or {}
    mode = manifest.get("mode")
    historical = manifest.get("provenance") == "historical activity"

    def speed(value):
        source = "SYNTHETIC" if manifest.get("provenance") == "synthetic" else None
        return output_speeds({"source": source, "node": manifest.get("node")}, value, None)[0]

    def only7(value):
        return value if mode in (None, 7) else NOT_APPLICABLE

    rows = [
        ("Experiment summary", "Run", manifest.get("name"), "", "Stored experiment name"),
        ("Experiment summary", "Provenance", manifest.get("provenance", "live recording"), "", "Source of the evidence"),
        ("Experiment summary", "Terminal result", terminal.get("state"), "", "Firmware outcome or outcome reported by the dataset"),
        ("Experiment summary", "Terminal reason", terminal.get("reason"), "", "Preserved independently of trajectory progress"),
        ("Experiment summary", "Scope", _scope(metrics.get("host_window_s")), "", "Diagnostics and outcome describe the whole run"),
        ("Experiment summary", "Capture duration", metrics.get("capture_duration_s"), "s", "Span of retained capture timestamps"),
        ("Experiment summary", "Motion duration (cycle time)", only7(metrics.get("motion_duration_s")), "s", "Matched Mode 7 cycles at the nominal 2 ms period"),
        ("Experiment summary", "Start request to terminal snapshot", metrics.get("start_request_to_terminal_s"), "s", "Host-side span, including startup and reporting"),
        ("Position performance", "Initial observed position", metrics.get("initial_position_snapshot"), "counts",
         "First retained valid position · " + display(metrics.get("initial_position_source"))),
        ("Position performance", "Initialization position", metrics.get("initialization_position"), "counts",
         "Separate motor initialization readback"),
        ("Position performance", "Final observed position", metrics.get("final_position_snapshot"), "counts",
         "Last retained valid position · " + display(metrics.get("final_position_source"))),
        ("Velocity performance", "Final observed velocity", speed(metrics.get("final_velocity_snapshot")), "output rpm", "Last retained valid velocity"),
        ("Trajectory tracking", "Completed cycles", only7(timing.get("cycles")), "cycles", "Reported completed interpolation cycles"),
        ("Trajectory tracking", "Completion", only7(metrics.get("trajectory_completion_percent")), "%", "Completed cycles / planned cycles"),
        ("Timing performance", "Maximum release lateness", only7(timing.get("release_max_us")), "microseconds", "Relative to cycle release"),
        ("Timing performance", "Maximum cycle duration", only7(release.get("cycle_max_us")), "microseconds", "Longest reported cycle"),
        ("Timing performance", "Maximum SYNC interval error", only7(timing.get("sync_interval_error_us")), "microseconds", "Largest deviation from nominal SYNC interval"),
        ("CAN communication quality", "ACK errors in this run", run.get("ack_errors"), "errors", "Prepare to end of run. Each one was resent automatically"),
        ("CAN communication quality", "Messages sent in this run", run.get("messages"), "messages", "Prepare to end of run"),
        ("CAN communication quality", "Messages not delivered in this run", run.get("not_delivered"), "messages", "Prepare to end of run"),
        ("CAN communication quality", "Transmit bit errors in this run", run.get("bit_errors"), "errors", "Prepare to end of run"),
        ("CAN communication quality", "Receive errors in this run", run.get("receive_errors"), "errors", "Stuff, form and CRC errors, Prepare to end of run"),
        ("CAN communication quality", "Cumulative ACK observations", can.get("ack"), "observations", "Last reported controller counter"),
        ("CAN communication quality", "Run ACK observation delta", can.get("ack_delta"), "observations", "Requires counter snapshots near both run boundaries"),
        ("CAN communication quality", "ACK comparison span", can.get("ack_delta_span_s"), "s", "Time between the two controller snapshots"),
        ("CAN communication quality", "Transmit error counter", can.get("tec"), "", "Last reported TEC"),
        ("CAN communication quality", "Receive error counter", can.get("rec"), "", "Last reported REC"),
        ("CAN communication quality", "Peak transmit error counter", can.get("peak_tec"), "", "Reported controller peak TEC"),
        ("CAN communication quality", "Peak receive error counter", can.get("peak_rec"), "", "Reported controller peak REC"),
        ("CAN communication quality", "Cumulative TX attempts", can.get("tx_att"), "frames", "Last reported controller attempt counter"),
        ("CAN communication quality", "Cumulative confirmed TX", can.get("tx_ok"), "frames", "Last reported controller confirmation counter"),
        ("CAN communication quality", "RX queue high-water mark", can.get("rx_hw"), "frames", "Reported controller receive high-water mark"),
        ("CAN communication quality", "Stream RPDO transmitted", only7(timing.get("rpdo")), "frames", "Mode 7 stream report"),
        ("CAN communication quality", "Stream SYNC transmitted", only7(timing.get("sync")), "frames", "Mode 7 stream report"),
        ("CAN communication quality", "Stream pending TX", only7(timing.get("pending")), "frames", "Mode 7 stream report"),
        ("Shutdown verification", "Disable verified", metrics.get("disable_verified"), "", "Independent of terminal outcome"),
        ("Shutdown verification", "Pre-disable hold position", only7(hold.get("pos")), "counts", "Last documented final-hold position"),
        ("Shutdown verification", "Pre-disable hold velocity", only7(hold.get("vel")), "raw", "Last documented final-hold velocity"),
        ("Shutdown verification", "Fault-triggering velocity", only7(shutdown.get("trigger_velocity")), "raw", "Fault check or terminal fault snapshot"),
        ("Shutdown verification", "Fault time after disable", only7(shutdown.get("trigger_time_s")), "s", "Relative time of identified fault check"),
        ("Shutdown verification", "Post-disable displacement", only7(shutdown.get("post_disable_displacement_counts")), "counts", "Last minus first post-disable position"),
        ("Shutdown verification", "Passive displacement", only7(shutdown.get("passive_displacement_counts")), "counts", "Last minus first passive position"),
        ("Shutdown verification", "Last passive velocity", only7(shutdown.get("last_passive_velocity_raw")), "raw", "Latest passive frame carrying velocity"),
        ("Shutdown verification", "Post-disable observation span", only7(shutdown.get("post_disable_span_s")), "s", "First to last timestamped post-disable sample"),
        ("Shutdown verification", "Passive observation span", only7(shutdown.get("passive_span_s")), "s", "First to last passive observation"),
        ("Shutdown verification", "Passive capture window", only7(shutdown.get("passive_window_us")), "microseconds", "Firmware-reported passive window"),
        ("Shutdown verification", "Stationary evidence", only7(shutdown.get("stationary_evidence")), "", "Subsequent firmware observation"),
        ("Dataset quality", "Capture quality", dataset_quality(manifest, metrics), "", "Capture and retained loss evidence"),
        ("Dataset quality", "Firmware acquisition rate", NOT_APPLICABLE if manifest.get("provenance") == "synthetic" else rate.get("observed_hz"), "Hz", "Distinct firmware acquisition timestamps"),
        ("Dataset quality", "Host status rate", (metrics.get("host_status_sampling") or {}).get("observed_hz"), "Hz", "Receive timing of status snapshots"),
        ("Dataset quality", "Observed sequence gaps", sequence_gaps(manifest, metrics) if sequence_gaps(manifest, metrics) is not None else UNKNOWN, "samples", "Gaps between retained sequence numbers"),
        ("Dataset quality", "Source sample loss", UNKNOWN if historical else sequence_gaps(manifest, metrics), "samples", "Historical exports may omit samples outside the retained sequence"),
        ("Dataset quality", "Firmware observation drops", number(export.get("dropped")), "frames", "Controller-confirmed total for this observation token"),
        ("Dataset quality", "Observation slot deferrals", number(export.get("slot_wait")), "opportunities", "A skipped formatting opportunity is not a lost observation"),
        ("Dataset quality", "Superseded observations", number(export.get("superseded")), "frames", "Newer observations replaced pending snapshots"),
        ("Dataset quality", "Optional UART rejections", number(export.get("uart_rejected")), "frames", "Optional output declined by transport"),
        ("Dataset quality", "Feedback freshness", metrics.get("feedback_freshness") or UNKNOWN, "", "Freshness of retained observations"),
        ("Dataset quality", "Host status observation span", metrics.get("host_observation_span_s"), "s", "First to last retained status snapshot"),
        ("Dataset quality", "Synthetic sample rate", (metrics.get("synthetic_sampling") or {}).get("observed_hz")
         if manifest.get("provenance") == "synthetic" else NOT_APPLICABLE, "Hz", "Generated sample series"),
    ]
    for category, key, unit in (("Position performance", "position_tracking", "counts"),
                                ("Velocity performance", "velocity_tracking", "output rpm")):
        data = metrics.get(key) or {}
        synthetic = manifest.get("provenance") == "synthetic"
        applicable = synthetic or (mode in (None, 7) if key == "position_tracking" else mode in (None, 3))
        for name, field in (("Mean absolute error", "mae"), ("RMS error", "rmse"), ("Peak error", "peak_absolute_error")):
            value = data.get(field) if key == "position_tracking" else speed(data.get(field))
            rows.append((category, name, value if applicable else NOT_APPLICABLE,
                         unit, "Paired reference and feedback"))
    step = metrics.get("step_response") or {}
    for category, applicable_mode in (("Position performance", 1), ("Velocity performance", 3)):
        applicable = mode in (None, applicable_mode) and step.get("availability") != "not applicable"
        for title, key, unit, definition in (
                ("10–90% rise time", "rise_s", "s", "Time between the 10% and 90% crossings"),
                ("Settling time", "settling_s", "s", "Time to remain within the settling band"),
                ("Overshoot", "overshoot_percent", "%", "Peak response beyond the final reference")):
            rows.append((category, title, step.get(key) if applicable else NOT_APPLICABLE, unit, definition))
    return sorted(rows, key=lambda row: CATEGORIES.index(row[0]))


def _scope(window):
    return f"{window[0]:g}–{window[1]:g} s on capture time" if window else "Full run"


def shutdown_rows(events, samples, result=None, *, observations=None):
    if observations is None:
        observations = _shutdown(list(events), list(samples), result or {})["rows"]
    for row in observations:
        time = row["time_us"]
        source = row["source"] + (" · estimated offset" if row.get("estimated_time") else "")
        statusword = row.get("statusword")
        yield (row["phase"], time / 1e6 if time is not None else None, row.get("position"),
               row.get("velocity"), f"0x{statusword:04X}" if statusword is not None else None,
               row.get("current"), row.get("nmt"), source)
