"""Engineering display definitions shared by results, comparison and history."""
from . import storage

UNAVAILABLE = "Unavailable"


def display(value):
    if value is None or value == "":
        return UNAVAILABLE
    if isinstance(value, bool):
        return "Yes" if value else "No"
    if isinstance(value, float):
        return f"{value:.5g}"
    return str(value)


def dataset_quality(manifest, metrics):
    lost = sum((manifest.get("queue_drops") or {}).values())
    missing = metrics.get("observed_sequence_gaps", 0)
    exported = (metrics.get("firmware_export") or {}).get("dropped", 0)
    reported = max(missing, int(exported or 0))
    status = "Incomplete" if manifest.get("capture_state") == "incomplete" else "Captured"
    if lost or reported:
        return f"{status} · {lost} host drops, {reported} firmware gaps"
    return status


def load_report(path):
    manifest = storage.json_file(path / "manifest.json")
    config = storage.json_file(path / "configuration.json")
    report = path / "metrics.json"
    metrics = storage.json_file(report) if report.is_file() else {}
    return manifest, config, metrics


def report_rows(manifest, metrics):
    terminal = metrics.get("firmware_result") or manifest.get("firmware_result") or {}
    diagnostics = metrics.get("diagnostics") or {}
    rate = metrics.get("firmware_sampling") or {}
    host = metrics.get("host_status_sampling") or {}
    timing = diagnostics.get("MODE7_STREAM") or {}
    can = diagnostics.get("TIVA_CAN_STATUS") or {}
    hold = diagnostics.get("MODE7_FINAL_HOLD") or {}
    rows = [
        ("Experiment summary", "Run", manifest.get("name"), "", "Stored experiment name"),
        ("Experiment summary", "Provenance", manifest.get("provenance", "live recording"), "", "Source of the evidence"),
        ("Experiment summary", "Terminal result", terminal.get("state"), "", "Firmware result for a live run; source-reported or simulated for offline data"),
        ("Experiment summary", "Terminal reason", terminal.get("reason"), "", "Preserved independently of trajectory progress"),
        ("Experiment summary", "Scope", _scope(metrics.get("host_window_s")), "", "Diagnostics and terminal outcome retain whole-run context"),
        ("Position performance", "Initial position", metrics.get("initial_position_snapshot"), "counts", "First host status snapshot"),
        ("Position performance", "Final position", metrics.get("final_position_snapshot"), "counts", "Last host status snapshot"),
        ("Velocity performance", "Final velocity", metrics.get("final_velocity_snapshot"), "raw", "Last host status snapshot"),
        ("Velocity performance", "Step response", (metrics.get("step_response") or {}).get("availability"), "", "Requires an independently timestamped step"),
        ("Trajectory tracking", "Completed cycles", timing.get("cycles"), "cycles", "Cycles reported by the firmware or demo"),
        ("Trajectory tracking", "Completion", metrics.get("trajectory_completion_percent"), "%", "Completed cycles / planned cycles"),
        ("Timing performance", "Maximum release lateness", timing.get("release_max_us"), "µs", "Firmware dispatch relative to cycle release"),
        ("Timing performance", "Maximum cycle duration", (diagnostics.get("MODE7_RELEASE_DETAIL") or {}).get("cycle_max_us"), "µs", "Elapsed time of the longest reported cycle"),
        ("Timing performance", "Maximum SYNC interval error", timing.get("sync_interval_error_us"), "µs", "Largest deviation from the nominal SYNC period"),
        ("CAN communication quality", "ACK observation delta", metrics.get("sampled_ack_observation_delta"), "observations", "Difference between captured controller diagnostics"),
        ("CAN communication quality", "Transmit error counter", can.get("tec"), "", "Last reported TEC"),
        ("CAN communication quality", "Receive error counter", can.get("rec"), "", "Last reported REC"),
        ("Shutdown verification", "Disable verified", metrics.get("disable_verified"), "", "Reported disable verification, separate from terminal outcome"),
        ("Shutdown verification", "Pre-disable hold position", hold.get("pos"), "counts", "Last documented final-hold position"),
        ("Shutdown verification", "Pre-disable hold velocity", hold.get("vel"), "raw", "Last documented final-hold velocity"),
        ("Dataset quality", "Capture quality", dataset_quality(manifest, metrics), "", "Capture and explicitly recorded loss"),
        ("Dataset quality", "Firmware acquisition rate", rate.get("observed_hz"), "Hz", "Distinct acquisition timestamps"),
        ("Dataset quality", "Host status rate", host.get("observed_hz"), "Hz", "Receive timing of legacy status snapshots"),
        ("Dataset quality", "Sequence gaps", metrics.get("observed_sequence_gaps"), "samples", "Missing optional firmware sequence numbers"),
        ("Dataset quality", "Host observation span", metrics.get("host_observation_span_s"), "s", "First to last captured status snapshot"),
    ]
    for category, key, unit in (("Position performance", "position_tracking", "counts"),
                                ("Velocity performance", "velocity_tracking", "raw")):
        data = metrics.get(key) or {}
        for name, field in (("Mean absolute error", "mae"), ("RMS error", "rmse"), ("Peak error", "peak_absolute_error")):
            rows.append((category, name, data.get(field), unit,
                         "Paired reference and feedback; " + data.get("availability", "unavailable")))
    rows.append(("Dataset quality", "Synthetic sample rate", (metrics.get("synthetic_sampling") or {}).get("observed_hz"),
                 "Hz", "Generated sample series"))
    step = metrics.get("step_response") or {}
    for category, modes in (("Position performance", (1, 7)), ("Velocity performance", (3,))):
        applicable = manifest.get("mode") in modes
        for title, key, unit in (("10?90% rise time", "rise_s", "s"), ("Settling time", "settling_s", "s"),
                                 ("Overshoot", "overshoot_percent", "%")):
            rows.append((category, title, step.get(key) if applicable else None, unit,
                         step.get("reason", "Qualified step analysis unavailable") if applicable else "Not applicable"))
    return rows


def _scope(window):
    return f"{window[0]:g}–{window[1]:g} s on host capture time" if window else "Full run"


def shutdown_rows(events, samples):
    for event in events:
        if event["type"] != "MODE7_FINAL_HOLD":
            continue
        fields = event.get("fields", {})
        yield ("Before disable · final hold", "", fields.get("pos"), fields.get("vel"),
               fields.get("sw"), fields.get("current"), event["type"])
    for row in samples:
        delta = row.get("since_verified_disable_us")
        if delta not in (None, ""):
            statusword = row.get("statusword")
            status_display = f"0x{int(statusword):04X}" if statusword not in (None, "") else None
            yield ("After verified disable", float(delta)/1e6, row.get("actual_position"),
                   row.get("actual_velocity"), status_display, row.get("current_raw"), row["source"])
