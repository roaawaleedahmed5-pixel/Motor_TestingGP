"""Firmware-derived dynamic characterization metrics."""

import math
import csv
import json
from pathlib import Path

from ..sync_testing.service import counts_to_degrees


def parse_diagnostic(line):
    kind, _, payload = line.strip().partition(",")
    if kind not in (
        "SYNC_TRACK_STATS",
        "SYNC_AXIS_TIMING",
        "SYNC_TIMING",
        "SYNC_CAN_AT_FAULT",
        "SYNC_TPDO_DIAG",
        "SYNC_TPDO_FRAME",
        "SYNC_CAN_CYCLE_DELTA",
        "SYNC_AXIS_FAULT",
        "SYNC_AXIS_TERMINAL",
        "SYNC_GUARD_DIAG",
        "SYNC_HOLD_DIAG",
        "SYNC_DISABLE",
        "SYNC_ENTRY",
        "SYNC_CONFIG",
        "SYNC_WATCHDOG_DISABLE",
        "TIVA_CAN_STATUS",
    ):
        return None

    fields = {}
    for item in payload.split(","):
        key, sep, value = item.partition("=")
        if sep:
            fields[key] = value

    return kind, fields


def tracking_metrics(fields):
    node = int(fields["node"])
    samples = int(fields["samples"])
    if samples <= 0:
        return None

    peak = int(fields["peak_counts"])
    mean = int(fields["sum_counts"]) / samples
    rms = math.sqrt(float(fields["mean_squared_counts"]))

    return {
        "node": node,
        "samples": samples,
        "peak_counts": peak,
        "mean_counts": mean,
        "rms_counts": rms,
        "peak_deg": counts_to_degrees(node, peak),
        "mean_deg": counts_to_degrees(node, mean),
        "rms_deg": counts_to_degrees(node, rms),
    }


def export_results(folder, results):
    folder = Path(folder)
    folder.mkdir(parents=True, exist_ok=True)

    (folder / "results.json").write_text(
        json.dumps(results, indent=2),
        encoding="utf-8",
    )

    if results:
        columns = sorted({
            key for row in results for key in row
        })
        with (folder / "summary.csv").open(
            "w", newline="", encoding="utf-8"
        ) as file:
            writer = csv.DictWriter(file, fieldnames=columns)
            writer.writeheader()
            writer.writerows(results)
