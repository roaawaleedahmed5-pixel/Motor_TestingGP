"""Laptop-side synchronized trajectory recording."""

import csv
from pathlib import Path

from ..sync_testing.service import counts_to_degrees


class TrajectoryRecorder:
    def __init__(self):
        self.reset()

    def reset(self):
        self.samples = []
        self.last_sequence = 0
        self.missing = 0
        self.invalid = 0
        self.origin_us = None
        self.last_timestamp = {}

    def observe(self, line):
        if not line.startswith("SYNC_TRACE,"):
            return False

        try:
            sequence, node, stamp, target, actual = map(
                int, line.strip().split(",")[1:]
            )
            error_deg = counts_to_degrees(node, target - actual)
        except (ValueError, KeyError):
            self.invalid += 1
            return False

        if sequence <= self.last_sequence:
            self.invalid += 1
            return False

        self.missing += sequence - self.last_sequence - 1
        self.last_sequence = sequence

        if stamp <= self.last_timestamp.get(node, -1):
            self.invalid += 1
            return False

        self.last_timestamp[node] = stamp

        if self.origin_us is None:
            self.origin_us = stamp

        self.samples.append({
            "sequence": sequence,
            "node": node,
            "timestamp_us": stamp,
            "time_s": (stamp - self.origin_us) / 1e6,
            "target_counts": target,
            "actual_counts": actual,
            "error_counts": target - actual,
            "error_deg": error_deg,
        })

        return True

    def quality(self):
        return {
            "received": len(self.samples),
            "missing": self.missing,
            "invalid": self.invalid,
        }

    def export(self, path):
        path = Path(path)
        path.parent.mkdir(parents=True, exist_ok=True)

        fields = [
            "sequence", "node", "timestamp_us", "time_s",
            "target_counts", "actual_counts",
            "error_counts", "error_deg",
        ]

        with path.open("w", newline="", encoding="utf-8") as file:
            writer = csv.DictWriter(file, fieldnames=fields)
            writer.writeheader()
            writer.writerows(self.samples)
