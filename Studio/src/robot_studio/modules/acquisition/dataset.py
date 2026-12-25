"""Read-only loading and checking of recorded acquisition folders. No GUI, no serial."""
import csv
from dataclasses import dataclass
import json
from pathlib import Path

# name -> (label, divisor, converted unit). Divisors are documented, not physically verified.
SIGNALS = {
    "position": ("Position", None, "counts"),
    "velocity": ("Velocity", 10.0, "rpm"),
    "current": ("Current", 2000.0, "A"),
    "voltage": ("System voltage", 327.0, "V"),
    "pwm": ("PWM", None, "raw"),
}


@dataclass(frozen=True)
class Dataset:
    folder: Path
    quality: dict
    rows: tuple

    @property
    def problems(self):
        """Reasons this run should not be treated as complete. Empty means complete."""
        q, out = self.quality, []
        if q.get("terminal_reason") != "COMPLETE":
            out.append(f"Terminal result: {q.get('terminal_reason') or 'not recorded'}")
        if q.get("hybrid_complete_data") is not True:
            out.append("Core signal groups are incomplete or not reported")
        for key, label in (("transport_missing_expected_frames", "Frames lost in transfer"),
                           ("mcu_capture_dropped_minimum", "Frames dropped on the MCU")):
            if q.get(key) != 0:
                out.append(f"{label}: {'unknown' if q.get(key) is None else q[key]}")
        if q.get("aligned_sequence_errors"):
            out.append("Aligned group sequence errors were reported")
        timer = q.get("timer_test")
        if timer and timer.get("restoration") != "VERIFIED":
            out.append("PDO timer restoration is not verified")
        if not self.rows:
            out.append("No aligned sample table in this folder")
        return out

    def valid_count(self, name):
        return sum(row.get(name + "_valid") == "1" for row in self.rows)

    def segments(self, name, converted=False):
        """(elapsed_s, value) runs. Invalid samples break the line; nothing is filled."""
        divisor = SIGNALS[name][1] if converted else None
        origin = int(self.quality["started_us"]) if self.rows else 0
        runs, current = [], []
        for row in self.rows:
            value, stamp = row.get(name + "_raw"), row.get(name + "_time_us")
            if row.get(name + "_valid") != "1" or value in (None, "") or stamp in (None, ""):
                if current:
                    runs.append(current)
                current = []
                continue
            number = float(value)
            current.append(((int(stamp) - origin) / 1e6,
                            number / divisor if divisor else number))
        if current:
            runs.append(current)
        return runs

    def summary(self):
        q = self.quality
        slots = q.get("hybrid_requested_slots")
        delta = (q.get("controller_diagnostics") or {}).get("delta") or {}

        def text(value, suffix=""):
            return "not recorded" if value is None else f"{value}{suffix}"

        lines = [
            ("Requested rate", text(q.get("rate_hz"), " Hz")),
            ("Duration", text(None if q.get("duration_ms") is None else q["duration_ms"] / 1000, " s")),
            ("Complete groups", f"{text(q.get('hybrid_complete_slots'))} / {text(slots)}"),
            ("Alignment", "PDO anchored" if q.get("aligned") else "nominal time slots"),
            ("Max receive skew", text(None if q.get("hybrid_max_slot_skew_us") is None
                                      else q["hybrid_max_slot_skew_us"] / 1000, " ms")),
            ("ACK observations during run", text(delta.get("ack"))),
        ]
        lines += [(f"{label} valid samples", str(self.valid_count(name)))
                  for name, (label, *_) in SIGNALS.items()]
        return lines


def load(folder):
    folder = Path(folder)
    path = folder / "acquisition_quality.json"
    if not path.is_file():
        raise ValueError("Not an acquisition folder: acquisition_quality.json is missing")
    quality = json.loads(path.read_text(encoding="utf-8"))
    if not isinstance(quality, dict):
        raise ValueError("Invalid acquisition quality report")
    rows = ()
    table = folder / "hybrid_samples.csv"
    if table.is_file() and quality.get("started_us") is not None:
        with table.open(newline="", encoding="utf-8") as stream:
            rows = tuple(csv.DictReader(stream))
    return Dataset(folder, quality, rows)


def find(root):
    """Acquisition folders at root or one level below, newest name last."""
    root = Path(root)
    candidates = [root, *sorted(p for p in root.iterdir() if p.is_dir())]
    return [p for p in candidates if (p / "acquisition_quality.json").is_file()]
