"""Bounded offline reference generation in native drive units."""
from dataclasses import dataclass
import csv
from pathlib import Path

MAX_DURATION_MS = 300_000
MAX_STEPS = 256
MAX_CSV_BYTES = 65_536


def bounded_int(value, low, high, name):
    if type(value) is not int or not low <= value <= high:
        raise ValueError(f"{name} must be an integer in [{low}, {high}]")
    return value


def position(value):
    return bounded_int(value, -(2**31), 2**31 - 1, "Position (counts)")


@dataclass(frozen=True)
class Reference:
    time_ms: int
    value: float


def preview(config):
    """Return the native-unit reference and summary. Never authorizes motion.

    Mode 1 requests are targets held for a planning dwell. Modes 3 and 7
    quantize inputs to native units, while preview may show fractional values.
    """
    if not isinstance(config, dict):
        raise ValueError("Use a JSON object")
    mode = bounded_int(config.get("mode"), 1, 7, "Mode")
    units = {1: "counts", 3: "velocity_raw", 7: "counts"}
    if mode not in units or config.get("unit") != units[mode]:
        raise ValueError("Unsupported mode or native unit")
    rows = config.get("steps")
    if not isinstance(rows, list) or not 1 <= len(rows) <= MAX_STEPS:
        raise ValueError(f"Supply between 1 and {MAX_STEPS} step or waypoint objects")
    if any(not isinstance(row, dict) for row in rows):
        raise ValueError("Every step or waypoint must be an object")
    rounds = bounded_int(config.get("repeats", 1), 1, 20, "Repeats")
    if mode == 7 and len(rows) * rounds > 750:
        raise ValueError("Interpolation preview exceeds the point budget")
    origin = config.get("initial", 0)
    reference = position(origin) if mode != 3 else bounded_int(origin, -32768, 32767, "Initial velocity")
    points = [Reference(0, reference)]
    elapsed = 0
    peak_rate = 0.0
    peak_acceleration = 0.0
    travel = 0
    has_discontinuities = False
    for _ in range(rounds):
        for row in rows:
            dt = bounded_int(row.get("duration_ms"), 1, MAX_DURATION_MS, "Duration (ms)")
            end_time = bounded_int(elapsed + dt, 1, MAX_DURATION_MS, "Profile duration (ms)")
            target = row.get("target")
            if mode == 1:
                target = position(target)
                basis = row.get("reference", "absolute")
                if basis not in ("absolute", "previous_target", "experiment_start"):
                    raise ValueError("Unsupported position reference")
                if basis == "previous_target":
                    target = position(reference + target)
                elif basis == "experiment_start":
                    target = position(origin + target)
                points.extend((Reference(elapsed, target), Reference(end_time, target)))
                has_discontinuities |= target != reference
            elif mode == 3:
                target = bounded_int(target, -32768, 32767, "Velocity (raw)")
                ramp = bounded_int(row.get("ramp_ms", 0), 0, dt, "Ramp (ms)")
                points.extend((Reference(elapsed + ramp, target), Reference(end_time, target)))
                if ramp:
                    peak_rate = max(peak_rate, abs(target - reference) * 1000 / ramp)
                else:
                    has_discontinuities |= target != reference
            else:
                target = position(target)
                if dt < 2 or dt % 2:
                    raise ValueError("Mode 7 intervals must be positive multiples of 2 ms")
                delta = target - reference
                peak_rate = max(peak_rate, 1500 * abs(delta) / dt)
                peak_acceleration = max(peak_acceleration, 6_000_000 * abs(delta) / dt**2)
                count = min(32, dt // 2)
                for index in range(1, count + 1):
                    offset = 2 * ((dt // 2) * index // count)
                    x = offset / dt
                    points.append(Reference(elapsed + offset, reference + delta * x*x*(3 - 2*x)))
            travel += abs(target - reference)
            reference = target
            elapsed = end_time
    if mode != 3:
        position_limit = bounded_int(config.get("preview_max_travel", 2**32 - 1),
                                     0, 2**32 - 1, "Preview maximum travel")
        if travel > position_limit:
            raise ValueError("Cumulative position travel exceeds the preview limit")
    return points, {
        "duration_ms": elapsed,
        "position_travel_counts": travel if mode != 3 else None,
        "displacement_counts": reference - origin if mode != 3 else None,
        "peak_reference_rate_per_s": peak_rate if mode != 1 and not has_discontinuities else None,
        "peak_segment_acceleration_counts_s2": peak_acceleration if mode == 7 else None,
        "qualification": "offline preview",
    }


def waypoint_csv(path):
    """Import exact integer time/position pairs for offline smoothstep preview."""
    with Path(path).open("rb") as stream:
        data = stream.read(MAX_CSV_BYTES + 1)
    if len(data) > MAX_CSV_BYTES:
        raise ValueError("Waypoint CSV exceeds 64 KiB")
    reader = csv.reader(data.decode("utf-8-sig").splitlines(), strict=True)
    if next(reader, None) != ["time_ms", "position_counts"]:
        raise ValueError("CSV headers must be time_ms,position_counts")
    rows = []
    for row in reader:
        if len(row) != 2 or len(rows) > MAX_STEPS:
            raise ValueError("Invalid or excessive waypoint rows")
        rows.append([int(value) for value in row])
    if not rows or rows[0][0] != 0:
        raise ValueError("The first waypoint must be at 0 ms")
    config = {"mode": 7, "unit": "counts", "initial": rows[0][1], "steps": [
        {"duration_ms": end[0] - start[0], "target": end[1]}
        for start, end in zip(rows, rows[1:])
    ]}
    preview(config)
    return config


def regression_profile(mode):
    if mode == 1:
        return "position offset or relative delta (counts)", [
            Reference(index, target) for index, target in enumerate(
                (131072, 0, -131072, 0, 131072, 0, -131072, 0, 131072, -131072), 1)
        ]
    if mode == 3:
        return "motor speed request (rpm)", [
            Reference(index, target) for index, target in enumerate(
                (30, 0, -30, 0, 30, 0, -30, 0, 30, 0, -30, 0, 30, 50, 30, 0), 1)
        ]
    if mode == 7:
        points = [Reference(2 * cycle, mode7_regression_offset(cycle)) for cycle in range(4800)]
        return "nominal position offset (counts)", points
    raise ValueError("Unsupported regression mode")


def mode7_regression_offset(cycle):
    # Mirrors motion_profile_offset for studio_mode7_profile: 800 ms holds.
    cycle = bounded_int(cycle, 0, 4799, "Regression cycle")
    if not 400 <= cycle < 4400:
        return 0
    leg, index = divmod(cycle - 400, 1000)
    magnitude = 16384 * index**2 * (3000 - 2 * index) // 1000**3
    return (magnitude, 16384 - magnitude, -magnitude, -16384 + magnitude)[leg]
