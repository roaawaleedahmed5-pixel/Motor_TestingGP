"""One simple, MATLAB-ready CSV per recording.

Every file has the same columns, whatever test produced it. Values use the
scales documented in the AVATAR M series manual. Missing values are NaN; this
module never interpolates, repeats or invents a measurement.

The last columns hold the unscaled drive values and Tiva times under the names
that import_experiment_data.m of the team's MATLAB repository
(GPRobot_ControlTestBench, ControlIntegration/ParameterEstimation) expects.
That importer accepts Mode 3 (speed) recordings only.

position_counts, velocity_rpm and command_velocity_rpm are at the motor, before
the gearbox, as the drive reports them. The output_ columns are the same values
after the gearbox. They are NaN for a node whose gear ratio is unknown.

Command line, for a Studio run folder or a standstill capture folder:
    uv run python -m robot_studio.matlab_export FOLDER [--output FILE.csv]
"""
import argparse
import csv
from datetime import datetime
from math import nan
from pathlib import Path

from .communication.protocol import COUNTS_PER_MOTOR_TURN, gear_ratio

VELOCITY_PER_RPM = 10       # 0x606C
CURRENT_PER_AMP = 2000      # 0x6078
VOLTAGE_PER_VOLT = 327      # 0x6079
PWM_PER_PERCENT = 327.68    # 0x2613, +/-32768 is +/-100 %

# "timestamp" is the laptop's date and clock time of each sample (local time).
TIMESTAMP = "timestamp"
RAW_COLUMNS = (
    "sample_id", "time_us", "operating_mode", "target_velocity_raw", "tx_time_us",
    "actual_position_raw", "position_rx_time_us", "actual_velocity_raw", "velocity_rx_time_us",
    "actual_current_raw", "current_rx_time_us", "system_voltage_raw", "voltage_rx_time_us",
    "pwm_output_raw", "pwm_rx_time_us", "feedback_valid",
)
OUTPUT_COLUMNS = ("gear_ratio", "output_angle_deg", "output_velocity_rpm", "output_command_rpm")
COLUMNS = (
    TIMESTAMP, "time_s", "position_counts", "velocity_rpm", "current_A", "voltage_V", "pwm_percent",
    "command_velocity_rpm", "command_position_counts", "step", "statusword",
    "velocity_time_s", "current_time_s", "voltage_time_s", "pwm_time_s",
    *RAW_COLUMNS, *OUTPUT_COLUMNS,
)
FILE_NAME = "matlab_data.csv"
NATIVE, AUXILIARY, SYNTHETIC = "MODE_OBSERVE1", "MODE_OBSERVE_AUX1", "SYNTHETIC"


def _number(value):
    return nan if value is None or value == "" else float(value)


def _present(value):
    return value is not None and value != ""


def _clock_origin(rows):
    """Laptop clock time (ns) of Tiva time zero, or None.

    Each sample reaches the laptop a little after the Tiva measured it. The
    sample with the smallest delay gives the best match between the two
    clocks, so every row then keeps the Tiva's exact spacing.
    """
    offsets = [int(r["host_wall_ns"]) - 1000 * int(r["firmware_time_us"]) for r in rows
               if r["source"] in (NATIVE, SYNTHETIC) and _present(r.get("host_wall_ns"))
               and _present(r.get("firmware_time_us"))]
    return min(offsets) if offsets else None


def _clock_text(nanoseconds):
    try:
        return datetime.fromtimestamp(nanoseconds / 1e9).strftime("%Y-%m-%d %H:%M:%S.%f")[:-3]
    except (OSError, OverflowError, ValueError):
        return ""


class _RawColumns:
    """Unscaled columns for import_experiment_data.m, one row at a time."""

    def __init__(self):
        self.target = 0     # the firmware checks that 0x60FF is 0 before it enables the drive
        self.last = {}

    def _pair(self, name, value, stamp):
        """A value counts only with its own, newer receive time."""
        if not _present(value) or not _present(stamp) or int(stamp) <= self.last.get(name, -1):
            return nan, nan
        self.last[name] = int(stamp)
        return float(value), float(stamp)

    def row(self, row, more):
        sent = nan
        if int(row["mode"]) == 3:
            if _present(row["reference_velocity"]):
                self.target = float(row["reference_velocity"])
                # The time the drive confirmed a new target, once per command.
                sent = self._pair("command", self.target, row["reference_time_us"])[1]
            elif row["phase"] == "stopping":
                self.target = 0     # an operator stop writes 0
            # Otherwise the drive still holds the last target written.
        position = self._pair("position", row["actual_position"], row["position_time_us"])
        velocity = self._pair("velocity", row["actual_velocity"], row["velocity_time_us"])
        return dict(zip(RAW_COLUMNS, (
            _number(row["firmware_sequence"]), float(row["position_time_us"]), float(row["mode"]),
            self.target if int(row["mode"]) == 3 else nan, sent, *position, *velocity,
            *self._pair("current", more.get("current_raw"), more.get("current_time_us")),
            *self._pair("voltage", row["voltage_raw"], row["voltage_time_us"]),
            *self._pair("pwm", more.get("pwm_raw"), more.get("pwm_time_us")),
            float(position[0] == position[0] and velocity[0] == velocity[0]),
        )))


def _output(row, start):
    """The same sample after the gearbox. The angle starts at 0 with the recording."""
    ratio = gear_ratio(row.get("node"))
    if ratio is None:
        return dict.fromkeys(OUTPUT_COLUMNS, nan)
    motor_rpm = _number(row["actual_velocity"]) / VELOCITY_PER_RPM
    command = _number(row["reference_velocity"]) if int(row["mode"]) == 3 else nan
    turns = (_number(row["actual_position"]) - start) / COUNTS_PER_MOTOR_TURN
    return dict(zip(OUTPUT_COLUMNS, (float(ratio), 360 * turns / ratio, motor_rpm / ratio, command / ratio)))


def table(rows):
    """Convert recorded Studio sample rows (live or read from telemetry.csv)."""
    rows = list(rows)
    extra = {int(r["firmware_sequence"]): r for r in rows if r["source"] == AUXILIARY}
    clock = _clock_origin(rows)
    result = []
    raw = _RawColumns()
    origin = last = start = None
    for row in rows:
        if row["source"] not in (NATIVE, SYNTHETIC) or row["validity"] not in ("fresh", "synthetic"):
            continue
        if not _present(row["position_time_us"]):
            continue
        stamp = int(row["position_time_us"])
        if last is not None and stamp <= last:
            continue    # the firmware may resend its latest sample
        last = stamp
        origin = stamp if origin is None else origin
        start = _number(row["actual_position"]) if start is None else start
        more = extra.get(int(row["firmware_sequence"]), {}) if row["source"] == NATIVE else row

        def seconds(source, key):
            return (int(source[key]) - origin) / 1e6 if _present(source.get(key)) else nan

        command = row["reference_position"]
        if not _present(command):
            command = row["target_position"]
        result.append(dict(zip(COLUMNS, (
            _clock_text(clock + 1000 * stamp) if clock is not None else "",
            seconds(row, "position_time_us"),
            _number(row["actual_position"]),
            _number(row["actual_velocity"]) / VELOCITY_PER_RPM,
            _number(more.get("current_raw")) / CURRENT_PER_AMP,
            _number(row["voltage_raw"]) / VOLTAGE_PER_VOLT,
            _number(more.get("pwm_raw")) / PWM_PER_PERCENT,
            _number(row["reference_velocity"]) if int(row["mode"]) == 3 else nan,
            _number(command), _number(row["step"]), _number(row["statusword"]),
            seconds(row, "velocity_time_us"), seconds(more, "current_time_us"),
            seconds(row, "voltage_time_us"), seconds(more, "pwm_time_us"),
        ))) | raw.row(row, more) | _output(row, start))
    return result


def capture_table(rows):
    """Convert hybrid_samples.csv from a 100 Hz standstill capture.

    These captures do not store the laptop clock, so "timestamp" is empty. They
    contain no motion or command, so the parameter estimation columns stay NaN.
    """
    result = []
    origin = None
    for row in rows:
        def value(name, scale=1):
            return _number(row[name + "_raw"]) / scale if row[name + "_valid"] == "1" else nan

        def seconds(name):
            return (int(row[name + "_time_us"]) - origin) / 1e6 if row[name + "_valid"] == "1" else nan

        if row["position_valid"] != "1":
            continue
        origin = int(row["position_time_us"]) if origin is None else origin
        result.append(dict(zip(COLUMNS, (
            "", seconds("position"), value("position"), value("velocity", VELOCITY_PER_RPM),
            value("current", CURRENT_PER_AMP), value("voltage", VOLTAGE_PER_VOLT),
            value("pwm", PWM_PER_PERCENT), nan, nan, nan, nan,
            seconds("velocity"), seconds("current"), seconds("voltage"), seconds("pwm"),
        ))))
    return result


def _text(value):
    if isinstance(value, str):
        return value
    if value != value:
        return "NaN"
    return str(int(value)) if value == int(value) else f"{value:.6f}".rstrip("0")


def write(rows, destination):
    if not rows:
        raise ValueError("No timestamped motor samples to export.")
    with Path(destination).open("w", encoding="utf-8", newline="") as output:
        writer = csv.writer(output)
        writer.writerow(COLUMNS)
        writer.writerows([_text(row.get(name, nan)) for name in COLUMNS] for row in rows)
    return Path(destination)


def export(folder, destination=None):
    """Write the simple CSV for either kind of recording folder."""
    folder = Path(folder)
    for name, convert in (("telemetry.csv", table), ("hybrid_samples.csv", capture_table)):
        source = folder / name
        if source.is_file():
            with source.open(encoding="utf-8", newline="") as stream:
                rows = convert(csv.DictReader(stream))
            return write(rows, destination or folder / FILE_NAME)
    raise ValueError(f"{folder} is not a Studio recording or standstill capture.")


def main(argv=None):
    parser = argparse.ArgumentParser(description="Write one MATLAB-ready CSV for a recording folder.")
    parser.add_argument("folder", type=Path)
    parser.add_argument("--output", type=Path, help=f"Default: {FILE_NAME} inside the folder")
    args = parser.parse_args(argv)
    try:
        print(export(args.folder, args.output))
    except (OSError, ValueError, KeyError) as exc:
        parser.exit(1, f"{exc}\n")


if __name__ == "__main__":
    main()
