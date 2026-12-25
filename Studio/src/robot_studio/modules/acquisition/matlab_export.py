"""Write one MATLAB-ready table per recorded run. No GUI, no serial.

Convert past runs:  python -m robot_studio.modules.acquisition.matlab_export FOLDER
"""
import csv
import json
from pathlib import Path
import sys

from . import dataset

COLUMNS = ("sample_index", "time_s", "position_counts", "velocity_raw", "velocity_rpm",
           "current_raw", "current_A", "current_offset_s", "voltage_raw", "voltage_V",
           "voltage_offset_s", "pwm_raw", "pwm_offset_s", "all_valid")


def write(folder):
    """Create matlab_data.csv and matlab_info.json from a run's sample table.

    Values are never interpolated or carried forward; missing ones are left empty.
    time_s is the receive time of the position/velocity PDO. Each *_offset_s is
    that signal's own receive time minus time_s.
    """
    run = dataset.load(folder)
    if not run.rows:
        raise ValueError("No sample table in this run (discovery or incomplete capture)")

    def read(row, name):
        value, stamp = row.get(name + "_raw"), row.get(name + "_time_us")
        if row.get(name + "_valid") != "1" or value in (None, "") or stamp in (None, ""):
            return None, None
        return int(value), int(stamp)

    anchors = [read(row, "position")[1] for row in run.rows]
    origin = min((t for t in anchors if t is not None), default=None)
    if origin is None:
        raise ValueError("No valid position samples to time the table")

    out = []
    for row, anchor in zip(run.rows, anchors):
        record = dict.fromkeys(COLUMNS, "")
        record["sample_index"] = row["slot_index"]
        record["all_valid"] = int(row.get("all_signals_valid") == "1")
        if anchor is not None:
            record["time_s"] = f"{(anchor - origin) / 1e6:.6f}"
        values = {name: read(row, name) for name in dataset.SIGNALS}
        for name, (value, stamp) in values.items():
            if value is None:
                continue
            record["position_counts" if name == "position" else name + "_raw"] = value
            if name + "_offset_s" in record and anchor is not None:
                record[name + "_offset_s"] = f"{(stamp - anchor) / 1e6:.6f}"
        for name, column, divisor in (("velocity", "velocity_rpm", 10),
                                      ("current", "current_A", 2000),
                                      ("voltage", "voltage_V", 327)):
            if values[name][0] is not None:
                record[column] = values[name][0] / divisor
        out.append(record)

    folder = Path(folder)
    with (folder / "matlab_data.csv").open("w", newline="", encoding="utf-8") as stream:
        writer = csv.DictWriter(stream, fieldnames=COLUMNS)
        writer.writeheader()
        writer.writerows(out)
    node = None
    metadata = folder / "motor_metadata.json"
    if metadata.is_file():
        node = json.loads(metadata.read_text(encoding="utf-8")).get("node_id")
    info = {
        "node_id": node, "rate_hz": run.quality.get("rate_hz"),
        "aligned": bool(run.quality.get("aligned")), "motor_state": "stationary",
        "complete": not run.problems, "problems": run.problems,
        "time_reference": "MCU CAN receive time, not motor sensor time",
        "scaling": "velocity_raw/10, current_raw/2000, voltage_raw/327 "
                   "from documentation, not physically verified; PWM scale unknown",
        "position": "encoder counts; shaft angle and gearing not verified",
    }
    (folder / "matlab_info.json").write_text(json.dumps(info, indent=2) + "\n", encoding="utf-8")
    return folder / "matlab_data.csv"


def main(argv):
    if len(argv) != 1:
        print("Usage: python -m robot_studio.modules.acquisition.matlab_export FOLDER")
        return 2
    folders = dataset.find(argv[0])
    if not folders:
        print("No acquisition folders found")
        return 1
    for folder in folders:
        try:
            write(folder)
            print(f"OK       {folder.name}")
        except (OSError, ValueError, KeyError) as exc:
            print(f"SKIPPED  {folder.name}: {exc}")
    return 0


if __name__ == "__main__":
    raise SystemExit(main(sys.argv[1:]))
