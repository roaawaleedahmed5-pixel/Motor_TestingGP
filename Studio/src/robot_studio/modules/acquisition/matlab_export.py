"""Write one MATLAB-ready table per recorded run. No GUI, no serial.

Convert past runs:  python -m robot_studio.modules.acquisition.matlab_export FOLDER
"""
import json
from pathlib import Path
import sys

from . import dataset
from ... import matlab_export as shared


def write(folder):
    """Create matlab_data.csv and matlab_info.json from a run's sample table.

    The table has the same columns and scaling as every other Studio recording.
    Values are never interpolated or carried forward; missing ones are NaN.
    """
    run = dataset.load(folder)
    if not run.rows:
        raise ValueError("No sample table in this run (discovery or incomplete capture)")
    folder = Path(folder)
    table = shared.write(shared.capture_table(run.rows), folder / shared.FILE_NAME)
    node = None
    metadata = folder / "motor_metadata.json"
    if metadata.is_file():
        node = json.loads(metadata.read_text(encoding="utf-8")).get("node_id")
    info = {
        "node_id": node, "rate_hz": run.quality.get("rate_hz"),
        "aligned": bool(run.quality.get("aligned")), "motor_state": "stationary",
        "complete": not run.problems, "problems": run.problems,
        "time_reference": "MCU CAN receive time, not motor sensor time",
        "scaling": "velocity_raw/10, current_raw/2000, voltage_raw/327, "
                   "pwm_raw/327.68 from documentation, not physically verified",
        "position": "encoder counts; shaft angle and gearing not verified",
    }
    (folder / "matlab_info.json").write_text(json.dumps(info, indent=2) + "\n", encoding="utf-8")
    return table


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
