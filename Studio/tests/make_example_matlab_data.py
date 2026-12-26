"""Write docs/example_matlab_data.csv: a simulated Mode 3 recording with known parameters.

It lets you check the MATLAB scripts before using real data. Not a measurement.
    uv run python tests/make_example_matlab_data.py
"""
from datetime import datetime, timedelta
from math import copysign, pi
from pathlib import Path
import random

from robot_studio import matlab_export

TRUE = {"R_ohm": 1.5, "Ke_Vs_per_rad": 1.2, "Kt_Nm_per_A": 1.2,
        "J_kg_m2": 0.02, "B_Nm_s_per_rad": 0.05, "Tc_Nm": 0.15}
DEMANDS_RPM = (30, 0, -30, 0, 30, 0, -30, 0, 30, 0, -30, 0, 30, 50, 30, 0)
SUPPLY_V, RAMP_RPM_PER_S, STEP_S, DT = 24.4, 100.0, 2.5, 0.05
START = datetime(2026, 1, 1, 12, 0, 0)      # invented clock time for the example


def rows():
    noise = random.Random(4)
    result = []
    speed = position = 0.0
    fine = 0.001
    for n in range(round(len(DEMANDS_RPM) * STEP_S / fine)):
        time = n * fine
        step = int(time / STEP_S)
        change = max(-RAMP_RPM_PER_S * fine, min(RAMP_RPM_PER_S * fine, DEMANDS_RPM[step] - speed))
        accel = change / fine * 2 * pi / 60
        speed += change
        position += speed / 60 * 32768 * fine
        if n % round(DT / fine):
            continue
        omega = speed * 2 * pi / 60
        torque = TRUE["J_kg_m2"] * accel + TRUE["B_Nm_s_per_rad"] * omega
        if abs(speed) > 1e-9:
            torque += copysign(TRUE["Tc_Nm"], speed)
        current = torque / TRUE["Kt_Nm_per_A"]
        volts = TRUE["R_ohm"] * current + TRUE["Ke_Vs_per_rad"] * omega
        measured = round(speed * 10 + noise.uniform(-1, 1)) / 10
        clock = (START + timedelta(seconds=time)).strftime("%Y-%m-%d %H:%M:%S.%f")[:-3]
        stamp = round(time * 1e6) + 1_000_000
        amps, supply = round(current * 2000), round(SUPPLY_V * 327)
        duty = round(volts / SUPPLY_V * 32768)
        new = step != (result[-1]["step"] if result else None)
        result.append(dict(zip(matlab_export.COLUMNS, (
            clock, time, round(position), measured, round(current * 2000) / 2000,
            round(SUPPLY_V * 327) / 327, round(volts / SUPPLY_V * 32768) / 327.68,
            DEMANDS_RPM[step], float("nan"), step, 0x437,
            time + 0.0003, time + 0.0012, time + 0.0009, time + 0.0015,
            len(result), stamp, 3, DEMANDS_RPM[step], stamp if new else float("nan"),
            round(position), stamp, round(measured * 10), stamp + 300, amps, stamp + 1200,
            supply, stamp + 900, duty, stamp + 1500, 1))))
    return result


if __name__ == "__main__":
    print(matlab_export.write(rows(), Path(__file__).parents[1] / "docs" / "example_matlab_data.csv"))
