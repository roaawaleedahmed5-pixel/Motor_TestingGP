"""The example recording and the estimation method used by estimate_motor_parameters.m.

The same two least-squares fits, written in Python, must recover the known
parameters of the simulated example from its 20 Hz, quantized samples.
"""
import csv
from math import pi
from pathlib import Path

import pytest

from robot_studio import matlab_export
from make_example_matlab_data import TRUE, rows

EXAMPLE = Path(__file__).parents[1] / "docs" / "example_matlab_data.csv"


def least_squares(columns, target):
    """Solve the normal equations by Gaussian elimination."""
    n = len(columns)
    a = [[sum(x * y for x, y in zip(columns[r], columns[c])) for c in range(n)] +
         [sum(x * y for x, y in zip(columns[r], target))] for r in range(n)]
    for pivot in range(n):
        best = max(range(pivot, n), key=lambda r: abs(a[r][pivot]))
        a[pivot], a[best] = a[best], a[pivot]
        for r in range(n):
            if r != pivot:
                factor = a[r][pivot] / a[pivot][pivot]
                a[r] = [x - factor * y for x, y in zip(a[r], a[pivot])]
    return [a[r][n] / a[r][r] for r in range(n)]


def estimate(table):
    w = [r["velocity_rpm"] * 2 * pi / 60 for r in table]
    current = [r["current_A"] for r in table]
    volts = [r["pwm_percent"] / 100 * r["voltage_V"] for r in table]
    stamp = [r["velocity_time_s"] for r in table]
    used = [k for k, r in enumerate(table) if abs(r["pwm_percent"]) > 0.5]
    resistance, ke = least_squares([[current[k] for k in used], [w[k] for k in used]], [volts[k] for k in used])
    accel = {k: (w[k + 1] - w[k - 1]) / (stamp[k + 1] - stamp[k - 1]) for k in range(1, len(w) - 1)}
    used = [k for k in accel if abs(w[k]) > 2 * pi / 60]
    j, b, tc = least_squares([[accel[k] for k in used], [w[k] for k in used],
                              [1.0 if w[k] > 0 else -1.0 for k in used]], [current[k] for k in used])
    return {"R_ohm": resistance, "Ke_Vs_per_rad": ke, "J_kg_m2": j * ke,
            "B_Nm_s_per_rad": b * ke, "Tc_Nm": tc * ke}


def test_example_file_is_current():
    with EXAMPLE.open(newline="") as stream:
        saved = list(csv.reader(stream))
    assert saved[0] == list(matlab_export.COLUMNS)
    expected = [[matlab_export._text(row.get(name, float("nan"))) for name in matlab_export.COLUMNS] for row in rows()]
    assert saved[1:] == expected and len(expected) == 800


def test_method_recovers_the_known_parameters():
    with EXAMPLE.open(newline="") as stream:
        table = [{k: float(v) for k, v in row.items() if k != matlab_export.TIMESTAMP}
                 for row in csv.DictReader(stream)]
    found = estimate(table)
    for name, value in found.items():
        assert value == pytest.approx(TRUE[name], rel=0.08), (name, value)
