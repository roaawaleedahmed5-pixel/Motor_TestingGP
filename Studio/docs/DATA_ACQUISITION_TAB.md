# Standstill Capture tab

## Review (no hardware)
Choose a folder that holds `aq-*` run folders (or one run folder). The verdict
reports data completeness only; it does not qualify the CAN bus, units or motion.
Invalid samples leave gaps in the plot. Scaled values use documented, unverified
divisors and never replace the raw files.

## Stationary capture (hardware)
Runs the same function as `python -m robot_studio.acquisition --capture --hybrid
--stream [--aligned]`, saving into the selected folder. Firmware is unchanged.
Requires Studio disconnected, the motor powered, secured and physically torque
inhibited, and a confirmation before each run. It temporarily changes the TPDO3
timer. There is no cancel button. Do not close the console or unplug during a run.

## MATLAB files
Each hybrid capture writes `matlab_data.csv` (one row per sample period) and
`matlab_info.json`. Convert earlier runs with
`python -m robot_studio.modules.acquisition.matlab_export FOLDER`, then load with
`load_motor_data.m`. Its optional third output is interpolated onto a uniform grid.
The columns are the same as for motor test recordings.

## Not yet verified
The capture button has been tested only with a substitute for the hardware call.
First bench use: 10 Hz for 2 s, then 100 Hz for 10 s; check the verdict and
"PDO timer restoration" in `acquisition_quality.json`.

## Not included
Capture during motion. Mode 1 and Mode 3 tests record current and PWM themselves
when the firmware reports `MODE_OBSERVE_AUX1`; Mode 7 tests do not.
