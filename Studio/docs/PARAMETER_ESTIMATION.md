# Parameter estimation with GPRobot_ControlTestBench

How a Robot Studio recording reaches `ControlIntegration/ParameterEstimation` in
[GPRobot_ControlTestBench](https://github.com/sara-eng963/GPRobot_ControlTestBench),
and what must be recorded to find Ke, Kt, B and K. Written against commit `fe4bcb7`.

## Loading a recording

Every `matlab_data.csv` now also contains the unscaled columns that
`import_experiment_data.m` requires. From MATLAB, with `Studio` on the path:

```matlab
data = load_estimation_data("RUN FOLDER", "M6030G9", "PATH TO GPRobot_ControlTestBench");
```

- Mode 3 (speed) recordings only. The importer refuses Modes 1 and 7 and standstill captures.
- Older recordings: `uv run python -m robot_studio.matlab_export "RUN FOLDER" --output new.csv`.
- Current or PWM recorded without its own time (firmware before 26 December 2026) is left out of the raw columns, because the importer refuses it.
- `target_velocity_raw` is the target held by the drive: 0 before the first command and while stopping, otherwise the last value written. `tx_time_us` is filled once per command.
- Samples arrive every 0.058 s, the model runs at 0.002 s. Fit against the recorded times, not the row number.

## What the parameters are in the model

| Name | In the model | Value now | Side |
| --- | --- | --- | --- |
| Ke | `M6030G9.Ke_est`, back-EMF constant | 0.210 V s/rad, from the datasheet | motor |
| Kt | `M6030G9.Kt_est`, set equal to Ke. The DC Motor block takes this one value for both | 0.210 N m/A | motor |
| B | No motor friction: damping `lam` of the DC Motor block is 0. Only the test load has `B_load` | 0 and 0.02 N m s/rad | motor, output |
| K | Gear stiffness: `gear_stiffness_trial`, in M8010 and M8025 only. M6030G9 has a rigid gearbox | 1e4 N m/rad | output |

If K means the common constant Ke = Kt = K, use the Ke row. Friction moves between
sides as B_output = gear^2 x B_motor. The model has no Coulomb friction, which the
recordings suggest is larger than the viscous part.

## Equations and what each needs

```text
V  = R i + L di/dt + Ke w                       V = pwm fraction x supply voltage
Kt i = J dw/dt + B w + Tc sign(w) + T_load/gear
```

| Parameter | Signals | Also needed |
| --- | --- | --- |
| Ke | PWM, supply voltage, speed | R i removed: a true current, or R known |
| Kt | true motor current | a known torque (mass on a lever) |
| B, Tc | true motor current, constant speeds in both directions | Kt |
| J | true motor current, acceleration | Kt. The datasheet gives 0.69e-4 kg m2 |
| K (gear) | output torque and gear twist | an angle sensor on the output side |

The reported current (0x6078) cannot be used, see `research.md`. Without a current
the recordings only give Ke + R B/Kt: 0.103 (J4) and 0.092 V s/rad (J5), about half of
the datasheet estimate. The meaning of 100 % PWM is not documented, so
this is not yet a value for the model.

## Recordings to make

Speeds are output rpm, as Studio shows them (motor rpm = 9 x output rpm on joints 4 to 6).
Start each run as usual in Studio, with a person at the bench. In the speed table, **Load...**
`docs/parameter_estimation_profile.csv` for runs 2 and 5 together: 3, 6, 10 and 16 rpm for 3 s
in both directions, then reversals between 10 and -10 rpm. The output turns about 1.9 times
each way, so nothing may be attached that could wind up.

1. **Shaft check.** Mark the output flange. Run 5 rpm for 10 s. The mark must turn about 300 degrees (0.83 turn), the last `output_angle_deg` in the CSV. If it makes about 7.5 turns, the gear ratio in Studio and `load_estimation_data.m` is wrong.
2. **Speed staircase, no load.** 3, 6, 10 and 16 rpm, then the same negative, 3 s or longer each. Gives the voltage-speed line, B and Tc.
3. **Known load.** A lever with a known mass, for example 1 kg at 0.20 m (1.96 N m; the rating is 5.4 N m). Pass slowly through horizontal, up and down. Half the difference between up and down is friction; the average is the load. Secure the mass and check the travel first.
4. **Current reference.** An ammeter in the 24 V line during runs 2 and 3. Subtract the reading with the drive disabled. Motor current is approximately line current / PWM fraction.
5. **Acceleration.** Reversals between -10 and 10 rpm, for J. At 17 samples per second only a few samples fall in each change, so repeat it several times.
6. **Validation.** One different profile that is not used for fitting.

Even without any current, run 3 gives R/Kt = V_load x gear / T_load, and run 2 gives Ke.
With the model's assumption Kt = Ke, R follows and can be compared with the datasheet 0.86 ohm.
