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

The reported current (0x6078) cannot be used as the motor current `i`. Joint 5, runs up to
165 rpm output (`research.md`, "Current reading at high speed"):

- Below a cutoff it reads 0.004 A. Unloaded, that is any speed under about 65 to 75 rpm output.
- Above it, it behaves like the current drawn from the 24 V supply minus roughly 0.15 A. This is a
  conclusion from a fit, not a measurement. Run 4 below confirms or rejects it.

Without a current the recordings give Ke + R B/Kt: 0.103 (J4, slow runs only) and 0.086 to
0.092 V s/rad (J5), less than half of the datasheet estimate. The meaning of 100 % PWM is not
documented, so this is not yet a value for the model.

**Team decision, 26 December 2026:** only one of Ke and Kt is measured and the other is assumed equal
(SI units, DC equivalent values, no electrical losses in the conversion). Ke is the one to measure:

- Ke comes from voltage and speed without load. It needs no current. Load `docs/ke_no_load_profile.csv`
  (40, 80, 120 and 160 rpm output, both directions, 37 s), motor bolted down, nothing on the output.
- J5 no-load runs of 26 December 2026: **Ke = 0.0857 V s/rad** (about 1 %) with 0.63 V of friction. Six earlier runs: 0.0865 V s/rad (motor side) with 0.59 V of friction
  and drive losses, all points within 0.09 V. The high speeds were only run in one direction. The slope
  still contains R B/Kt, so the true Ke may be slightly lower, and 100 % PWM is taken as the full supply voltage.
- Kt = Ke is an assumption, not a measurement. State it wherever Kt is used.
- The known load (run 3) is not needed for Ke. With Kt assumed it gives R = Kt x (R/Kt).

## Recordings to make

Speeds are output rpm, as Studio shows them (motor rpm = 9 x output rpm on joints 4 to 6).
Start each run as usual in Studio, with a person at the bench. In the speed table, **Load...**
`docs/parameter_estimation_profile.csv` for runs 2 and 5 together: 3, 6, 10 and 16 rpm for 3 s
in both directions, then reversals between 10 and -10 rpm. The output turns about 1.9 times
each way, so nothing may be attached that could wind up.

1. **Shaft check.** Mark the output flange. Run 5 rpm for 10 s. The mark must turn about 300 degrees (0.83 turn), the last `output_angle_deg` in the CSV. If it makes about 7.5 turns, the gear ratio in Studio and `load_estimation_data.m` is wrong.
2. **Speed staircase, no load.** 3, 6, 10 and 16 rpm, then the same negative, 3 s or longer each. Gives the voltage-speed line, B and Tc.
3. **Known load.** A lever with a known mass, for example 1 kg at 0.20 m (1.96 N m; the rating is 5.4 N m). Pass slowly through horizontal, up and down. Half the difference between up and down is friction; the average is the load. Secure the mass and check the travel first.
4. **Current reference.** An ammeter in the 24 V line, nothing on the output. Load `docs/current_check_profile.csv`: 60, 80, 100, 120, 140 and 160 rpm for 8 s each. Note the ammeter at each speed and once with the drive disabled, and subtract the latter. If ammeter minus Studio current is the same at every speed from 100 rpm up (about 0.15 A), the drive reports supply current and that difference is its offset. If not, use only the ammeter. Motor current is approximately line current / PWM fraction.
5. **Acceleration.** Reversals between -10 and 10 rpm, for J. At 17 samples per second only a few samples fall in each change, so repeat it several times.
6. **Validation.** One different profile that is not used for fitting.

Without the ammeter, run 3 gives only R/Kt = V_load x gear / T_load. Kt then needs R from
the assumption Kt = Ke. Compare the resulting R with the datasheet 0.86 ohm, whose winding convention is not stated.
