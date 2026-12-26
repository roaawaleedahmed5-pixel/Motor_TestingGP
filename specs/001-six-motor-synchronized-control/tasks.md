# Tasks: six synchronized motors on one CAN bus

**Spec**: [spec.md](spec.md) | **Plan**: [plan.md](plan.md) | **Notes**: [research.md](research.md) | **Setup**: [quickstart.md](quickstart.md)

How to read this list:

- `[x]` done. The line says how it was checked.
- `[ ]` not done.
- **BENCH** needs a person at the motor. An AI agent prepares it and reads the result, but does not start motion itself.
- Do the phases in order. Do not start a phase before the gate of the one before it has passed.

## Phase 0: finished work (2026-12-25)

- [x] T001 Simple Test screen, with Advanced tick box for everything else. `Studio/src/robot_studio/modules/simple/view.py`. Checked by tests with simulated data and by opening the real window. Used once on a real motor for a fixed Mode 3 run.
- [x] T002 `matlab_data.csv` for every recording, and for standstill captures. `Studio/src/robot_studio/matlab_export.py`. Checked by tests and on one real Mode 3 recording (223 rows).
- [x] T003 `timestamp` column (laptop date and clock time). Checked by test and on the same real recording.
- [x] T004 Desktop side of current and PWM recording (`STUDIO_AUX,1,` line, capability `MODE_OBSERVE_AUX1`). Checked by tests only.
- [x] T005 Desktop side of the custom speed table (`PROFILE_CLEAR`, `PROFILE_STEP`, capability `MODE3_PROFILE1`). Checked by tests against a simulated controller.
- [x] T006 Firmware source for current and PWM, the custom speed table and the Mode 7 shutdown fix. Compiles with Arm GNU Toolchain 16.2 with no warnings. **Never linked into a full image, never flashed, never run.**
- [x] T007 MATLAB `load_motor_data.m` and `estimate_motor_parameters.m`, and the simulated example `Studio/docs/example_matlab_data.csv`. The method was checked with a Python copy of the same fits. **The .m files were never run in MATLAB.**
- [x] T008 User guide `Studio/docs/Robot_Studio_User_Guide.pdf` (source `user_guide.html`).
- [x] T009 COM wire finding on node 4: see `research.md`. Verified on hardware at standstill only.

## Phase 1: prove the single-motor firmware

Setup and checks without the motor:

- [ ] T010 Follow `quickstart.md` on the new PC. Confirm `uv run pytest` in `Studio/` gives 103 passed and 0 skipped (the skipped test runs when `gcc` is on the PATH).
- [ ] T011 Compile and run the host C test `Studio/tests/test_motor_lifecycle.c`. It must print `MOTOR_LIFECYCLE_POLICY PASS`. It includes the new rest rule with the recorded values. This test has never been run.
- [ ] T012 Compile and run `Studio/tests/test_studio_observation.c` (pytest does this in T010). It covers the new `PROFILE_` commands and the `STUDIO_AUX` line.
- [ ] T013 Build: `Firmware\TivaC\build.ps1 -Studio`. It must end with `BUILD_OK`. Record the size and SHA-256.
- [x] T014 In MATLAB run `estimate_motor_parameters("docs\example_matlab_data.csv")` from `Studio/`. Expected: R 1.5, Ke 1.2, J 0.02, B 0.05, Tc 0.15, each within 8 %. Fix the .m files if they fail. Done 2026-12-26 in R2025b: 1.50, 1.20, 0.0200, 0.0491, 0.150.

On the motor (one motor, bolted down, nothing on the output):

- [ ] T015 **BENCH** Flash with the torque inhibited: `Firmware\TivaC\flash.ps1 -Action Program -Inhibited -Studio`. Keep the backup file it writes. Connect and confirm the capability list includes `MODE_OBSERVE_AUX1` and `MODE3_PROFILE1`.
- [ ] T016 **BENCH** One standstill capture (command in `quickstart.md`). Expected: `terminal_reason: COMPLETE`, all CAN error counts 0.
- [ ] T017 **BENCH** Fixed Mode 3 test. Expected: completes, and `current_A` and `pwm_percent` have values in every row. Check the sample period is still near 0.06 s and `dropped` in `STUDIO_TEL_END` is small.
- [ ] T018 **BENCH** Custom speed table, slow and short first: 10 rpm for 2 s. Then the default table. Expected: `command_velocity_rpm` changes at the table times and the test completes.
- [ ] T019 **BENCH** Custom table checks that must fail safely: press STOP in the middle (motor stops and is disabled), and pull the USB cable in the middle (motor is disabled within 3 s).
- [ ] T020 **BENCH** Fixed Mode 7 test, five times. Expected each time: `MODE7_STREAM,COMPLETE`. Save the `MODE7_FINAL_SAMPLE` lines of every run in `research.md`. If a run faults, record the reason and the samples before changing anything.
- [ ] T021 Run `estimate_motor_parameters` on three real Mode 3 recordings with current and PWM. Compare R and Ke between them. Check the sign of the current against the direction of rotation and note it (question Q3).

- [ ] T022 **BENCH** Speed steps for the 166 rpm output limit, node 4, 5 or 6, bolted down, nothing on the output. One run each of 30, 50, 80, 120 and 166 rpm at the output (16.7 is done, runs b60087f1 and c9d1ea38): hold 2 s, 0 rpm for 2 s, the same speed reversed for 2 s, 0 rpm. Go to the next speed only if the run completes, the overshoot is below 5 % and the voltage stays between 21.6 and 26.4 V. Write each result in `research.md`. Press STOP once at 100 rpm.

**Gate 1**: T010 to T022 done. Update the guide if anything behaved differently from what it says.

## Phase 2: Mode 7 data and custom Mode 7 paths

- [ ] T030 Read the manual and EDS for the drive's interpolation period object and for which objects can be mapped into TPDOs (current 0x6078, PWM 0x2613). Write the findings in `research.md`.
- [ ] T031 Record Mode 7 at 20 Hz or better from the TPDO data the controller already receives each cycle, without adding SDO traffic inside the 2 ms cycle.
- [ ] T032 Export Mode 7 runs to `matlab_data.csv` (the exporter already has `command_position_counts`).
- [ ] T033 Firmware: accept a loaded Mode 7 path (time and position points) with limits on amplitude, speed and acceleration, checked by the existing preflight (`motion_scheduler_preflight`).
- [ ] T034 Desktop: load a path from CSV (`waypoint_csv` in `modules/experiments/profiles.py` already validates one), preview it, send it.
- [ ] T035 **BENCH** A small custom path (a few thousand counts) five times on one motor.

**Gate 2**: T035 passes and the CSV opens in MATLAB.

## Phase 3: several nodes on one bus

- [ ] T040 Answer question Q1 (motors in the arm or on the bench) and Q5 (torque inhibition and cutoff). Write the limits per joint in `spec.md`.
- [ ] T041 **BENCH** Give each motor its own node number, one motor at a time on an otherwise empty bus: Advanced, Motor Testing, Apply, Save, repower, Detect. Label each motor.
- [ ] T042 **BENCH** Wire two motors: CANH and CANL in a line, 120 ohm at each end only (60 ohm measured with power off), COM of each motor to the controller ground after checking COM is open circuit to that motor's supply.
- [ ] T043 (written ahead of the gate at the team's request, 2026-12-25; verified by simulation in `Studio/tests/test_motor_bus.c`, not on hardware) Firmware: node table (up to 6) with per-node heartbeat observation and state. Detect returns every node found. Refuse two motors with the same node number.
- [ ] T044 (written ahead of the gate, verified by test only) Protocol and desktop: list of detected nodes, choose the node for a test. New capability name.
- [ ] T045 **BENCH** Standstill capture on each of the two nodes with the other one connected and powered. Expected: zero CAN errors.
- [ ] T046 **BENCH** A Mode 3 test on one node while the other stays disabled and still, then the other way round.

**Gate 3**: T045 and T046 pass.

## Phase 4: two motors synchronized

- [ ] T050 Design note in `research.md`: group state machine (prepare all, start all on one SYNC, stop all), and what happens on each fault.
- [ ] T051 Firmware: group run in Mode 3 with one speed table per node. Any fault, lost heartbeat or lost laptop link disables every node in the group.
- [ ] T052 Measure the bus: frames per second and error counters during a two-motor run.
- [ ] T053 Choose the Mode 7 interpolation period for six motors from T030 and T052 (question Q4). Prove the new period on one motor first.
- [ ] T054 Firmware: Mode 7 group stream, one target frame per node per cycle, one SYNC.
- [ ] T055 Recording: one run folder, one `matlab_data.csv` per node, one shared time base.
- [ ] T056 **BENCH** Two motors, different Mode 3 tables, together.
- [ ] T057 **BENCH** Two motors, Mode 7, together.
- [ ] T058 **BENCH** Fault tests with two motors: STOP, USB cable pulled, one motor's CAN connector pulled. Both motors must end disabled.

**Gate 4**: T056 to T058 pass.

## Phase 5: six motors

- [ ] T060 Group screen: one row per motor (node, supply, profile file, state), Prepare all, Start all, STOP all.
- [ ] T061 Profile sets: save and load one file that holds the profile of every motor.
- [ ] T062 **BENCH** Six motors connected, standstill capture on each, zero CAN errors.
- [ ] T063 **BENCH** Six motors, slow Mode 3 group run, 30 s.
- [ ] T064 **BENCH** Six motors, Mode 7 group run.
- [ ] T065 **BENCH** Ten minute run with zero ACK, bit and form errors. Cable-pull test: all six disabled within 3 s.

**Gate 5**: success criteria SC-004 and SC-005 in `spec.md`.

## Phase 6: documents

- [ ] T070 Update `Studio/docs/COMMUNICATION_PROTOCOL.md` with every new command, reply and capability (the Phase 0 ones are listed in `research.md`).
- [ ] T071 Update `Studio/docs/VALIDATION.md` with the bench results of every gate.
- [ ] T072 Update the PDF guide (`Studio/docs/user_guide.html`, then print to PDF) for multi-motor use.
