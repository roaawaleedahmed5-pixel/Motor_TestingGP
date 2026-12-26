# Feature specification: six synchronized motors on one CAN bus

**Feature branch**: `main` (repository `Motor_TestingGP`)
**Created**: 2026-12-25
**Status**: Phase 1 code written, not yet built or tested on hardware. Phases 2 to 6 not started.
**Input**: "Simplify the GUI and the CSV for MATLAB (velocity, position, PWM, current, voltage). Parameter estimation in MATLAB. A PDF that explains the program. A time stamp. Custom speed profiles that run in real time. Control the 6 motors on one CAN bus, many profiles for each motor, synchronized, also in Mode 7."

## Background

Robot Studio is a desktop program (Python 3.13, PySide6) that talks over USB serial to a Tiva C LaunchPad (TM4C123GH6PM). The Tiva talks over CAN (1 Mbit/s, SN65HVD230 transceiver) to AVATAR M series robot joint motors using CANopen. Today the firmware controls exactly one motor at a time.

The end goal is one program and one controller that run all six joint motors of the robot together, each with its own motion profile, started and sampled in step with each other, and that record data good enough for parameter estimation in MATLAB.

## User stories

### Story 1: Simple single-motor test and data (priority P1)

A team member connects one motor, runs a fixed or custom test from one screen, and gets one CSV file for MATLAB.

**Why first**: every later story reuses this screen, this file and this firmware.

**Acceptance**

1. Given a connected motor, when the operator follows the hint line (Connect, Detect, choose supply, Initialize, Prepare, Start), then the test runs and a `matlab_data.csv` appears in the run folder.
2. Given the new firmware, when a Mode 1 or Mode 3 test runs, then the CSV has measured current and PWM in every row, not `NaN`.
3. Given a custom speed table (speed in rpm, hold time in seconds), when the operator starts the test, then the motor follows the table and the CSV shows each commanded speed and when it started.
4. Given the example file, when `estimate_motor_parameters` runs in MATLAB, then it returns R, Ke, J, B and Tc within 8 % of the known values.

### Story 2: Mode 7 runs to a clean end (priority P1)

A Mode 7 (interpolated position) run on one motor finishes with `MODE7_STREAM,COMPLETE` instead of the fault `MODE7_STATIONARY_VELOCITY`.

**Acceptance**

1. Given the new firmware, when the fixed Mode 7 test runs five times in a row on one motor, then all five end with `COMPLETE`.
2. Given a run where the motor really keeps moving after switch-off, then the firmware still reports a fault.

### Story 3: Mode 7 data and custom Mode 7 profiles (priority P2)

Mode 7 runs are recorded at a useful rate with current and PWM, appear in `matlab_data.csv`, and the operator can supply a custom position path.

**Acceptance**

1. A Mode 7 run produces `matlab_data.csv` with position, velocity, commanded position, current, voltage and PWM.
2. The operator can load a table of time and position points, preview it, and run it within fixed limits.

### Story 4: Several motors on one bus (priority P2)

Each motor has its own node number. The operator sees all detected motors and can run a test on any one of them without rewiring.

**Acceptance**

1. With two motors connected, Detect lists both node numbers.
2. A test on one node does not disturb the other, and CAN error counters stay at zero.

### Story 5: Six motors, synchronized (priority P3)

All six motors run their own profiles together, started on the same CAN SYNC, in Mode 3 and in Mode 7.

**Acceptance**

1. Six profiles (one per motor) start within one SYNC period of each other.
2. A fault on any motor stops all six and disables all six.
3. One recording holds all six motors, with one `matlab_data.csv` per motor on a shared time base.
4. CAN bus load, measured, stays below the agreed limit, with zero ACK, bit and form errors over a ten minute run.

### Edge cases

- A motor is missing or has the wrong node number at Detect.
- Two motors have the same node number.
- One motor has a 24 V nameplate and another 36 V.
- The laptop stops polling (cable pulled) while motors are moving.
- One motor faults in the middle of a synchronized run.
- The bus has a wiring fault (missing COM wire, wrong termination).

## Requirements

### Functional

- **FR-001** One screen for the normal workflow, with a hint that names the next step. Done, tested with simulated data.
- **FR-002** One CSV per recording with fixed columns: `timestamp`, `time_s`, `position_counts`, `velocity_rpm`, `current_A`, `voltage_V`, `pwm_percent`, `command_velocity_rpm`, `command_position_counts`, `step`, `statusword`, and the read time of velocity, current, voltage and PWM. Done.
- **FR-003** Current (0x6078) and PWM (0x2613) recorded during Mode 1 and Mode 3 motion. Firmware written, not built.
- **FR-004** Custom Mode 3 speed table: up to 32 steps, typed in output rpm and sent as whole motor rpm: up to 166 rpm output (1494 motor) on nodes 4 to 6 (M6030G9B rated speed) and 50 rpm motor on every other node, hold at least 0.2 s, at most 60 s in total, last step 0 rpm, no travel limit. Verified on hardware up to 150 rpm motor (16.7 output) on node 5. Above that: verified by simulation only, see T022.
- **FR-005** MATLAB functions `load_motor_data` and `estimate_motor_parameters`. Written, never run in MATLAB.
- **FR-006** Mode 7 ends cleanly when the only motion after switch-off is the short relaxation of the joint. Firmware written, not built.
- **FR-007** Mode 7 recording at 20 Hz or better with current and PWM, exported to the same CSV. Not started.
- **FR-008** Custom Mode 7 path from a table of time and position points, with limits on travel, speed and acceleration. Not started.
- **FR-009** The controller handles up to six nodes: detect all, initialize each, supervise each heartbeat. Bus scan, motor choice and supervision of the idle motors are written and verified by simulation only. One motor moves at a time.
- **FR-010** Synchronized start and stop of all selected motors on CAN SYNC, with a per-motor profile. Not started.
- **FR-011** Any fault, a lost heartbeat, or a lost laptop link disables every motor. Not started for more than one motor.
- **FR-012** One recording for a multi-motor run with one CSV per motor on one time base. Not started.
- **FR-013** A user guide (PDF) kept in step with the program. Done for single motor.

### Still to be decided (needs the team or the manufacturer)

- **Q1** Are the six motors assembled into the arm, or separate on the bench? This decides the travel, speed and torque limits for stories 4 and 5.
- **Q2** Torque constant Kt, gear ratio, and which shaft the speed and current refer to. Asked of the manufacturer, no answer recorded.
- **Q3** Whether the current reading (0x6078) is signed.
- **Q4** The interpolation period for six motors. 2 ms is used for one motor today and is unlikely to fit six (see `plan.md`).
- **Q5** How each motor's torque is physically inhibited on the bench, and where the supply cutoff is.

## Success criteria

- **SC-001** A new team member runs a single-motor test and opens the CSV in MATLAB within 15 minutes, using only the PDF guide.
- **SC-002** Five Mode 7 runs in a row end with `COMPLETE` on one motor.
- **SC-003** Parameter estimation on real Mode 3 data gives the same R and Ke within 10 % across three recordings.
- **SC-004** Six motors complete a synchronized 30 second profile with zero CAN errors and no fault.
- **SC-005** Pulling the USB cable during a six-motor run disables all six motors within 3 seconds.
