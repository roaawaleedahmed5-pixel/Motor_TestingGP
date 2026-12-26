# Notes and findings

Facts collected up to 2026-12-25. Each one says how it is known.

## Hardware and wiring

- Controller: Tiva C LaunchPad (TM4C123GH6PM), CAN0 on PB5 (to transceiver D) and PB4 (from transceiver R), SN65HVD230, 1 Mbit/s.
- Motor DB9, from the manual: pin 7 COM (black-white), pin 8 CANL (brown), pin 9 CANH (white).
- Termination: one 120 ohm at each end, about 60 ohm measured between CANH and CANL with power off. The motor has no resistor inside.
- **COM wire (verified on hardware, node 4, standstill only).** With COM not connected, a 10 s standstill capture had 182 ACK errors in 3016 transmissions (6.03 per 100). COM was measured open circuit to the motor supply plus and minus, then wired to the controller and transceiver ground only. The next three captures had 0 errors (9317 transmissions in total). Not yet checked during motion or on other motors.
- The motor used on this bench needs a 24 V supply. The program's default is 36 V, so the Simple Test screen makes the operator choose.
- Windows needs the TI Stellaris ICDI driver for flashing (the virtual COM port works without it).

## Scales (from the manual, not confirmed by the manufacturer)

| Object | Meaning | Scale |
| --- | --- | --- |
| 0x6064 | position | counts |
| 0x606C | velocity | raw / 10 = rpm |
| 0x60FF | velocity target | rpm |
| 0x6078 | current | raw / 2000 = A |
| 0x6079 | supply voltage | raw / 327 = V |
| 0x2613 | PWM | raw / 327.68 = percent |

Measured on one real Mode 3 run: at 30 rpm the position changes by about 15 800 counts per second. The speed and the counts are at the motor (see "Current reading and speed side"). The torque constant and the sign of the current are unknown.

## Behaviour seen on the bench

- After power-up the motor's controlword is 2. The standstill tool refuses to start (`AQ_DISABLE_READBACK`) until `--prepare-disable` writes 0 once.
- If the motor is not still enough the tool stops with `AQ_NOT_STATIONARY`, and the controller then needs a RESET.
- If the controller does not answer `HELLO`, pressing RESET on the LaunchPad fixes it.
- Mode 1 and Mode 3 samples arrive about every 0.056 s, not 0.050 s.
- A fault locks the controller's motor session. Detect and Initialize are needed again, and sometimes a RESET.

## Mode 7 shutdown fault

All 4800 cycles of the fixed path were sent correctly in earlier runs. The fault `MODE7_STATIONARY_VELOCITY` came afterwards, from `mode7_stationary()`, which failed on the first speed above 5 raw.

Recorded samples after the verified disable (time after disable, position, speed in raw units):

| Run | 6 ms | 13 ms | 40 ms | 68 ms | 95 ms |
| --- | --- | --- | --- | --- | --- |
| A | 4352259, -3 | 4352245, -18 | 4352252, +1 | 4352252, -1 | 4352252, -1 |
| B | 44401, +1 | 44384, -32 | | | |
| C | 2598010, 0 | 2597996, 0 | 2597998, -7 | | |
| D | 4352254, 0 | 4352244, -14 | | | |

So the joint moves by up to 17 counts at up to 3.2 rpm for a few tens of milliseconds after the torque is removed, then comes back part of the way and rests. In one earlier run the final position was 27 counts from the start position; the limit is 32.

Fix in this repository (written, compiles, never run):

- `motor_lifecycle_post_disable_rest()` in `motor_lifecycle.c`, used by `mode7_settle_disabled()` in `motor_service.c`, only at the normal end of a run.
- In the first 150 ms after the verified disable a speed of up to 50 raw is accepted. After that the old rules apply (fault above 5 raw, at most three small outliers).
- Rest now needs 7 idle samples in a row instead of 3.
- Unchanged: 32-count position limit, disabled statusword, current limit, the checks before start, and the strict check after an operator Stop.
- The limits are about twice the recorded duration and one and a half times the recorded speed. Four runs are a small sample. Task T020 collects more.

An earlier attempt (wider idle band, 7 samples, same instant fault above 5) did not help, because the first excursion still tripped the instant fault.

## Serial protocol additions (not yet in COMMUNICATION_PROTOCOL.md)

| Line | Direction | Meaning |
| --- | --- | --- |
| `STUDIO_CAP,3,<id>,MODE_OBSERVE_AUX1` | controller to PC | can report current and PWM in Mode 1 and 3 |
| `STUDIO_CAP,3,<id>,MODE3_PROFILE1` | controller to PC | can run a custom Mode 3 speed table |
| `MODE_STATUS,<id>,<token>,20,1` | PC to controller | status, 20 Hz samples, also current and PWM |
| `STUDIO_AUX,1,<hex>` | controller to PC | after a `STUDIO_TEL` line: token 8, sequence 8, node 2, mode 2, time 16, current age 8, PWM age 8, current 4, PWM 4 hex digits |
| `STUDIO_CAP,3,<id>,MODE3_SPEED166` | controller to PC | custom table up to 166 motor rpm on nodes 4 to 6 |
| `STUDIO_CAP,3,<id>,JOINT_LIMITS1` | controller to PC | nodes 1 and 3 up to 1500 and node 2 up to 1000 motor rpm |
| `STUDIO_CAP,3,<id>,MODE3_SPEED1494` | controller to PC | custom table up to 1494 motor rpm (166 output) on nodes 4 to 6 |
| `STUDIO_CAP,3,<id>,BUS_SCAN1` | controller to PC | can list the motors on the bus and select one |
| `BUS_SCAN,<id>` | PC to controller | listen 3.5 s. Reply `STUDIO,3,<id>,NODES,<count>,<node>,<nmt>,...` |
| `SELECT_NODE,<id>,<node>` | PC to controller | later commands address this scanned node. Reply `STUDIO,3,<id>,SELECTED,<node>` |
| `PROFILE_CLEAR,<id>` | PC to controller | empty the staged table. Reply `STUDIO,3,<id>,PROFILE,0,0` |
| `PROFILE_STEP,<id>,<index>,<rpm>,<hold_ms>` | PC to controller | add step `index` (must be the next one). Reply `STUDIO,3,<id>,PROFILE,<count>,<total_ms>` |
| `MODE_PREPARE,<id>,3,<timeout>,<samples>,<interval>,<count>` | PC to controller | prepare Mode 3 with the staged table of `count` steps |

The controller's receive buffer is 64 characters per line, which is why the table is sent one step per line.

Custom table rules in the firmware (`motor_service.c`, `profile_tick`): a step ends when its hold time has passed. Faults: speed above 60 rpm, or for steps above 50 rpm more than 10 rpm above the step (`PROFILE_OVERSPEED`), target speed not reached within 2 s or rest not reached within 4 s (`TARGET_TIMEOUT`), turning against the target after reaching it (`PROFILE_DIRECTION`). The laptop must keep polling; after 3 s without a status request the controller stops the motor.

## Parameter estimation

- Electrical fit: V = R i + Ke w, with V = PWM / 100 x supply voltage.
- Mechanical fit: Kt i = J dw/dt + B w + Tc sign(w). Without Kt the results are J/Kt, B/Kt and Tc/Kt. The script assumes Kt = Ke when none is given and says so.
- At about 18 samples per second the fits see only slow changes. The winding inductance cannot be found.
- The example file is simulated from R 1.5, Ke 1.2, Kt 1.2, J 0.02, B 0.05, Tc 0.15. A Python copy of the fits recovered 1.4999, 1.1999, 0.0200, 0.0491, 0.1500.

## Speed limit 166 rpm (2026-12-25)

The team asked for 166 rpm. **This limit was raised before bench evidence above 51 rpm existed, which is an exception to rule 1 of the constitution.** It does not count as verified until T022 has passed.

Reasons for the value:

- The M6030G9B nameplates (three photos in the evidence package) say Nn 166 rpm, 100 W, 24 to 36 V, 4.4 A, 32768 counts.
- The reported speed and the encoder agree with the nameplate. In run `86235064` (45 rpm for 10 s) the position moved about 32 950 counts per turn of the reported speed.
- Seven completed Mode 3 runs on nodes 4 and 5 reached at most 50.9 rpm for a 50 rpm command.

| Run | Node | Highest command | Highest speed | Result |
| --- | --- | --- | --- | --- |
| 2d2aa6b9 | 4 | 50 rpm | 49.8 rpm | complete |
| 7df53397 | 4 | 50 rpm | 50.9 rpm | complete |
| 9baafd22 | 4 | 49 rpm | 48.9 rpm | complete |
| 86235064 | 4 | 45 rpm | 46.1 rpm | complete |
| T022 | | 60, 80, 100, 130, 166 rpm | | not run |

What changed with the limit:

- Only nodes 4 to 6 may exceed 50 rpm. The node number stands for the model, so a wrong node number gives a wrong limit. J1, J2 and J3 are other models.
- The overspeed trip stays at 60 rpm for steps up to 50 rpm. For faster steps it is the step speed plus 10 rpm (176 rpm at most).
- Table speeds were stored in 8 bits, which cannot hold more than 127. They now use 16 bits.
- Fixed Mode 1, 3 and 7 tests are unchanged.

Not known: whether the drive reaches 166 rpm on 24 V, and whether braking from 166 rpm lifts the supply above 26.4 V, which the firmware reports as `MOTOR_VOLTAGE` and answers by disabling the motor.

## Several motors on one bus (2026-12-25)

Verified by simulation only (`Studio/tests/test_motor_bus.c`, the real firmware logic with up to seven simulated motors).

- The scan only listens. More than six motors, or two motors with one number, is an error. Two motors whose heartbeats are exactly half a period apart cannot be told from one motor.
- One motor is tested at a time. The others are never written to individually. All motors hear the controller heartbeat, which can bring an idle motor back from its heartbeat alarm, still disabled.
- The tested motor is disabled if another motor goes silent for 1.5 s, restarts, changes state during motion, sends an emergency frame, reports itself enabled, or was not in the scan.
- Refused with several motors: Mode 7, and changing a node number.
- Current (0x6078) stays at 4 or 8 mA whatever the motor does. This question is parked at the team's request, so T021 stays open.

## ACK errors on motor 5 (2026-12-26)

From saved counters (`TIVA_CAN_STATUS`), verified on hardware at the time:

| When | Messages sent | ACK errors | Result |
| --- | --- | --- | --- |
| 2026-12-20 19:45 | 356 | 23 | one message not delivered, `CONTROLLER_HEARTBEAT_TX` |
| 2026-12-20 20:04 | 10307 | 407 | all delivered |
| 2026-12-20 23:10 | 1640 | 124 | all delivered |
| 2026-12-21 11:14 | 884 | 82 | one message not delivered, `CONTROLLER_HEARTBEAT_TX` in motion |
| 2026-12-21 11:20 | 3885 | 240 | all delivered |
| 2026-12-21 18:49, standstill 60 s | 18031 | 472 | all delivered |

- Motor 4 and motor 6 had the same errors on 18 and 19 December. Motor 4 then read 0 errors in 21554 messages on 2026-12-25 21:13.
- No flash was found between the last run with resend delays (2026-12-25 18:52) and the first without (21:01), so a wiring change is likely. Not confirmed: nobody recorded one.
- Motor 5 since then: no resend delays in 669 timing checks (run 32b23635). This is indirect evidence. The Mode 7 runs of 2026-12-26 cannot be judged.
- Each run now records its own counters (`RUN_CAN1`). Completed Mode 1 and Mode 7 runs are verified on hardware (below). Stopped and faulted runs are verified by simulation only, in Mode 3.

First runs with the counters, motor 5, firmware SHA-256 `8463303E...` flashed 2026-12-26 13:57:

| Run | Mode | Messages sent | ACK errors | Not delivered | Bit or receive errors |
| --- | --- | --- | --- | --- | --- |
| c16f5427 | 1 | 3943 | 1 (0.03 %) | 0 | 0 |
| b9d7af61 | 7 | 9964 | 2 (0.02 %) | 0 | 0 |

- Both runs completed with reason `NONE`. The peak transmit error counter was 8, the value one failed send adds. It reached 97 in the fault of 2026-12-21.
- The rate is about 200 times lower than in the runs of 20 and 21 December (6.2 % in Mode 1, 3.9 % in Mode 7). The cause of the improvement is not confirmed.
- It is not zero, and two runs is a small sample. T065 asks for zero errors, so check termination and connectors before connecting six motors.

## Current reading and speed side (2026-12-26)

From seven saved Mode 1 and 3 recordings of J4 and J5 (2d2aa6b9, 9baafd22, 86235064, 32b23635, b60087f1, c9d1ea38, c16f5427).

**0x6078 does not follow the motor. Verified in the recordings.**

- It is 8 raw (0.004 A) in every J5 sample, and 8 or 16 on J4, with the drive disabled, at 20 to 150 rpm, in both directions and during acceleration of 1000 rpm/s.
- PWM, read by the same firmware function in the same sample group, varies normally. So the CAN read and the export are not the cause. The export scale is the manual's: raw / 2000 = A.
- Estimate, not measured: accelerating only the datasheet rotor inertia (0.69e-4 kg m2) at that rate needs about 0.04 A (75 raw) with the datasheet Kt of 0.21 N m/A, without friction.
- The manual says only "actual current is x/2000(A)". It does not say supply or motor current. An earlier statement in this project that it measures supply current has no source.
- Not known: whether the reading has a threshold below which it stays at its lowest value, or never works on this drive firmware. A run with a known load decides it (`Studio/docs/PARAMETER_ESTIMATION.md`, runs 3 and 4). There is no torque or phase current object in the manual or the EDS file.

**The reported speed is the motor side of the gearbox, not the output.** From the datasheet, the recordings and one look at the output flange.

- The M6030G9 datasheet lists a motor-end encoder, 15 bit (32768 counts), 1500 rpm rated and 2000 maximum at the motor, reduction 9, and 0 to 166 rpm after reduction. The recordings show 32 760 to 33 100 counts per turn of the reported speed.

- At a reported 150 rpm the applied voltage (PWM x supply) is about 2.0 V. If 150 rpm were the output, the motor would turn at 1350 rpm and need about 30 V with the datasheet constant, more than the 24.3 V supply.
- The manual allows speed targets of +/-3000 rpm. The datasheet gives 1500 rpm for the motor and 166 rpm for the output.
- If so, "166 rpm" in Studio is about 18 rpm at the output, and the motors have only been tested up to about a tenth of their rated speed.
- Checked by the operator on 2026-12-26: in run aaacaa5e (node 5, 2 then 18 rpm output) the output turned about once, as the recorded 370 degrees with gear 9 says. Watched by eye, not measured.

**Voltage against speed**, fit V = a w + b sign(w), motor side: J4 a = 0.103 V s/rad, b = 0.58 V; J5 a = 0.092 V s/rad, b = 0.59 V; error about 0.15 V rms. a is Ke plus a friction term. The datasheet estimate in the MATLAB model is 0.210. The meaning of 100 % PWM is not documented, so neither number is confirmed.

## Output speed limit (2026-12-26)

The team asked for the output speed in Studio, with the motor maximum as the limit. The section "Speed limit 166 rpm" above mistook motor rpm for output rpm: that limit was 18.4 rpm at the output.

- Studio shows and accepts output rpm. The wire protocol, the firmware and the original CSV columns stay in motor rpm. Gear: 9 for nodes 4 to 6 (datasheet), 101 for nodes 1 to 3 (100L versions, see "Joint limits"; it was 81 until the versions were confirmed).
- New firmware limit on nodes 4 to 6: 1494 motor rpm = 166 output rpm, the datasheet rating. Other nodes stay at 50 motor rpm. **This is above the bench evidence, again an exception to rule 1 of the constitution, at the team's request.** Highest completed so far: 150 motor rpm (16.7 output), runs b60087f1 and c9d1ea38 on node 5.
- The time allowed to reach a speed is now 0.5 s plus 1.5 times the drive's own ramp, never less than before (2 s, or 4 s to stop). A full reversal needs 3 s at 1000 rpm/s.
- The overspeed margin is 10 motor rpm, or 5 % for steps above 200 motor rpm.
- Verified by simulation: full reversal at 1494, STOP at 1494, overspeed at 1494, and a supply too weak for the speed. The firmware (SHA256 D13F410B...) was flashed on 2026-12-26 at 14:36 and verified by read-back. It has not yet run a motor: its command parser still dropped table speeds above 1000 motor rpm (111 output) without a reply, so Studio timed out on Prepare (runs dfc8dc36 and a84c930f, 165 rpm output). The parser is fixed in the source and tested up to 1494. That build (SHA256 2D780332...) was flashed on 2026-12-26 at 14:58: the first attempt failed at 89 % (programming error 0x1), the retry at 50 kHz was verified by read-back. The Tiva then stored a 1485 and a -1494 rpm step and refused 1495 with PROFILE_SPEED_RANGE; motor power was off. Node 5 then ran on it at up to 165 rpm output, see the next section.

## Joint limits (2026-12-26)

The team asked for the J1 to J3 settings, from commit 1cbfc95 on `fix/motor-initialization` (36 V and 1500 motor rpm for J1 to J3, 24 V and 1500 for J4 to J6). That branch conflicts with this one, so the values were added by hand.

| Joint | Model | Supply | Limit, motor rpm | Source |
| --- | --- | --- | --- | --- |
| J1, J3 | M8010 | 36 V | 1500 | branch, catalogue rating |
| J2 | M8025 | 36 V | 1000 | catalogue rating. The branch has 1500, which the catalogue lists as the maximum |
| J4 to J6 | M6030G9 | 24 V | 1494 | unchanged, 166 rpm output |

- **Above the bench evidence for J1 to J3, again an exception to rule 1 of the constitution, at the team's request.** This program has never run these joints. Go up in steps: 150, 300, 450, 750, 1125 and 1500 motor rpm (J2: two thirds of these), nothing on the output.
- The firmware refuses more with `PROFILE_NODE_SPEED`. It reports the capability `JOINT_LIMITS1`; without it Studio keeps 50 motor rpm for J1 to J3. The node number stands for the model, so a wrong node number gives a wrong limit.
- Studio names the supply of the detected joint and warns when another one is chosen. The operator still chooses it, and the firmware still compares the choice with the measured voltage.
- **Gear of J1 to J3: 101:1.** The team confirmed the 100L versions on 2026-12-26, which agrees with the bench records of December (M8010BE17B100L, M8025BE25B100L). Studio used 81 before, so output angles and speeds of J1 to J3 exported until then are 25 % too high; the original CSV files hold motor-side values and are correct. The M8010 and M8025 files of the MATLAB repository still have 81. Not yet checked by counting turns at the output.
- Labels of the three M6030G9B (photos, 2026-12-26): 100 W, 24 to 36 V, 4.4 A, 166 rpm, 9 N m, 32768 p. The datasheet has 3.5 A and 5.4 N m; 100 W at 166 rpm is 5.8 N m, so 9 N m is not continuous at that speed.
- Flashed 2026-12-26 15:50, SHA256 50488E38..., verified at 50 kHz after a failed attempt at 100 kHz. The Tiva reports `JOINT_LIMITS1` and `REG_SCAN1`. First motion with this image: node 5, see "J5 no-load runs". Nodes 1 to 3 have not run.
- Checked by simulation only: 1500 with full reversal on nodes 1 and 3, 1000 on node 2, 1001 refused, other nodes refused above 50.

## J5 no-load runs (2026-12-26)

Node 5, M6030G9, nothing attached, 24 V, firmware 50488E38. N1 and N4 were run twice, N2 and N3 once. Tables in `Parameter_Runs/M6030G9_J4_J5_J6/No_Load`; the exports there start with `J5_` and end with `_results.csv`.

| Run | Table, output rpm | Steady speed error | Largest overshoot | ACK errors / messages |
| --- | --- | --- | --- | --- |
| 56dd8603 | N1, steps 40, 80, 120, 160 both ways | up to 0.3 % | 0.4 % | 2 / 5386 |
| f4ac69ae | N2, swing 3 | 4.2 % slow | 5 % | 0 / 5766 |
| e81cf527 | N3, swing 5 | 1.5 % slow | 4 % | 0 / 5251 |
| bb61055f | N4, reversals 150 | 0.1 % | 0.3 % | 0 / 4089 |
| ca5265c0 | N4, second run | 0.1 % | 0.3 % | 0 / 4085 |
| 1fee1c03 | N1, second run | 0.3 % | 0.4 % | 1 / 5149 |

**Measured**

- All completed with reason `NONE`. No undelivered message and no other CAN error. Supply 24.22 to 24.42 V. About 17 samples per second, longest gap 0.08 s, no missing values.
- Speed error is from the slope of the position. The reported speed is about 0.4 % lower than that slope at 160 rpm.
- Current stays at 8 raw in all of N2 and N3, and below the cutoff in part of every N1 and N4 run. Not usable.

**Fits, not measurements** (motor side, mean PWM times supply voltage in each steady hold, 40 holds)

- **Ke = 0.0857 V s/rad**, friction 0.63 V, worst hold 0.14 V. Resampling the holds gives 0.0855 to 0.0860 (95 %), but the choice of speeds matters more: N1 alone gives 0.0851. Allow about 1 %. The six earlier runs gave 0.0865.
- Repeatability: N1 alone gives 0.0853 and 0.0850. The voltage at each speed agrees within 1.2 % between the two runs. Forward 0.0862 and 0.0854, reverse 0.0844 and 0.0846.
- The 0.63 V may include losses in the drive, not only friction.
- Inertia cannot be taken from N4. J R/Kt changes from 0.0015 to below zero when the PWM is shifted by 0 to 20 ms against the speed, and the delay in the drive is not known. Use the datasheet J.
- R and Kt need the load runs, which give R/Kt. Kt = Ke is still an assumption: the label (9 N m, 4.4 A) gives 0.23 N m/A at the motor and the datasheet (5.4 N m, 3.5 A) 0.17. The definitions of voltage and current in the drive may explain part of the difference.

The no-load runs of J5 are complete. Open: the load runs.

## Current reading at high speed (2026-12-26)

Runs a05a9cc3 (160 rpm output, 3 s), cb723f3f (160, 40 s) and 05bdccd7 (165, 40 s), node 5, no load, fixed firmware 2D780332.

**Measured**

- All completed with reason `NONE`. Hold speed within 0.1 % of the request, overshoot 0.3 to 0.4 %. Supply 24.22 to 24.42 V, also while braking. Mean PWM 56 % at 160 and 58 % at 165, peak 60.3 %. ACK errors 14 in 14873 messages.
- The reported current (0x6078) moves: 0.24 to 0.25 A in the holds, peak 0.296 A. It stays at 8 raw (0.004 A) below about 65 to 75 rpm output. This corrects "does not follow the motor" above: those runs were all under the cutoff.
- It falls about 6 % during each 40 s hold at constant speed.

**Fits, not measurements**

- V = 0.086 w + 0.59 sign(w) + 0.0018 dw/dt (motor side, 0.2 V rms).
- Current above the cutoff: 0.0019 w + 4.0e-6 w^2 + 2.1e-6 w dw/dt - 0.14 A (11 mA rms). With only w^2 and w dw/dt the offset is -0.035 A but the error is larger (12 mA), so the offset is uncertain.
- It is not the motor current: that must overcome friction at low speed too, and its acceleration part would imply Kt = 0.3 N m/A, three times the voltage constant.
- It is consistent with supply current minus an offset: J w dw/dt / V predicts 2.8e-6 with the datasheet J, the fit gives 2.1e-6. A delay in the reading would also change this number. An ammeter in the supply line decides (`Studio/docs/PARAMETER_ESTIMATION.md`, run 4).
- No external current sensor is available (team, 26 December 2026), so the drive's other registers are searched. The manual and the EDS file list one current, 0x6078, and no torque. They leave out 0x2602, 03, 05 to 08, 0D, 0F, 10, 11, 16, 17, 1A and 1B. 0x2610 and 0x2611 lie next to temperature and PWM. Nobody has read them yet.
- `python -m robot_studio.register_scan` reads them, only when no test runs, and never writes. It needs firmware with the capability `REG_SCAN1` (flashed 2026-12-26 15:50; the scan itself has not been run). A value found this way counts as motor current only after it has followed a known load.
- Open: 0x2618 "stationary maximum allowable output" has a range up to 60.9 %. Whether it also limits PWM while turning is not known. Read it before the load runs.

Not known: whether 24 V is enough. With the datasheet constant 0.21 V s/rad, 24.3 V gives at most about 1100 motor rpm (123 output). If the speed is not reached the run ends with `TARGET_TIMEOUT` and the motor is disabled. Braking from high speed can raise the supply above 26.4 V, which ends the run with `MOTOR_VOLTAGE`.
