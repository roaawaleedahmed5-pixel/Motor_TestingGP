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

Measured on one real Mode 3 run: at 30 rpm the position changes by about 15 800 counts per second. Which shaft the speed refers to, the gear ratio, the torque constant and the sign of the current are unknown.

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
| `PROFILE_CLEAR,<id>` | PC to controller | empty the staged table. Reply `STUDIO,3,<id>,PROFILE,0,0` |
| `PROFILE_STEP,<id>,<index>,<rpm>,<hold_ms>` | PC to controller | add step `index` (must be the next one). Reply `STUDIO,3,<id>,PROFILE,<count>,<total_ms>` |
| `MODE_PREPARE,<id>,3,<timeout>,<samples>,<interval>,<count>` | PC to controller | prepare Mode 3 with the staged table of `count` steps |

The controller's receive buffer is 64 characters per line, which is why the table is sent one step per line.

Custom table rules in the firmware (`motor_service.c`, `profile_tick`): a step ends when its hold time has passed. Faults: speed above 60 rpm (`PROFILE_OVERSPEED`), target speed not reached within 2 s or rest not reached within 4 s (`TARGET_TIMEOUT`), turning against the target after reaching it (`PROFILE_DIRECTION`). The laptop must keep polling; after 3 s without a status request the controller stops the motor.

## Parameter estimation

- Electrical fit: V = R i + Ke w, with V = PWM / 100 x supply voltage.
- Mechanical fit: Kt i = J dw/dt + B w + Tc sign(w). Without Kt the results are J/Kt, B/Kt and Tc/Kt. The script assumes Kt = Ke when none is given and says so.
- At about 18 samples per second the fits see only slow changes. The winding inductance cannot be found.
- The example file is simulated from R 1.5, Ke 1.2, Kt 1.2, J 0.02, B 0.05, Tc 0.15. A Python copy of the fits recovered 1.4999, 1.1999, 0.0200, 0.0491, 0.1500.
