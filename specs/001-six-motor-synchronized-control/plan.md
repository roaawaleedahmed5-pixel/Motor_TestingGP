# Implementation plan: six synchronized motors on one CAN bus

**Date**: 2026-12-25 | **Spec**: [spec.md](spec.md) | **Notes**: [research.md](research.md) | **Tasks**: [tasks.md](tasks.md)

## Summary

Work goes in six phases. Each phase ends with a bench test, and the next phase does not start until that test has passed. Phase 1 is written but unproven: its firmware has never been built into a full image or run on a motor.

## Technical context

| Item | Value |
| --- | --- |
| Desktop | Python 3.13, PySide6, uv. Folder `Studio/`. Start with `uv run robot-studio`. |
| Controller | Tiva C LaunchPad EK-TM4C123GXL, CAN0 on PB4/PB5, SN65HVD230, 1 Mbit/s |
| Firmware | `Firmware/TivaC/studio_main.c`, `tiva_platform.c`, shared `Studio/firmware/components/motor_service` and `studio_protocol` |
| Build | Arm GNU Toolchain, TivaWare 2.2.0.295 at `C:\ti\TivaWare_C_Series-2.2.0.295`. `Firmware/TivaC/build.ps1 -Studio` |
| Flash | LM Flash Programmer Build 1613 (exact build). `Firmware/TivaC/flash.ps1 -Action Program -Inhibited -Studio` |
| Motors | AVATAR M series joint modules, CANopen, EDS in the team's documents |
| Tests | `uv run pytest` in `Studio/` (102 pass, 1 skipped without a host C compiler). Host C tests in `Studio/tests/*.c` |
| MATLAB | `Studio/load_motor_data.m`, `Studio/estimate_motor_parameters.m`. No toolbox needed |

## Structure

```text
Studio/src/robot_studio/
  communication/protocol.py      serial wire format (commands, replies, limits)
  communication/connection.py    one serial owner, capability list
  worker.py                      one request at a time, status polling, table loading
  modules/simple/view.py         Simple Test screen and speed table editor
  modules/mode_testing/          Initialize, Prepare, Start, Stop (Advanced)
  modules/experiments/           recording, telemetry decoding, analysis
  matlab_export.py               matlab_data.csv
Studio/firmware/components/
  motor_service/motor_service.c  all motor logic; single motor today
  motor_service/motor_lifecycle.c  pure rules (rest check after disable)
  motor_service/motion_stream.c  Mode 7 2 ms cycle
  studio_protocol/studio_protocol.c  serial command dispatcher
Firmware/TivaC/                  Tiva main, platform, build and flash scripts
specs/001-six-motor-synchronized-control/   this plan
```

## Phases

### Phase 1: single motor, new firmware proven (written, not tested)

Build and flash the firmware in this repository, then prove four things on one motor: current and PWM during motion, the custom speed table, the Mode 7 shutdown fix, and the MATLAB scripts on real data.

Gate: tasks T010 to T021 pass.

### Phase 2: Mode 7 data and custom Mode 7 paths

Mode 7 is recorded at about 5 Hz today and is not exported for MATLAB. The 2 ms cycle leaves little spare time (the longest cycle seen was about 1.6 ms), so current and PWM cannot be read by SDO inside the cycle. Use the motor's TPDOs for position and velocity (already received every cycle) and decide how to get current and PWM: map them into a TPDO if the drive allows it, or read them at a low rate between cycles.

Custom paths: the desktop already has an offline preview for waypoints (`modules/experiments/profiles.py`, `waypoint_csv`). The firmware runs only the fixed profile `studio_mode7_profile`. Add a loaded table with limits on amplitude, speed and acceleration, checked by the existing preflight.

Gate: a custom Mode 7 path runs five times on one motor and exports to CSV.

### Phase 3: several nodes on one bus

The firmware assumes one motor everywhere: one `test` state, one heartbeat observation, one node in every command. Introduce a node table (up to 6 entries) holding per-node state, and make detect, initialize and heartbeat supervision loop over it. Motion stays one node at a time in this phase.

Each motor needs its own node number first. The program can already change and save a node number (Advanced, Motor Testing), one motor at a time on an otherwise empty bus.

Gate: two motors on the bus, each tested alone, zero CAN errors, and the idle one stays disabled and still.

### Phase 4: two motors synchronized

Add a group run: every selected node gets its own table, all are prepared, and one start command begins them on the same SYNC. Any fault, missing heartbeat or lost laptop link disables all nodes in the group. Mode 3 first (SDO targets, low rate), then Mode 7 (RPDO per node per cycle).

Timing has to be redesigned for Mode 7. See the bus budget below.

Gate: two motors run different profiles together in Mode 3 and Mode 7, and pulling the USB cable disables both.

### Phase 5: six motors

Scale the node table and the group run to six. Add the group screen (one row per motor: node, supply, profile, state) and one recording with a CSV per motor.

Gate: success criteria SC-004 and SC-005.

### Phase 6: guide and handover

Update the PDF guide, `COMMUNICATION_PROTOCOL.md` and `VALIDATION.md` with what was proven.

## Bus budget for Mode 7 with six motors (estimate, to be measured)

At 1 Mbit/s a frame with 8 data bytes takes about 0.13 ms and one with 4 data bytes about 0.10 ms. In every cycle the bus carries one SYNC, one target frame per motor, and the feedback frames each motor sends.

| Per cycle | One motor | Six motors |
| --- | --- | --- |
| SYNC | 0.05 ms | 0.05 ms |
| Target frames | 0.10 ms | 0.60 ms |
| Feedback, one 8-byte frame per motor | 0.13 ms | 0.78 ms |
| Total | about 0.3 ms | about 1.4 ms |

With a 2 ms cycle that is about 70 % bus load for six motors before heartbeats, and the Tiva's own cycle already took up to 1.6 ms with one motor. So six motors need a longer interpolation period (4 ms gives about 36 %, 10 ms about 14 %), or feedback on every second or fifth SYNC. The drive's supported interpolation periods must be read from the manual and tried on one motor first. This is open question Q4.

## Risks

| Risk | Effect | What to do |
| --- | --- | --- |
| Phase 1 firmware has a bug that only shows on hardware | A fault, or a test that will not start | Keep the flash backup. First tests are slow and short. Read the Activity log |
| Mode 7 position at the end is close to the 32-count limit (27 seen once) | A different fault after the speed fix | Record the traces first. Do not change the limit without them |
| Motors are mounted in the arm | Free rotation is not safe | Answer Q1 before any multi-motor motion. Use travel limits per joint |
| COM wires or termination wrong with six motors | ACK errors | Check 60 ohm with power off. COM of every motor to controller ground. Measure errors at standstill first |
| 2 ms cycle cannot serve six motors | Late targets, drive faults | Decide the period in Phase 4 from measurements |
| Kt and gear ratio unknown | J, B and Tc only as ratios | Ask the manufacturer (Q2). Report ratios honestly |

## Constitution check

Every phase gate is a bench test run by a person. No safety limit changes without evidence. Protocol changes come with a capability name and tests on both sides.
