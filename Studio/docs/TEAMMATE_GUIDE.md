# Robot Studio teammate guide

Development branch `feature/studio-motor-experiments-analysis`. The implementation
baseline is `46b1d70`, which adds the stationary-velocity check to CANopen
acquisition qualification.

| Status | Scope |
| --- | --- |
| Implemented and validated offline | Fixed-mode UI, Motor Experiments & Analysis, native and host-snapshot plots, recording and replay, raw-log import, offline custom previews, CANopen acquisition CLI and MATLAB import |
| Observed on earlier hardware images | Tiva C USB handshake and isolated initialization on J6, partial Studio Mode 3 runs, and complete standalone V5 Mode 3 on J6. J5 traces include a native Mode 1 recording and a Mode 7 stream with 4,800 confirmed cycles followed by a missing terminal reply. Those observations apply to the respective images and test conditions. |
| Pending on current image | Paired fixed-mode regressions, live telemetry timing and Stop, shutdown follow-up, and stationary CANopen acquisition tests on the bench |
| Planned | Live custom trajectories, custom PDO mapping writes, periodic hybrid PDO/SDO acquisition, and sustained high-rate export |

[Validation history](VALIDATION.md) · [Phase 1 bench evidence](MOTOR_EXPERIMENTS_PHASE1.md)

## Install and launch

Install Python 3.13 and [uv](https://docs.astral.sh/uv/getting-started/installation/).
From the repository root in PowerShell:

```powershell
git switch feature/studio-motor-experiments-analysis
Set-Location Studio
uv sync
uv run robot-studio
```

`uv sync` installs PySide6, pyserial and the pytest development dependency from
`pyproject.toml`. Run `uv run pytest -q` from `Studio` for desktop tests.
Demonstrations, log import and offline profile previews work without a board.
Generated build output, local environments, and bench captures are local artifacts.

## Build and program Tiva C

Use the TM4C123GH6PM LaunchPad, Arm GNU Toolchain and TivaWare. The verified build
used GCC 14.3.1 and TivaWare 2.2.0.295. The script finds Arm GCC on PATH or in
the Windows registry. It uses `C:\ti\TivaWare_C_Series-2.2.0.295` by default,
or the SDK path supplied through `TIVAWARE_ROOT`. From the repository root:

```powershell
powershell -NoProfile -ExecutionPolicy Bypass -File .\Firmware\TivaC\build.ps1 -Studio
powershell -NoProfile -ExecutionPolicy Bypass -File .\Firmware\TivaC\build.ps1
```

The first target produces `Firmware/TivaC/build/studio_j6.bin` for Robot Studio.
The second produces `j6_can.bin` for the separate V5 characterization bench.
Each build reports its image SHA-256.

For an approved flash session, follow the lab's isolation procedure, secure the
actuator and keep torque independently inhibited through backup, programming and
reset. Close Studio, serial monitors and programmer clients. Connect one
LaunchPad through its DEBUG USB port with the ICDI driver installed. The repo
script requires LM Flash Programmer Build 1613. Set `LMFLASH_EXE` or pass
`-Programmer` if detection fails.
[TI LaunchPad manual](https://www.ti.com/lit/ug/spmu296/spmu296.pdf#page=12) ·
[TI LM Flash Programmer](https://www.ti.com/tool/LMFLASHPROGRAMMER)

```powershell
powershell -NoProfile -ExecutionPolicy Bypass -File .\Firmware\TivaC\flash.ps1
powershell -NoProfile -ExecutionPolicy Bypass -File .\Firmware\TivaC\flash.ps1 -Action Backup -Inhibited
powershell -NoProfile -ExecutionPolicy Bypass -File .\Firmware\TivaC\flash.ps1 -Action Program -Inhibited -Studio
```

The first command inspects the programmer connection. Program takes a new
full-flash backup before erasing, writing, verifying and resetting the board.
Keep the backup, image hash and verification log with the bench record. If the
script rejects the existing image or verify fails, preserve the backup and
confirm the target and recovery procedure with the bench owner. Check for
`STUDIO_BOOT,3` and a correlated Studio v3 handshake on the actual COM port at
115200 baud. For AQ, also verify the firmware advertises `AQ1`.
[Tiva C build and bench notes](../../Firmware/TivaC/README.md)

## Detect, initialize and run fixed modes

Use one secured, unloaded actuator, one CAN owner and one serial client.
Verify the drive, supply profile, travel and stopping clearance under the lab
procedure. Keep physical inhibition during configuration and an independent
cutoff available. Treat software Stop and register readback as controller
evidence. Follow the lab's process for physical isolation and motion
authorization. [Hazardous-energy control reference](https://www.osha.gov/laws-regs/regulations/standardnumber/1910/1910.147)

1. In **Motor Testing**, Connect, then **Detect**. Confirm the motor node,
   expected configuration and reported drive state. Detect ends an active
   initialized session, so detect before initializing.
2. In **Mode Testing**, select the approved supply, current, heartbeat and
   profile settings for this joint. **Initialize** and confirm the readback.
   Treat refused disable, stale heartbeat or an uncertain CAN transaction as a
   fault. Retain the raw log and use the lab recovery workflow.
3. Select a fixed mode in **Mode Testing** or **Experiment Setup**. **Prepare**
   with the reviewed settings. In Mode 7, Prepare includes a timing preflight.
   Start only with bench authorization. Changing common settings requires
   Initialize again. Changing mode or settling settings requires Prepare again.
4. Monitor progress and firmware outcome. Use **Stop** as needed and **End
   session** after the terminal state. Verify disabled evidence under the bench
   procedure. The firmware retains its fault even if later feedback is stationary.

| Mode | Fixed regression |
| --- | --- |
| 1 | Profile position, 10 moves with settling checks. Preview separates absolute offsets from relative moves. |
| 3 | Profile velocity, 16 steps with response-dependent timing and settling. |
| 7 | Interpolated position, 4,800 cycles at 2 ms on the current Tiva Studio path, nominally 500 Hz for 9.6 s. Timing, feedback, final hold and disable checks are separate from cycle count. |

## Motor Experiments & Analysis

- **Experiment Setup** previews fixed regressions. Supply a run name and notes,
  then Prepare and Start here to record. **Record the next fixed regression**
  also captures a run started from Mode Testing.
- **Live Analysis & Replay** shows position and velocity and a selectable third
  chart. Pause freezes charts while capture continues. Optional lines preserve
  gaps and discrete references use stairs. Firmware monotonic time, host
  receipt time and synthetic time are labeled. If fresh firmware observations
  are absent for 750 ms during motion, the live chart uses host snapshots
  until native observations resume. Host receipt does not establish sensor age.
- **Experiment History** opens a run in Live Analysis and Results together,
  compares up to four runs, exports data and supports notes and copying setups.
  **Load demonstrations** seeds five synthetic runs. For historical evidence use
  **Import existing log** with a protocol v3 **Activity log → Raw traffic →
  Save raw** export. Review inferred node and provenance. Older logs can have
  unknown sample loss, freshness or motion duration. Recorded references
  appear only when the available configuration and timing support them.
- **Results & Diagnostics** groups metrics and orders events by time. Review
  initial observed position separately from initialization metadata, cumulative
  ACK observations separately from run deltas, and shutdown data relative to
  verified disable where timestamps allow. Firmware faults remain authoritative.

A recorded Studio run contains `manifest.json`, `configuration.json`,
`profile.csv`, `telemetry.csv`, raw traffic and events in JSONL, and reports.
Export the run directory for replay or analysis. Store the manifests and raw
traffic alongside the CSV so timing, provenance and partial runs stay legible.
Live plots receive roughly four observations per second under normal polling.
Firmware observations carry per-field timestamps for available position,
velocity, statusword, reference and supply voltage. Some shutdown diagnostics
carry current. Legacy host status may be cached. The 500 Hz Mode 7 control
loop and the Studio plot stream have different rates.
[Workstation and run schema](MOTOR_EXPERIMENTS.md)

### Custom profiles and waypoint CSV

Custom profiles are offline previews. Mode 1 supports absolute or relative
position segments, Mode 3 supports signed velocity steps with optional ramps,
and Mode 7 supports smoothstep position segments. In the Mode 7 editor,
import a CSV with this exact header, integer position counts, first timestamp
zero and strictly increasing even millisecond timestamps. Review the preview
before using it for analysis.

```csv
time_ms,position_counts
0,0
1000,1500
2000,0
```

Live upload and execution require actuator-specific travel and rate limits,
controller-side validation and session binding, and independently verified
Stop and fault behavior.

## CANopen acquisition qualification at `46b1d70`

Use the separate CLI on a Studio v3 Tiva image that advertises `AQ1`. It
reuses the Studio serial and CAN owners. Close the GUI and end motion sessions.
On the 1 Mbit/s CAN bench use a single isolated drive, normally J5 node 5.
Secure it and physically inhibit torque before capture or an optional timer
test. The controller checks operational NMT, disabled statusword, zero
controlword, PWM and alarm, and velocity within the existing idle tolerance.
It accepts 16- and 32-bit velocity readbacks and verifies the returned width
before using it for the stationary check.

From `Studio`, replace `COM7` with the actual port and use a new output
directory each time:

```powershell
uv run python -m robot_studio.acquisition --help
uv run python -m robot_studio.acquisition --port COM7 --node 5 --output aq-j5-discovery
uv run python -m robot_studio.acquisition --port COM7 --node 5 --output aq-j5-10hz --capture --torque-inhibited
```

Start with read-only discovery. Review identity, SDO size and aborts,
configured COB-IDs and mappings, transmission type and timers. Start passive
qualification at 10 Hz. Select 50, 100, 200 or 500 Hz explicitly with `--rate`
only after reviewing earlier data. These rates define the assessment slots.
Measure actual per-signal arrivals, jitter, missing slots, buffer drops,
transport gaps and CAN error observations. Use `--duration-ms` to shorten
a window if admission checks reject it. The MCU can hold 256 frames, then the
CLI pulls sequence-numbered frames over 115200 baud UART. The bounded window
records only what the backend receives, with no implied drive sample rate.

A separately authorized timer test adds `--test-timer 3 80` to a capture command
with a fresh output directory. Only TPDO1 or TPDO3 can be tested, one per run.
Confirm the original, requested and read-back values and require
`restoration: VERIFIED` in the result. A lost CAN exchange can prevent
verification and leaves firmware fault-locked. Keep inhibition and verify
the actual drive configuration under the lab procedure.

| AQ export | Use |
| --- | --- |
| `dataset.csv` | Sample index, node, MCU receive microseconds, elapsed seconds, frame ID/DLC and source, raw values, widths, candidate unit conversions, signal timestamps, validity and age, available loss and CAN fields |
| `commands.csv` | Serial commands and host monotonic times |
| `events.csv` | Terminal and partial-run events |
| `acquisition_quality.json` | Rate, observed arrival intervals, jitter, gaps, occupancy estimate, diagnostics and timer restoration |
| `motor_metadata.json` | Reported objects, SDO sizes and aborts, decoded mappings and candidate units |
| `raw_traffic.jsonl` | Retained raw SDO responses and CAN receive frames |

Available decoded signals depend on the readback and observed DLC: position in
encoder counts, velocity (candidate raw / 10 RPM), current (candidate raw /
2000 A), voltage (candidate raw / 327 V), temperature (candidate °C), signed
PWM raw, statusword and alarm. The manual and EDS disagree about some widths
and PDO mappings. Measured frame width is evidence. Unit conversions remain
candidates. Current semantics, PWM scaling, encoder frame and mechanical
gearing remain unverified. Unavailable values stay blank or null. MCU receive
time differs from drive sensor acquisition time. Segmented identity uploads
retain the initial response and may leave full identity strings unavailable.

From MATLAB with `Studio` on its path:

```matlab
[data, quality] = import_acquisition("aq-j5-10hz");
```

The importer uses `readtable`, checks monotonic timestamps and raw/validity
consistency, and reports per-signal coverage and observed rates. Retain partial
exports on failures. [Full AQ procedure and timing semantics](ACQUISITION_QUALIFICATION.md)

## Open issues and qualification gates

| Observation | Handoff |
| --- | --- |
| Intermittent CAN ACK/BIT1, `CONTROLLER_HEARTBEAT_TX`, `SDO_TX` or `SDO_TIMEOUT` | Keep raw `TIVA_CAN_STATUS`, exact fault and timing. Review wiring, termination, transceiver, power and ground under the lab procedure. Compare cumulative ACK observations, run delta, TEC/REC peaks and TX accounting separately. CAN recovery concerns the controller and can leave the motor/protocol lock latched. |
| `INIT_DISABLE_READBACK` or `INIT_SUPPLY_PROFILE_MISMATCH` | Disabled-state checks or the selected supply profile could not be verified. Retain the initialization snapshot, check the approved drive/supply settings and resolve the cause before seeking renewed motion authorization. |
| `FINAL_POSITION` and Mode 7 post-disable velocity faults | Preserve tracking, disable and passive observations separately. A complete stream or later stationary feedback cannot upgrade the reported terminal fault. |

1. With the approved bench plan, repeat fixed Modes 1 and 3 before comparing
   Mode 7 with and without native observations. Record confirmed cycles,
   terminal reply, release and cycle timing, drops, UART bandwidth and stack
   high-water. Exercise Stop and planned communication interruption.
2. For AQ, compare reported maps and sizes with actual CAN frames, then qualify
   10 Hz and each higher rate separately. Verify per-signal rate, jitter,
   missing slots, frame loss, actual bandwidth and partial export behavior.
   Test one temporary timer at a time and verify restoration on completion,
   cancellation and recoverable failure. Check physical units independently
   before using the export for parameter estimation.
3. Allow custom live motion or sustained acquisition only after their own
   validation. The present branch has a preview editor and a short-window
   qualification recorder.

Offline handoff checks cover 66 Python tests and seven native C test programs
(motion profile, settling, lifecycle, Studio protocol/observation, TWAI policy,
AQ and Tiva UART). Both Tiva targets build. At `46b1d70`, the Studio flash
image is 105,512 B with 13,692 B of static RAM, and V5 is 24,144 B with
13,620 B of static RAM. A MATLAB R2025b smoke test imported a synthetic
recording across the 32-bit timestamp boundary and checked missing values.
These results establish host and build behavior. The current image's
motor behavior and achieved acquisition rates still need a supervised bench run.
