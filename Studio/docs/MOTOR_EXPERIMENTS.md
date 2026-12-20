# Motor Experiments & Analysis

[Phase 1 incident analysis, validation and qualification gates](MOTOR_EXPERIMENTS_PHASE1.md)

## Workstation overview

**Experiment Setup** provides a fixed regression selector and mode-specific custom segment controls.
Preview updates after an edit. Fixed Mode 1 plots absolute offsets and relative deltas as separate
discrete series. Mode 7 custom previews include position and an estimated velocity. The preview shows
duration, applicable travel and rate information. Custom setups are offline. The fixed regression
controls mirror the existing motor initialization and settling settings, and capture is enabled by default.
The shared **Activity log** can be opened from the toolbar and starts collapsed on the experiment tab.

**Live Analysis & Replay** opens position and velocity together and shares time range, zoom and pan.
The third chart can display tracking error, electrical feedback, statusword, sampling interval,
feedback age or CAN counters. CAN counters use capture time. Event markers on the host axis use
capture timestamps. Where a device-time plot has no event timestamp, it uses a nearby observation and
labels the marker accordingly. The dashboard shows provenance, source, sample rate, loss and freshness
from existing captured fields. Pause freezes charts while recording continues.

**Results & Diagnostics** provides eight metric categories and a separate timestamped event table and
shutdown view. The terminal outcome stays visible when filtering metric categories. Interval analysis
uses host capture time, or original wall-clock offsets for imported logs. Terminal results and firmware
diagnostic summaries always describe the full run.

**Experiment History** supports sortable columns and text filtering. Select up to four runs for plot
overlays or side-by-side results. Use the selected run preview to review settings, outcome and notes.
The existing export, note and live configuration copy workflows are available from this table.

### Offline demonstrations and log import

Choose **Load demonstrations** in Experiment History to populate five clearly marked synthetic runs.
The set includes position and velocity steps, an interpolated trajectory, a complete stream with a
shutdown fault, and a run with sequence gaps and CAN errors. Existing copies are reused. Synthetic
runs cannot supply a live setup and their outcomes carry no firmware authority.

**Import existing log** accepts Robot Studio **Raw traffic ? Save raw** text exports with offset-aware
ISO timestamps and protocol v3 MODE_STATE observations. Preserve the original log, original timestamp
strings, and captured diagnostics. Multiple MODE_START requests can produce multiple history entries.
The imported rows identify any available firmware timestamps and otherwise use elapsed wall-clock
capture offsets. Cached feedback freshness and unavailable fields remain unknown. An export reporting
evicted records is marked incomplete. Activity event summaries and arbitrary console text are outside
the supported import format.

### Evidence review

Opening a run in Experiment History updates Live Analysis and Results together. Select up to four
runs for comparison. Use **Connect observations** for line segments with sequence and timing breaks.
Discrete recorded commands use a staircase over contiguous samples. Synthetic model time, firmware
acquisition time and host capture offsets are labeled separately.

Imported Raw traffic uses correlated readbacks for motor identity and keeps capture time separate
from nominal Mode 7 cycle time. Legacy sample loss and freshness are unknown. Only recorded,
validated references are plotted. Re-import earlier archives to recover node and session context.
Results distinguish first observed position from initialization readback and separate cumulative CAN
counters from bracketed run changes. The shutdown charts align observations to verified disable
where possible. The pre-hold offset is estimated from hold age and disable latency. Passive
stationary evidence and residual velocity remain separate from the firmware terminal fault.

### Demonstration screenshots

[Experiment Setup](images/experiments/experiment-setup.png) ?
[Live Analysis & Replay](images/experiments/live-analysis-replay.png) ?
[Results & Diagnostics](images/experiments/results-diagnostics.png) ?
[Experiment History](images/experiments/experiment-history.png)

The layout was also rendered at 960 ? 650 logical pixels and 150% Qt scaling. To regenerate the screenshots from Studio using synthetic evidence:

```powershell
uv run python tests/render_experiment_workstation.py docs/images/experiments
```

## Getting started

Run these PowerShell commands from the repository root with Python 3.13 and uv.

```powershell
git switch feature/studio-motor-experiments-analysis
Set-Location Studio
uv sync
uv run pytest
uv run robot-studio
```

Open **Motor Experiments & Analysis**. On legacy protocol v3 firmware choose **Host status snapshots** in **Live Analysis & Replay**. The Tiva C build in this branch advertises firmware acquisitions during the existing handshake. The page shows which capture path is available. The existing serial, Detect, CAN recovery, and motor configuration controls are shared with the other pages.

### Fixed bench run

1. Under the established secured single-actuator bench conditions, Detect in **Motor Testing** and review the detected node. Verify model, supply, calibration, load and image revision in the lab record. Put metadata unavailable from the firmware in the run notes.
2. Use **Mode Testing** to set and verify common settings with Initialize, then review settling. In **Experiments → Setup**, choose Mode 1, 3, or 7. Inspect the automatically updated preview before preparing. Mode 1 uses target offsets followed by relative deltas. Modes 1 and 3 have response-dependent step timing. Mode 7 has 4,800 cycles, 2 ms per cycle, four 2 s legs and 800 ms holds at both ends.
3. Enter a run name and notes, then use **Prepare** on the experiment page for a recorded run. The **Record the next fixed regression** option also captures runs initiated from Mode Testing. Select **Start** after Prepare succeeds and the bench operator authorizes movement. Start acknowledges the request before drive enable. A change to the selected mode, settling, or common settings invalidates desktop preparation.
4. Use **Live Analysis & Replay** for host status snapshots, firmware acquisitions, or the post-disable timebase. Select the signal, use the mouse wheel or drag a rectangle to zoom, middle-drag to pan, or set a visible window. Use the host capture range to prefill the selected-interval analysis. Pause freezes the chart while capture continues. Live plots retain the most recent 3,600 observations. Scatter points preserve gaps and avoid smoothing.
5. Use **Stop** to request the existing firmware stop sequence and **End session** once motion has reached a terminal state. Firmware results and reasons take precedence over progress and numerical metrics. Use the established fault workflow and explicit recovery; the page issues no automatic recovery or motion retries. The software Stop request does not replace the independent bench cutoff.
6. Review **Results & Diagnostics** and **Experiment History**. Filter with text terms such as a node, mode, date or outcome. Select up to four runs for overlay replay or use **Open results** for an individual run. **Copy setup** fills editable controls and requires fresh preparation. **Export** copies the dataset for use in Python or MATLAB. **Add note** appends an annotation. To analyze an interval, enter its start and end on the host capture timebase in Results. The revised metrics are saved as a separate JSON file.

### Offline custom profiles

The editor accepts bounded segments in native units. Mode 1 accepts Absolute, Previous target, or Experiment start, integer position counts, and a planning dwell in milliseconds. Mode 3 accepts signed velocity raw units, step duration, and an optional bounded linear ramp duration. Mode 7 accepts smoothstep segment targets in counts at even millisecond intervals with a 2 ms minimum. CSV import uses the exact header `time_ms,position_counts`, with the first point at 0 ms and strictly increasing even times. Preview validation checks register representations, profile size, duration and position travel. Estimated peaks describe the preview. These profiles are offline while independent actuator-specific envelopes are unavailable. No custom authorization or upload command is advertised.

## Architecture and data format

```text
Mode Testing authorization → existing serial owner → existing motor service
                                          │
                            status + optional observations
                                          │
                                canonical observations
                               ┌──────────┴─────────┐
                       bounded plot history    bounded writer queue
                                                   │
                                           versioned run directory
                                                   │
                                         analysis / replay / export
```

The disk writer handles streaming CSV and JSONL on a background thread. The acquisition queue holds 2,048 items and counts drops by record type. The manifest begins as incomplete and remains recoverable with available records if interrupted. It records the authoritative terminal outcome when one arrives and distinguishes acquisition loss from a firmware fault. A known outcome can coexist with capture gaps. The UI reports storage errors separately.

| File | Contents |
| --- | --- |
| manifest.json | Schema version, run UUID, host capture origin, terminal result, queue drops |
| configuration.json | Requested and verified initialization, node, protocol capability, settling, notes, units and unavailable metadata |
| profile.csv | Fixed nominal reference by step or by cycle at 2 ms spacing |
| telemetry.csv | One row per observation with source, phase, timestamps, raw values, validity and sequences |
| raw_traffic.jsonl | Host monotonic and wall times with captured serial lines |
| events.jsonl | Lifecycle, rejection reasons and recognized firmware diagnostic fields |
| metrics.json / summary.md | Initial report, including timing and shutdown diagnostics where available |
| analysis-*.json / annotations.jsonl | Later window analysis and operator annotations |

Firmware timestamps are monotonic microseconds. Host monotonic and UTC wall timestamps use nanoseconds and are separate. Blank CSV fields indicate unavailable values. `MODE_STATE` positions and velocities are cached snapshots with unknown freshness. `MODE_OBSERVE1` provides per-field acquisition times. Mode 7 post-disable diagnostics preserve firmware offsets relative to verified disable. TPDO3 velocity and TPDO4 position can arrive at different times. The current observation path provides supply feedback for Modes 1 and 3 and current only in supported shutdown diagnostics. Controlword and verified conversion data are available where recorded in initialization or lifecycle diagnostics. Unsolicited legacy diagnostics have no run ID on the wire. Studio associates them with the capture interval and retains raw lines for review.

The portable operation exposes observations through `MotorObservation`. Tiva C supplies the optional transport hook. Other ports can retain legacy v3, or implement a bounded optional transport without changing the CANopen executor. See [wire protocol](COMMUNICATION_PROTOCOL.md#optional-experiment-observations).

### Metrics and analysis limitations

- For supported synchronized pairs, MAE is sample mean absolute error, RMSE is the root mean square error and the peak is maximum absolute error. IAE and ISE integrate the absolute and squared sampled errors by the trapezoid rule. Integration covers consecutive records up to 0.5 s apart and reports the covered time.
- Mode 1 requests are position targets. The drive's internal reference is unavailable, so tracking metrics against those targets are unavailable. Mode 3 associates a completed velocity setpoint readback with subsequent acquired velocity. Mode 7 uses the preceding confirmed SYNC reference for the correlated TPDO4. Mode 7 peak error reported by firmware covers a different population than desktop metrics from sampled observations.
- The reusable step analyzer uses first observed 10%/90% crossings, a ±2% band with a minimum hold, and the last 20% of each valid step. The recorded fixed runs lack independently timestamped step boundaries and therefore report step analysis as insufficient. Host snapshot spans describe capture coverage. Stream completion percent uses firmware-reported cycles and can reach 100% with a shutdown fault.
- Sampling results describe the observed interval distribution and gaps. The telemetry sequence counts optional export attempts, while CAN ACK counts are firmware observations. The timeline preserves other reported CAN and timing fields. An ACK observation is distinct from a confirmed individual failed frame.
- Dataset export retains proportional drive commands and measured response in raw units. Controller setpoints describe the closed-loop drive input. Physical plant identification requires verified scaling, references and acquisition coverage appropriate to the dynamics being estimated.

## Revision and bench validation

Base `b445665` came from `test/tivac-j6-j4-j5-canopen`. Experimental `e37d7b8` on `test/tivac-j5-mode7-postdisable-tolerance` shares parent `ccc5efd` and changes the post-disable treatment. This branch retains the immediate fault and no-rearm behavior from `b445665`. The source audit found the Studio Tiva path uses 4,800 cycles even though older documentation and the portable candidate fixture describe 4,500. The named `TivaC_Motor_Testing_Handoff.md` was absent locally and in reachable Git history. The audit used Tiva documentation, branch commits and source in its place.

Local ARM GCC 14.3.1 built both images against TivaWare 2.2.0.295. The base image matched the existing local build artifact hash. Its presence does not identify the firmware currently programmed into the board.

| Build | Text | Initialized data | BSS | Binary |
| --- | ---: | ---: | ---: | ---: |
| Base `b445665` | 93,748 B | 2,172 B | 4,848 B | 95,920 B |
| Feature | 96,172 B | 2,172 B | 4,968 B | 98,344 B |
| Difference | +2,424 B | 0 B | +120 B | +2,424 B |

The 127-character optional frame is 129 bytes with CRLF. With the existing 250 ms poll this is at most 516 B/s of sample TX overhead. The firmware also enforces a 5 Hz ceiling, which corresponds to 645 B/s of frames if the same transport were polled faster. A 115200 baud 8N1 link has a nominal capacity of 11,520 bytes/s per direction. Existing replies, Tiva queue residency, diagnostics and physical link timing still require on-target measurement. Host tests cover framing, optional saturation, sequence loss, Stop, MCU-reset handling, invalid profiles and recording recovery. The four original portable C programs and the new observation test passed. The separate standalone V5 image also built. The desktop suite passed 58 tests including offscreen GUI workflows, historical log import and all 4,800 C/Python reference comparisons.

### Separate flashing procedure

Build from the repository root. For approved programming on an independently inhibited bench, close Studio and use the existing inspection, backup, programming, and verification routine. Keep the image hash and readback log with the bench run.

```powershell
.\Firmware\TivaC\build.ps1 -Studio
Get-FileHash .\Firmware\TivaC\build\studio_j6.bin -Algorithm SHA256
.\Firmware\TivaC\flash.ps1 -Action Inspect -Studio
# After separate operator approval and verified independent inhibition:
.\Firmware\TivaC\flash.ps1 -Action Program -Studio -Inhibited
```

### Supervised qualification on J4, J5, and J6

- Under the lab's established conditions, compare protocol handshake, Detect and isolated initialization with the known reference image. Record exact ACK, disable-readback and communication fault reasons. Mark failures as failures.
- Compare fixed Modes 1 and 3, then Mode 7, one actuator at a time using the already approved regression setup. Record firmware identity, node-specific settings, condition, stop behavior and the full terminal result.
- Repeat paired runs with capture off and on, first at normal desktop load, then with plotting paused and an artificially slow writer/receiver. Preserve preflight and stream timing evidence for maximum release lateness, dispatch time, cycle time, SYNC/TPDO timing and deadlines. Record UART bytes, optional drop totals, and host sequence gaps.
- Exercise Stop and link interruptions in the approved bench test plan, and replay failure evidence for ACK loss, SDO timeout, stale heartbeat, pending PDO and failed final shutdown. Compare post-disable position, velocity and status separately from trajectory completion. Check that the Mode 7 post-disable transient remains visible and cannot be upgraded to a pass.
- Before custom execution, qualify a node-independent motor identity/configuration mapping to allowed position, travel, velocity, acceleration, jerk, excitation duration and load conditions. Bind the approved plan to the verified session and enforce it in the existing firmware executor. Qualify the bounded plan transfer, invalidation and release timing before exposing Start for custom profiles.

### Proposed qualified custom command contract

Keep later custom commands additive to v3. Advertise each executable profile
family separately during HELLO only after firmware qualification. Use
`EXP_CONFIG,<id>,<plan>,<index>,...` records with declared counts, native units
implicitly fixed by the selected profile family, and a fixed maximum staged
plan size. Reject duplicate/missing indices, malformed values, excessive
duration and unsupported identity/load profiles. `EXP_VALIDATE,<id>,<plan>`
would check the entire plan and return a plan revision. `EXP_PREPARE,<id>,<plan>,<revision>`
would bind the qualified plan to the node, connection/lease, verified common
settings, operating mode and settling configuration. `EXP_START,<id>,<plan>,<revision>`
would consume that authorization once through the shared mode executor.
Stop, timeouts, edits, reinitialization, reset and faults would invalidate it.
Mode 7 would transfer a compact configuration and use the existing scheduler,
RPDO and SYNC path with transferable integer reference test vectors. These
message names describe a proposed interface; this branch advertises observation only.

No motor movement or flashing was performed for this implementation. Real-time overhead, electrical feedback coverage and hardware shutdown behavior remain to be verified on the actual bench.
