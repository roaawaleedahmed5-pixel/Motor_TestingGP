# Phase 8.1 — passive acquisition during existing Mode 1/3 regressions

This stage records the feedback already acquired by the existing motor executor.
It does not introduce arbitrary setpoints, modify CAN polling, change a motor
parameter, add SDO requests, or enable a motor automatically.

## Data path

- Negotiated v3 capability `MODE_OBSERVE20`. New GUI requests
  `MODE_STATUS,<id>,<token>,20` for recorded Mode 1/3 sessions only. Mandatory
  status/lease polling remains 250 ms; legacy hosts and Mode 7 retain their
  original observation path.
- A single MCU mailbox holds the latest complete position, velocity,
  statusword and voltage group, copied before command/step transitions. It
  preserves independent read-completion timestamps and the last verified
  reference, where available. A partial/failed read is not published.
- Optional output is paced to a nominal maximum 20 Hz, except the final group
  can be offered at termination. Actual frequency depends on SDO completion
  and the executor (50 ms wait plus service time). No new CAN traffic is
  generated. Only one pending UART frame exists; the next available group
  supersedes skipped acquisitions and their sequence numbers expose the gaps.
- Sequence numbers count completed groups from Start (zero based on wire).
  The terminal footer counts groups attempted and dropped, including groups
  not transmitted because of pacing or backpressure. No terminal receipt means
  completeness is unknown; a zero group report is not a successful capture.
  MCU drop counters saturate at 65535. Host recorder queue drops are separate.
- All original motion/initialization/disable/heartbeat/lease/fault checks are
  retained. The optional sender does not refresh the lease. No changes to the
  stationary acquisition protocol or Mode 7 control timing.

## Supervised bench qualification (not yet performed)

1. Run desktop tests and both builds first. Confirm the correct firmware image
   and verify flashing while physically inhibited. Close any other serial
   clients. Inspect the existing ACK error evidence and independent stop,
   fixture, travel clearances, motor identity, rated supply and previously
   qualified settings before considering movement.
2. Launch Studio from the Studio directory: `uv run robot-studio`. The
   acquisition CLI remains for stationary qualification; never run them together.
3. In Motor Experiments & Analysis, select an existing Mode 1/3 regression and
   leave recording enabled. Verify node and initialize/prepare using the
   established bench procedure. Confirm the capability in the live analysis
   context and check that the graph/recording is live. Do not start if
   initialization, transport or any safety check fails. The operator must
   independently authorize and supervise any motion; no new motion profile is
   introduced by this change.
4. After the run, retain the authoritative firmware outcome (including faults).
   Export the selected run from Experiment History. Inspect `telemetry.csv`,
   `events.jsonl`, `raw_traffic.jsonl`, `manifest.json`, and `metrics.json`.
   For data completeness require `dynamic_capture_quality.all_groups_received`,
   zero host sample drops, and no missing/duplicate/reordered sequences.
   Inspect actual firmware sampling frequency and jitter, not the nominal 20 Hz.
   Compare with a prior regression and inspect the raw CAN diagnostic evidence
   for faults or changed behavior. A completed capture is not proof of safe
   motion or a successful motor regression.
5. In MATLAB, add Studio to the path and run
   `[samples,signals,quality] = import_dynamic_acquisition("exported-run-folder")`.
   The per-signal timetables are timestamped in seconds relative to the first
   position sample. Inspect quality and terminal outcome before fitting a model.

## Limits

The source remains MODE_OBSERVE1 in the CSV (same wire format); the configuration
records native_observation_target_hz=20. Reference time is verified command
completion, not an exact command submission timestamp. Step is executor progress,
not a command ID. Current and PWM are unavailable during motion at this stage,
and bus voltage is not motor phase voltage. Raw traffic is serial protocol
evidence, not a full CAN trace. The 20 Hz rate may be insufficient for fast
electrical dynamics. Do not substitute stationary readings for dynamic current
or PWM. Dynamic current and PWM need a separate qualified CAN schedule before
electrical parameter estimation. No custom or simultaneous motor commands are
enabled here.
