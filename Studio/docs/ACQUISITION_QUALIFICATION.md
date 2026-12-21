# CANopen acquisition qualification

Use one Studio serial connection and one isolated CANopen drive. AQ requires
Studio v3 firmware that advertises `AQ1`. Close Robot Studio before opening
the CLI. An older firmware image remains usable with the desktop GUI.

From the `Studio` directory in an installed Studio environment:

```powershell
python -m robot_studio.acquisition --help
python -m robot_studio.acquisition --port COM7 --node 5 --output aq-j5-discovery
python -m robot_studio.acquisition --port COM7 --node 5 --output aq-j5-10hz --capture --torque-inhibited
python -m robot_studio.acquisition --port COM7 --node 5 --output aq-j5-tpdo3 --capture --torque-inhibited --test-timer 3 80
```

1. Follow the bench isolation procedure. Independently inhibit torque and secure
   the fixture. Confirm J5 is the only powered CANopen node under test. Leave
   motion sessions closed. Replace `COM7` with the controller port.
2. Start with read-only discovery. Review identity, SDO sizes and aborts,
   existing timers and full mapping readback. Verify the documented candidate
   widths against those reads. Segmented identity responses are preserved as
   initial frames and the upload is closed with a client abort.
3. Attest to independent inhibition and capture the existing traffic at 10 Hz.
   The MCU requires operational NMT, a supported disabled statusword and zero
   controlword, PWM and alarm. It also checks velocity against the existing
   idle tolerance using the observed SDO width. If a guard fails, keep torque inhibited and
   investigate the fault. AQ does not initialize the drive or produce controller
   heartbeats for a detached motion session.
4. Review DLCs, per-signal rates, missing slots, losses and CAN diagnostics. A
   selected rate defines an assessment grid. It does not configure sampling.
   Try another explicitly selected rate only after reviewing the prior result.
   At high target rates shorten the window with `--duration-ms`. The CLI
   checks CAN estimates and buffer capacity and limits post-capture UART pulls.
5. If authorized, test one temporary event timer on TPDO1 or TPDO3. Inspect
   original, requested, read-back and verified restoration fields. This test
   uses correlation and a bounded restoration attempt on completion, Stop,
   cancellation or a recoverable failure. Loss of the CAN transaction epoch
   can prevent verification. Firmware then latches a fault and leaves motion
   blocked. Keep independent inhibition in place and check configuration.
6. Run `[data, quality] = import_acquisition("aq-j5-10hz")` from MATLAB.
   Preserve the output directory, including files written after a failure.

The AVATAR CANopen manual v1.6, pp. 13–14 and 23–25, and MOTOR_SN2 EDS
are candidate specifications. Their TPDO3 definitions disagree. Decoding
requires matching standard COB-ID, byte-aligned mapping and DLC from the
actual drive. The manual describes fixed automatic TPDO variables. Custom
mapping writes and periodic hybrid SDO scheduling are outside this revision.

A timestamp marks the Tiva backend's observation of a received CAN frame.
Age zero denotes a value decoded at that receive observation. Internal sensor
age is unknown. Diagnostics bracket the capture and include setup and timer
restoration traffic. TEC/REC peaks are controller lifetime peaks. The UART
estimate assumes 8N1 and a 160-byte round trip allowance. The buffered
measurement windows place zero acquisition-frame traffic on UART until
retrieval. Buffer-full drop count is a lower bound because the window ends
on the first missed frame. Missing assessment slots can reflect a slow drive
publisher, missing mappings or transport loss. Logs report these separately.

### Discovery timeout diagnostics

Discovery reads essential feedback and PDO/configuration before optional
metadata. Subindex 0 bounds each structured object. TPDO communication
reads the documented fields at 1, 2, 3 and 5 when advertised; PDO mappings and
heartbeat consumer entries use the reported array size. An unreadable or
invalid subindex 0 leaves the children unqueried. COB-ID, transmission type,
and mapping reads are required; inhibit time, event timer and controller
tuning are optional discovery fields.

Each discovery upload has a record in `motor_metadata.json` and
`raw_traffic.jsonl`, including index and subindex, request and available
response timestamps, timeout disposition, abort codes and bracketed
`TIVA_CAN_STATUS` fields. MCU request time marks submission to the CAN backend.
If the host loses the serial link before a field arrives, the export leaves it
unknown and keeps the command and any diagnostics already received.

After a 250 ms timeout on an optional discovery field, the controller can continue only
if the CAN channel and heartbeat remain healthy. It sends the indexed CANopen
client abort for timeout and drains for a bounded 50 ms. It retires the exact
node, index and subindex for the rest of the MCU boot so delayed initiation or
abort frames cannot satisfy a later read. Required reads, unexpected responses
and failed abort transmissions retain the normal fault handling. Capture safety
checks and timer verification still require their readbacks. Absent-object
aborts, timeouts and segmented responses with no decoded value are recorded
separately.
[CANopenNode SDO abort codes](https://github.com/CANopenNode/CANopenNode/blob/master/301/CO_SDOserver.h)

In `acquisition_quality.json`, `capture_window_received_frames` counts frames
retrieved from the capture window. `discovery_sdo_responses` counts recorded
SDO response frames, including aborts and undecoded segmented initiations.

### Capture preparation diagnostics

AQ preparation checks controlword, statusword, PWM and alarm in that order,
then stationarity. The full-width checks require zero controlword, PWM and
alarm and a statusword of `0x0414` or `0x0434`. The AVATAR CANopen manual v1.6
p. 15 describes the status bits. The full-word qualification comes from
Studio's existing motor lifecycle. Initialization can issue an explicit
disable for the qualified cold-entry state. Ordinary AQ capture preparation
only reads the controlword and reports the required and observed values.

With independent torque inhibition in place, `--prepare-disable` explicitly
authorizes a separate guarded disable before `AQ_START`. It uses the existing
cold-entry classification, three stable entry snapshots, and three disabled
readbacks. A retained target is outside this AQ authorization. The only
permitted state write is `0x6040:00 = 0x0000`. A disabled drive needs no write.
Capture runs its usual readback and stationary checks afterward.

The guarded-disable SDO transcript streams into `guarded_disable.transactions`
in `acquisition_quality.json` before capture, including the terminal result.
The regular capture preparation buffer keeps its existing capacity.
[CiA 402 drive state and statusword model](https://www.can-cia.org/can-knowledge/cia-402-series-canopen-device-profile-for-drives-and-motion-control)

`acquisition_quality.json` reports the terminal preparation result and the
internal SDOs that were reached, including timer checks and rollback when
applicable. Each record includes the comparison, any readback, MCU request
and response timestamps, abort and timeout information and CAN snapshots.
The firmware buffers these diagnostics and serves them after preparation
fails or the capture ends. Fail-fast checks leave later steps absent.


### Phase 5: stationary hybrid PDO/SDO qualification

The optional `--hybrid` mode is a single-node, electrically powered but
independently torque-inhibited bench test. No motion or custom trajectories
are authorized by this command. The original PDO-only capture is unchanged.

The MCU schedules one read-only expedited upload of each of the following
objects per requested period, at phases 0, 1/3 and 2/3:

| Signal | Object | Response width |
| --- | --- | --- |
| Current | 0x6078:00 | 2 bytes |
| Supply voltage | 0x6079:00 | 2 bytes |
| PWM | 0x2613:00 | 2 bytes |

Position and velocity use the drive's surveyed PDO mapping, not guessed
offsets. The CLI requires a verified paired position/velocity PDO mapping
and valid two-byte discovery reads of the above three objects. The target
rate is not a measurement of internal drive sensor bandwidth. All signal
times are MCU CAN receive observations.

There is one outstanding SDO at a time. The scheduler uses absolute phase
deadlines; it does not retry, overlap requests, or catch up with a burst.
The transmit deadline stays within the existing Tiva timed-send bound.
Responses must match the requested node, index, subindex, expedited width
and time window. A timeout, wrong reply, transmission failure, or nonzero
PWM during capture terminates the run and locks the motor channel. Abort
and wrong-width correlated replies can be retained as invalid raw evidence.
The existing disable, heartbeat, stationarity, timer verification and
transport checks run before capture. No extra CAN buffer is allocated.
A Stop with an outstanding SDO also retains the uncertainty lock; clean Stop
without an outstanding read uses normal timer restoration. Never treat a
failed or unverified restoration as success. Keep physical inhibition in
place and diagnose the retained lock/configuration before another capture.

The fixed 256-frame RX buffer includes SDO responses. The host budgets both
SDO requests and responses for bus load, but only RX for storage. The
conservative rate plan may refuse a 400 ms 100 Hz capture; begin with 200 ms.
Use whole sampling periods and at least two periods. Rates above 100 Hz
remain unsupported. Do not change the capture buffer to bypass rejection.

From Studio, with the GUI closed and updated firmware verified, confirm that
the single drive is secured and independently torque-inhibited. Change COM4
or node 5 if required. The explicit timer test below uses only a previously
qualified TPDO3 rate and the existing verified restoration; the timer
option is not required if the PDO already publishes at the requested rate.

```powershell
python -m robot_studio.acquisition --port COM4 --node 5 --output aq-j5-hybrid-10hz-v1 --capture --hybrid --torque-inhibited --prepare-disable --rate 10 --duration-ms 200
```

Review the output and fail/restore status before increasing the rate. Only
if the 10 Hz result is acceptable, the timer was restored (if changed),
and physical inhibition remains in place:

```powershell
python -m robot_studio.acquisition --port COM4 --node 5 --output aq-j5-hybrid-50hz-v1 --capture --hybrid --torque-inhibited --prepare-disable --rate 50 --duration-ms 200 --test-timer 3 20
```

Then repeat the review before the 100 Hz test:

```powershell
python -m robot_studio.acquisition --port COM4 --node 5 --output aq-j5-hybrid-100hz-v1 --capture --hybrid --torque-inhibited --prepare-disable --rate 100 --duration-ms 200 --test-timer 3 10
```

Use a fresh output folder for each retry. A successful capture window and
complete CSV coverage are different conditions. A missing requested signal
slot causes a nonzero CLI exit, even if the firmware reports COMPLETE.
Inspect `hybrid_complete_data`, `hybrid_missing_slots`,
`hybrid_signal_quality`, CAN diagnostics, and `timer_test.restoration`
in acquisition_quality.json. The existing CAN diagnostics bracket preparation,
capture and restoration: they are not isolated per-frame ACK measurements.

- dataset.csv: all individually timestamped CAN observations (multiple rows
  per sample period); raw_traffic.jsonl retains discovery and capture RX.
- hybrid_samples.csv: one row for each requested period, including empty
  periods after partial capture termination. Independent per-signal receive
  timestamps/source/validity/raw widths, raw values and candidate conversions.
  Selects latest paired position/velocity PDO and individual SDO readings
  within each period. No forward fill or interpolation; a valid row is not
  proof of simultaneous physical measurements. Empty fields mean unknown.
- acquisition_quality.json: frame and slot completeness, receive jitter and
  candidate rate statistics, skew, CAN diagnostic snapshots and restoration.
  In hybrid_signal_quality, statistics use the selected samples and requested
  duration; the raw event statistics remain separate.

MATLAB:

```matlab
folder = "aq-j5-hybrid-10hz-v1";
[data, quality] = import_acquisition(folder);
samples = readtable(fullfile(folder,"hybrid_samples.csv"));
valid = samples.all_signals_valid == 1;
plot(samples.elapsed_s(valid), samples.current_candidate(valid));
xlabel("Nominal time (s)"); ylabel("Current (candidate A)");
```

Voltage and current conversions remain candidates from prior documentation;
PWM scaling/current semantics and encoder reference/gearing require
independent verification. Do not use candidate engineering units for
parameter estimation until verified. This implementation is stationary and
finite-window only; dynamic acquisition and multiple simultaneous motors
remain separate future work.

## Phase 6 — finite continuous stationary hybrid streaming

Phase 5 bench baseline (J5 node 5, commit `96748ac`):

| Rate | Window | Complete slots | Max reception skew | New ACK events |
|---:|---:|---:|---:|---:|
| 10 Hz | 2000 ms | 20/20 | 66816 us | 0 |
| 50 Hz | 200 ms | 10/10 | 18278 us | 1 |
| 50 Hz | 400 ms | 20/20 | 17926 us | 0 |
| 100 Hz | 200 ms | 20/20 | 9376 us | 6 |
| 100 Hz | 200 ms | 20/20 | 8432 us | 0 |

All five required signals and timer restoration were verified for these
short-window runs. ACK counts are changes between diagnostic snapshots, not
per-frame attribution. These are not motion or long-duration qualification.

### Design and constraints

- Opt in with `--capture --hybrid --stream --torque-inhibited`. Existing
  discovery, short-window capture, GUI and motion commands retain their
  behavior. No new motion authorization or watchdog configuration writes.
- One isolated drive; explicit `--test-timer 3 PERIOD_MS` matching 10, 50 or
  100 Hz. Phase 5 guarded disable and timer verification/restoration still
  apply. Position and velocity must be in the verified TPDO3 mapping.
- Duration 2 sampling periods to 60,000 ms, integral periods only.
  The existing 256-frame array becomes a ring. The service never overwrites
  unread frames, never retries uncertain SDOs, and stops if full. Host
  keepalive every 250 ms; MCU lease expires in 1 s if the host stalls.
  A pending SDO at termination can prevent verified timer restoration, in
  which case the existing fault lock applies. Do not bypass it.
- One UART batch after CAN servicing, only with capacity and no command
  waiting. The queue reserves two full ordinary replies. No baud change,
  new blocking write path or change to the CAN backend.
- Device sends all retained raw frames. Firmware timestamp is the backend
  receive observation, not an internal sensor timestamp. Stream records do
  not align signals or imply physical unit calibration.
- Frames are journaled during capture to `stream_frames.jsonl` (flush every
  250 ms when data arrives; not power-loss durable). Final CSV/JSON exports
  use existing analysis. `stream_diagnostics.csv` contains host-timed
  periodic cached CAN counters and MCU ring high-water observations. CLI
  reports frame counts once per second. GUI integration is a later phase.
  Host RAM is bounded by the 60-second/60,000-frame limits.
- CRC, token, contiguous counter, DLC, padding and timestamp validation
  reject corrupted/foreign/missing batches. No fabricated samples or
  automatic retry. On host error the journal is retained; until terminal
  status is read, timer restoration is unknown. `hybrid_complete_data`
  requires terminal COMPLETE, verified restoration, all slots and all
  frames. Retain partial evidence if interrupted.

### Wire protocol (Tiva Studio v3)

Probe `AQ_STREAM_INFO,id` before the guarded disable. Start
`AQ_STREAM,id,rate,duration_ms,planned_rx_fps,1,3,period_ms` returns
`STUDIO,3,id,AQ_STREAM_READY,started_us`. The start request ID binds packets.
Unsolicited `AQB,<base64>` lines carry little-endian u32 token, u32 first
frame sequence, 1..7 records, then CRC32/ISO-HDLC over preceding binary
bytes. Each 14-byte record is relative u32 us offset, u16 standard CAN
identifier OR (DLC << 11), and eight payload bytes padded with zero.
Seven frames occupy 154 wire bytes including CRLF. Whole batches while
active, final partial batch after stop. No additional hardware clocks.

`AQ_STREAM_PING,id,token` renews the lease and returns
`AQ_STREAM_STATE,active,enqueued,captured,peak_ring_frames,ack,tec,rec,tx_ok,fault,rx_overrun`.
The counters are cached backend snapshots. Poll until inactive,
enqueued=captured and the host has received every frame. Then use existing
AQ_STATUS (total frames, not ring occupancy), AQ_DIAG, AQ_PREP and AQ_CLOSE.
AQ_FRAME remains for short-window mode only.

Budget: at J5's 100 Hz TPDO3 and 10 Hz TPDO1, three SDO replies per sample
give nominal 410 RX frames/s plus heartbeat; plan 420 RX frames/s including
margin. With seven-frame batches the model is 60 x 154 + 320 = 9560 bytes/s
(83.0% of 115200 baud 8N1). Plan cap 440 RX frames/s and 90% wire estimate.
Event-driven zero-timer PDOs are not rate-bounded by this estimate. Any
unexpected traffic can terminate the capture; actual UART performance
must be measured. The existing short-window conservative FPS model is
unchanged. CAN TX requests are included in the planned bus estimate.

### Bench qualification — after local builds and regression tests

Use the same isolated J5 fixture, independent physical torque inhibition
throughout, GUI closed. Flash only the Studio image after backup and verify.
Do not start motion; no physical safety guarantee is made by the CLI flag.
Start at 10 Hz for 2 seconds, 50 Hz for 2 seconds, then 100 Hz for 2 seconds.
Only if all pass, progress to 10 and 60 seconds at 100 Hz. Example from Studio:

```powershell
uv run python -m robot_studio.acquisition --port COM4 --node 5 --output aq-j5-stream-10hz-2s-v1 --capture --hybrid --stream --torque-inhibited --prepare-disable --rate 10 --duration-ms 2000 --test-timer 3 100
```

Use a fresh output directory each run. Verify `terminal_reason=COMPLETE`,
`stream_integrity_verified=true`, `hybrid_complete_data=true`,
`transport_missing_expected_frames=0`, no MCU drops, low ring high-water
and verified timer restoration. Inspect ACK and TEC changes and all signal
timestamps; no pass claim for missing diagnostics. The drive may enter a
watchdog state during longer trials; this implementation does not change
or feed its configured consumer watchdog. If heartbeat state changes,
transport locks, stop or restoration fails, preserve the result and
investigate under physical inhibition. Do not reset or automatically retry.

Offline validation: three simulated 60-second streams (10/50/100 Hz),
ring wrap including 32-bit timestamp crossing, saturation, lease expiry,
clean stop, pending stop and transport failure; cross-language wire vector,
CRC/sequence rejection and mock CLI journaling. These do not establish
on-target UART timing, long-run stability, calibration or motion safety.

## Phase 7 — experimental PDO-anchored stationary streaming

Phase 6 J5 bench evidence: at 100 Hz for 60 s, 24,663 received frames,
6,000/6,000 complete five-signal slots, zero capture drops, peak ring 7/256,
verified timer restoration. The raw TPDO3 period averaged 9,994.086 us
(jitter standard deviation 24.692 us); three nominal bins contained two
TPDO3 frames. The selected signal receive skew reached 9,687 us.
The controller reported 471 additional ACK events and 18,013/18,013
successful application submissions. This is stationary evidence, not a
qualification of physical bus integrity, actual sensor sampling, or motion.

`--aligned` is an opt-in extension to `--capture --hybrid --stream`.
The default Phase 6 fixed-phase behavior remains unchanged. The host checks
the discovered TPDO3 mapping, and firmware re-reads the exact two-entry
mapping (position 32-bit then velocity 32-bit) before changing any timer.
There is no PDO remapping or new motor enable command.

Each accepted TPDO3 receive timestamp anchors one triplet of current,
voltage and PWM reads at offsets 0, 2,500 and 5,000 us. A single outstanding
SDO, existing 1,000 us reply reserve and bounded confirmed TX remain in
force. All three replies must arrive before their 2,500 us phase deadline;
the maximum complete group receive span is strictly below 7,500 us.
Typical span should be around 5–6 ms, subject to hardware confirmation.
A first PDO must arrive within two periods, subsequent PDO intervals must
be within nominal ±2 ms, overlapping/duplicate PDOs or wrong widths
terminate acquisition. There is no catch-up or retry of an uncertain SDO.
The run ends after the requested number of complete PDO-anchored groups
or at a hard deadline of requested duration plus two periods. This keeps
the original 60 s wire limit; for 100 Hz, the maximum requested duration
is 59,980 ms. Existing torque inhibition, guarded disable, lease, CAN
fault, Stop, buffer, and verified timer restoration rules still apply.
Partial data are retained. No automatic rearm or fault clearing is added.

### Bench check (J5)

Use the existing build/flash procedure and close the GUI. Secure the
fixture and independently inhibit torque before setting the confirmation
flag. Start with a short capture (replace COM4 only if needed):

```powershell
uv run python -m robot_studio.acquisition --port COM4 --node 5 --output aq-j5-aligned-100hz-2s-v1 --capture --hybrid --stream --aligned --torque-inhibited --prepare-disable --rate 100 --duration-ms 2000 --test-timer 3 10
```

Require COMPLETE, 200 complete groups, zero dropped/sequence errors,
verified stream and timer restoration, and skew below 7,500 us. Review
CAN diagnostics and raw timestamps before longer runs. If a fault,
uncertain transaction or restoration failure occurs, stop and inspect
the partial evidence rather than bypassing the lock or increasing timeouts.

`hybrid_samples.csv` in aligned mode adds `anchor_time_us` and
`group_sequence_valid`; `elapsed_s` is actual time from capture start,
not a uniform grid. Every signal retains its distinct timestamp and raw
value. `dataset.csv` and `stream_frames.jsonl` still preserve raw events;
no filling, interpolation or data overwriting is used for group formation.
The quality JSON reports sequence errors and median/p95/max skew of
complete groups. MATLAB:

```matlab
[samples, signals, quality] = import_aligned_acquisition("aq-j5-aligned-100hz-2s-v1");
plot(signals.velocity.Time, signals.velocity.raw)
```

Use independent timetables for timestamp-aware analysis (units remain raw
until experimentally verified). The helper refuses incomplete recordings;
inspect raw data separately if a run fails. Any common-grid resampling
must be explicitly chosen for the intended dynamic model and preserve
original data. This does not establish simultaneous internal sensor
sampling, validate conversion factors, or resolve the ACK issue.
