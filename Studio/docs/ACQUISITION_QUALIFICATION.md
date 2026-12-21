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
