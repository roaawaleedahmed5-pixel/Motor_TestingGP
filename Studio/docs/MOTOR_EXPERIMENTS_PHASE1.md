# Motor Experiments Phase 1

## Plan and exit criteria

The baseline already provides a single serial/CAN owner, fixed Modes 1, 3 and
7, optional v3 observations, recorder recovery, and offline profiles, replay
and diagnostics. Keep those paths. The Phase 1 change is moderate and spans
the Studio live view and decoder, shared observation code and Tiva UART adapter.

| Phase | Next acceptance gate |
| --- | --- |
| 1. Telemetry and terminal link | Simulated live fallback and native delivery, correlated terminal replies during diagnostic bursts, bounded loss reporting, portable tests and both Tiva builds. Measure paired on-target timing before qualification. |
| 2. Units and analysis | Verify drive-object scaling and clock semantics before comparing physical units or implementing per-segment metrics. |
| 3. Custom single motor | Obtain verified motor envelopes and qualify controller-side validation, session binding, deterministic execution and fail-safe stop. |
| 4. MATLAB trajectories | Preserve sampled references, validate timing and memory budgets, then qualify execution against Phase 3. |
| 5. Repeatable acquisition | Establish measured acquisition rates and reproducible exports before fitting physical parameters. |
| 6. Multi-motor | Simulate shared-owner routing and group containment. Measure bus occupancy and agree the topology before exercising synchronized joints. |
| 7–8. GUI and STM32 | Iterate on validated workflows and qualify an STM32 platform adapter against the same protocol and lifecycle. |

## Observed incident

The J5 capture `e05da3e6f72c4b3493dde185ec661682` contains 61 tokenized polls,
38 running replies with nonzero progress and zero native frames. The final
running reply was 4737/4800. The last request was `MODE_STATUS,1087663311,3764233190`.
About 20.4 ms later the host logged `MODE7_STREAM,COMPLETE` with 4800 matched
RPDO/SYNC cycles. Verified disable and four final samples followed, but there
was no correlated reply to that request. The recorder correctly retained an
interrupted outcome. The separate J5 Mode 1 capture in `04.log` contains 114
native frames.

Studio explicitly selected the firmware plot when the capability was advertised,
so a lack of native samples left the live charts empty despite incoming status.
Firmware inlined optional encoding after mandatory status formatting and rejected
the frame if that point missed the release margin. The trace cannot distinguish
this margin rejection from other optional transport losses because no summary
arrived. Tiva's terminal stdout also blocked without servicing UART RX. It
could lose a command arriving during a burst. The incident archive cannot prove
a silicon RX overrun or rule out physical link loss. The controller did emit
the diagnostic lines around the missing reply. A longer host timeout alone
would not recover the absent reply.

## Implementation and results

- Studio plots host-receipt snapshots when fresh running native samples are
  absent for 750 ms, with acquisition time and freshness marked unknown. It
  switches to the firmware clock when fresh data resumes. Timeout wording is
  controller-neutral. Terminal state still requires a correlated reply.
- Optional firmware snapshots use one bounded pending record. Encoding and
  enqueue advance in separate scheduling opportunities after mandatory work.
  Superseded snapshots and UART refusals count as drops. Slot deferrals are
  separate. Terminal stdout services ingress while waiting for UART TX space,
  without reentrant command dispatch or interleaving TX lines.
- Initialization, preparation, running, holds, settling and terminal snapshots
  reuse already collected SDO and PDO observations. Cached readbacks retain
  their original per-field timestamps and can become stale. Passive fault
  observations retain their existing diagnostic framing. There is no additional
  stationary SDO polling. If a drive supplies no fresh stationary observations,
  the displayed evidence is stale or unavailable.

| Measure | Baseline | Phase 1 |
| --- | ---: | ---: |
| Studio image | 98,344 B | 98,664 B |
| Static RAM (data + BSS) | 7,140 B | 7,452 B |
| Standalone V5 image | 24,144 B | 24,144 B |

ARM GCC 14.3.1 built both targets and checked the linker’s 8 KiB stack reservation.
Compiler-reported frames are 80 B for the optional poll, 88 B for snapshot
staging, 400 B for protocol dispatch and 40 B for UART ingress. These are
individual frames, not worst-case stack high-water measurements. At 115200
8N1 the nominal byte budget is 11,520 B/s per direction. A 129-byte observation
at the existing nominal 4 Hz uses at most 516 B/s, plus ordinary replies and
diagnostics. Firmware keeps the 200 ms optional rate limit apart from the
terminal snapshot. Physical UART delivery and Mode 7 execution overhead
remain unmeasured for this image. The standalone V5 hash matched the baseline.

Validation passed 62 Studio tests, five portable C programs and a host Tiva
UART driver mock. Tests cover analytical offline previews, missing native streams,
cache age, UART backpressure, fragmented diagnostic bursts, request correlation,
timeouts, and retaining faults and partial recordings. The UART mock links the
production Tiva adapter to fake UART and asserts that a whole incoming STATUS
command survives a terminal burst while queued and diagnostic TX stay ordered.
Its non-UART hardware stubs abort if called.

## Bench gate

Under the existing supervised bench procedure, first confirm timestamped
disabled readbacks. Re-run fixed Modes 1 and 3, then compare Mode 7 with and
without observation tokens on the same node. Capture waveform freshness,
terminal reply, each drop counter, release lateness, dispatch and cycle maxima,
and stack high-water. Include a planned communication interruption and confirm
Stop and retained fault evidence. Diagnose a post-disable velocity transient
from correlated timing and independent observations before proposing any
settling change. This phase provides no evidence that a brake engaged or that
the intermittent CAN faults were resolved. Offline Phase 2 unit and timestamp
investigation can proceed. Live execution qualifications need the bench gate.
