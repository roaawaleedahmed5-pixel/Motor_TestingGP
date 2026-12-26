# Sync Testing — live Mode 7 group candidate

Studio uses its existing serial worker and BUS_SCAN1 to discover the bus.
Select 2–6 configured motors, enter a relative gearbox-output angle in degrees for each
and a common round-trip movement duration, then click Initialize + prepare.
The existing initialization settings are used with the rated supply of each
node from motor_config.py. The same pending-demand attestation as the
single-motor initialization applies once to the group.

The group executor is integrated with the existing CAN owner in
motor_service.c; motor_sync_executor.inc holds the group-specific
orchestration. All selected drives' entry states are checked using the
existing lifecycle before the shared controller heartbeat can restore any
watchdog. Each axis then runs the existing initialization, mapping,
stationary checks, and arming sequence. The clock preflight is shared.
Single-motor executors still use their original context and protocol.

Select 2 ms (500 Hz) or 4 ms (250 Hz) before preparation; the desktop defaults
to 2 ms. The shared absolute release clock uses this period and a corresponding
1400 or 3400 us SYNC slot, retaining the existing 600 us end-of-cycle reserve.
Both movement legs and holds align to the selected period; changing it does
not change the requested angle or motor speed supervision. The timing
preflight uses the selected clock. Each
axis stages one RPDO4 with correlated TPDO4 feedback before one broadcast
SYNC. The existing travel, tracking, velocity, PDO status, timing and
pending-target rules are retained; unselected peers remain supervised.
The group trajectory no longer uses the single-axis regression's fixed
16384-count and 8000-ms ceilings. It uses a common Q30 smoothstep fraction,
signed raw targets, the existing tracking reserve added to the requested
excursion, and a signed-position overflow check at the captured reference.
The single-axis regression remains unchanged. The 800 ms initial and final
holds remain unchanged.

The UI uses nominal 32768 counts per motor revolution, 101:1 for configured
M8010 E17B100L joints 1–3 (manufacturer catalogue), and 9:1 for configured
M6030G9 joints 4–6 (datasheet). Model assignment, direction, and nominal
angle scaling must be verified against the installed actuator. Per-joint
configuration is in motor_config.py, with optional measured counts per
output revolution. The default input range is ±360° relative to the starting
position; this is not a declaration of mechanical clearance.

Auto duration calculates the nominal round trip for the existing
60 motor RPM Mode 7 feedback supervision (peak smoothstep speed is 1.5×
average), then adds 10% time margin. A 360° excursion on the 101:1 joint
has a nominal minimum of 303 s and automatic duration of 333.300 s (2 ms) or 333.304 s (4 ms) plus holds;
this is not a hardware qualification. Uncheck Auto duration for manual timing.
The preview shows the two movement legs and returns to zero degrees.
The firmware captures each actual reference during preparation. Live angles
are relative to that reference; raw positions remain in tooltips and UART
logs. The extended status protocol advertises SYNC_GROUP5; update the desktop
and firmware together.

Stop All, terminal completion and faults stop emitting SYNC, attempt
correlated disable of all armed axes before settling/restoration, and
report per-node disable verification. An uncertain pending target must not
be replayed or have its mapping restored. Loss of CAN correlation can
prevent verified disable; the existing controller heartbeat is stopped
so the configured drive watchdog is the fallback, not proof of standstill.
Group fault recovery beyond that existing policy is not implemented.
No automatic re-arm.

The live table shows the actual feedback and corresponding previously
applied target (not the just-staged target). Feedback is polled by the
desktop; the selected control cycle stays on the MCU. Terminal status is
collected for each selected motor.

## Verification

From Studio:

    uv run pytest -q --tb=short

Portable tests cover confirmed transactions; the motor bus simulator
exercises the real initialization and group lifecycle for 2 and 6 motors,
mixed configured supplies, clean watchdog recovery, normal completion,
Stop All, missing feedback and an unselected enabled peer. Simulation does
not qualify the physical Tiva CAN timing, current/position dynamics, or
braking. Begin with secured unloaded motors, existing independent torque
isolation during preparation, qualified motion clearance and cutoff.
Two motors should be commissioned first; six-axis traffic can exceed the
physical cycle budget even if virtual time passes.

For interrupted cycles, SYNC_TPDO_DIAG identifies the node, receive result,
timing, and peer/transport state after group disable attempts. For a
MODE7_PRE_DISABLE_STATIONARY failure, SYNC_HOLD_DIAG reports per-node
terminal feedback evidence. This instrumentation diagnoses the faults;
it is not a workaround or proof that the physical TPDO timeout is fixed.

Group entry audit emits SYNC_ENTRY with the existing register snapshot and
the exact node/reason. When independent pending-demand clearance has been
confirmed, a specifically recognized retained watchdog operation-enabled
signature can take the shared isolated fault-disable/readback route
(SYNC_WATCHDOG_DISABLE) before restoring any controller heartbeat. Unknown
alarms or unqualified states are not repaired by assumption. All selected
entries are checked before performing that disable recovery.

If the normal final hold has valid correlated feedback but has not settled,
the group continues commanding the final reference for up to the group-specific 3000 ms settling budget. Completion requires fresh
feedback within 128 encoder counts and ±3 motor RPM for the existing spaced
consecutive observation requirement. Normal post-disable group settling
uses these same tolerances with fresh SDO samples; drive status, current,
initial stationary checks and live tracking limits remain unchanged. Tracking, transport and peer supervision
remain active. Timeout remains a fault followed by group disable. A local
guard failure also emits SYNC_GUARD_DIAG after disable attempts. This does
not relax the pending-target recovery rule or fix unobserved physical CAN
errors.

The wire command is `SYNC_CLEAR,<id>,<duration_ms>,<period_ms>`. Firmware
also accepts the earlier duration-only command at 2 ms. The new desktop
requires the explicit SYNC_GROUP5 capability. The Tiva retains its existing
bounded individual CAN transmit window even when the group slot is longer.
Feedback must correlate before the SYNC slot; no late frame is accepted for
a later transaction.

SYNC_CONFIG reports the selected timing. SYNC_TIMING reports the failing
stage, node, confirmed TX and last RX timestamp, plus scheduler timing.
SYNC_AXIS_TIMING reports correlated reply counts and last/peak response
latency per drive. On Tiva, SYNC_CAN_AT_FAULT and SYNC_CAN_CYCLE_DELTA report
cached controller evidence captured before any cleanup writes: TEC/REC,
queue state, last received ID, observed CAN error-counter increments and TX
attempts/confirmations. Counts are observed controller events, not an
external bus trace. A confirmed CAN transmission can be ACKed by any peer,
so it does not prove the intended motor consumed it. A missing TPDO with
no observed ACK error is not evidence of a missing CAN ACK.

Watchdog entry and Mode 7 arming compare the documented AVATAR statusword
with only bit 10 (target reached) ignored; all remaining state bits, controlword,
PWM, alarm, supply and retained-demand checks stay intact. In particular the
observed J3 stopped-watchdog 0034 and 0434 follow the same common recovery
procedure. Initialization and motion settling use the common +/-3 motor RPM
tolerance with their existing position/readback and consecutive-sample checks.
Standstill Capture retains its prior near-zero acquisition measurement criterion.
