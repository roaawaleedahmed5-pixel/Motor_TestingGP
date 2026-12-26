# Sync Testing — live Mode 7 group candidate

Studio uses its existing serial worker and BUS_SCAN1 to discover the bus.
Select 2–6 configured motors, enter a relative encoder-count offset for each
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

Start uses the existing 2 ms release clock and 1400 us SYNC slot. Each
axis stages one RPDO4 with correlated TPDO4 feedback before one broadcast
SYNC. The existing travel, tracking, velocity, PDO status, timing and
pending-target rules are retained; unselected peers remain supervised.
The trajectory uses the existing Mode 7 profile envelope (maximum absolute
offset 16384 raw counts, leg duration 2000–4000 ms, 800 ms initial/final
holds); no motor-specific limit is introduced. The preview shows only
the two movement legs, while the firmware adds the two holds. User-selected
offsets can have different signs or be zero; actual reference is captured
from each drive during preparation, not taken from the preview.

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
desktop; the 2 ms control cycle stays on the MCU. Terminal status is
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
