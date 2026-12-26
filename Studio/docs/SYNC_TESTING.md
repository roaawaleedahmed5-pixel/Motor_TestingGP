# Sync Testing — first increment

The Sync Testing tab reuses the Studio worker and BUS_SCAN1. It can scan an idle
bus, select configured joints, and preview relative encoder-count offsets over
a shared timeline. Preview values are not motor feedback and are not sent to
the drives. The existing motor_config.py is the only motor configuration source.

The portable sync_service implements one confirmed transaction inspired by
CANComm/CANopen/canopen_master.c: one RPDO4/TPDO4 pair for each selected axis,
then one shared SYNC after all replies qualify. Per-axis feedback is associated
with the preceding applied target. A failed transaction latches the group and
does not retry; a failed or uncertain SYNC is not proof of physical standstill.

Run the portable tests from Studio:

    uv run pytest tests/test_sync_testing.py -q

The group engine is not called by the live firmware or serial dispatch yet.
No group motion commands have been added. The next increment must integrate
per-node initialization/heartbeat/drive supervision, qualified position and
timing envelopes, group stop/disable and pending-target recovery with the
single CAN owner. The existing single-axis path is intentionally unchanged.
