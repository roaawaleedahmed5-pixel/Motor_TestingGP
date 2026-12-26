from dataclasses import replace

import pytest

from robot_studio.communication import connection
from robot_studio.communication.connection import Connection, PendingRequest
from robot_studio.worker import Worker


def pending():
    return PendingRequest(
        request_id=1,
        command=lambda rid: f"SYNC_STATUS,{rid},0",
        command_name="SYNC_STATUS",
        parser=lambda line, request_id: None,
        deadline=100.6,
        timeout=0.6,
        retries=2,
    )


def test_finalization_extends_pending_deadline():
    conn = Connection(lambda _: None)
    conn._pending = pending()

    conn.extend_pending_deadline(185.0)

    assert conn._pending.deadline == 185.0
    assert conn._pending.retries == 0


def test_finalization_timeout_cannot_retry(monkeypatch):
    conn = Connection(lambda _: None)
    conn._pending = pending()
    conn.extend_pending_deadline(185.0)

    monkeypatch.setattr(connection.time, "monotonic", lambda: 185.1)

    with pytest.raises(TimeoutError):
        conn._retry_expired()


def test_finalization_does_not_modify_handshake():
    conn = Connection(lambda _: None)
    original = replace(pending(), connecting=True)
    conn._pending = original

    conn.extend_pending_deadline(185.0)

    assert conn._pending == original


def test_finalization_window_is_not_renewed(monkeypatch):
    worker = Worker()
    worker._sync_session = True
    worker._action = "sync_status"
    worker._connection._pending = pending()

    monkeypatch.setattr(connection.time, "monotonic", lambda: 100.0)
    worker._log_line("SYNC_FINALIZE,node=0,stage=BEGIN")

    assert worker._sync_finalize_deadline == 185.0

    monkeypatch.setattr(connection.time, "monotonic", lambda: 120.0)
    worker._log_line("SYNC_FINALIZE,node=2,stage=RESTORE_BEGIN")

    assert worker._sync_finalize_deadline == 185.0
    assert worker._connection._pending.deadline == 185.0


def test_normal_motion_does_not_extend_deadline():
    worker = Worker()
    worker._sync_session = True
    worker._action = "sync_status"
    original = pending()
    worker._connection._pending = original

    worker._log_line("SYNC_TRACE,1,2,1000,200,199")

    assert worker._sync_finalize_deadline is None
    assert worker._connection._pending == original


def test_finalization_does_not_extend_stop():
    conn = Connection(lambda _: None)
    original = replace(pending(), command=lambda rid: f"SYNC_STOP,{rid}", command_name="SYNC_STOP")
    conn._pending = original

    conn.extend_pending_deadline(185.0)

    assert conn._pending == original


def test_real_sync_request_finalization():
    from unittest.mock import Mock
    from robot_studio.modules.sync_testing.service import SyncTestingService

    conn = Connection(lambda _: None)
    conn._transport = Mock()
    conn._ready = True

    SyncTestingService(conn).request("STATUS", 0, timeout=0.6, retries=2)

    assert callable(conn._pending.command)
    assert conn._pending.command_name == "SYNC_STATUS"

    conn.extend_pending_deadline(185.0)

    assert conn._pending.deadline == 185.0
    assert conn._pending.retries == 0
