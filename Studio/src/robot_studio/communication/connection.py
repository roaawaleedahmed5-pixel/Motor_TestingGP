"""Single-owner serial session and non-blocking response lifecycle.

All methods run in the serial worker's thread. No receive loop monopolizes
the Qt event loop. Motor services retain the same request interface.
"""

from dataclasses import dataclass, replace
import secrets
import time

from .protocol import DeviceError, ProtocolError, hello_command, parse_ready, ready_request_id
from .serial_transport import SerialTransport, available_ports


@dataclass(frozen=True)
class PendingRequest:
    request_id: int
    parser: object
    deadline: float
    connecting: bool = False
    command: object = None
    timeout: float = 0.0
    retries: int = 0
    command_name: str = ""


@dataclass(frozen=True)
class Completion:
    value: object


class Connection:
    def __init__(self, log):
        self.log = log
        self._transport = None
        self._port = None
        self._ready = False
        self.capabilities = set()
        self._pending = None
        self._next_port_check = 0.0
        self._retired_requests = set()

    @property
    def connected(self):
        return self._ready

    @property
    def pending(self):
        return self._pending is not None

    def close(self):
        transport, self._transport = self._transport, None
        self._ready = False
        self.capabilities.clear()
        self._retired_requests.clear()
        self._port = None
        self._pending = None
        if transport is not None:
            transport.close()

    def _check_line(self, line, connecting=False):
        if line.startswith("STUDIO_INIT_ERROR"):
            raise ProtocolError("MCU initialization failed")
        if line.startswith("STUDIO_LINK_FAULT,"):
            raise ProtocolError("MCU link fault: " + line)
        if line.startswith("STUDIO_READY,"):
            raise ProtocolError("Old Studio firmware; flash protocol v3")
        if line.startswith(("Guru Meditation", "assert failed:", "abort()")):
            raise ProtocolError("MCU fault: " + line)
        if not connecting and line.startswith(("STUDIO_BOOT,", "rst:")):
            raise ProtocolError("MCU reset: " + line)

    def _begin(self, command, parser, timeout, connecting=False, retries=0):
        if self.pending:
            raise ProtocolError("A request is already pending")
        request_id = secrets.randbelow(0xFFFFFFFF) + 1
        while request_id in self._retired_requests:
            request_id = secrets.randbelow(0xFFFFFFFF) + 1
        message = command(request_id)
        self.log("> " + message)
        self._transport.send_line(message)
        self._pending = PendingRequest(
            request_id, parser, time.monotonic() + timeout,
            connecting, command, timeout, retries,
            command_name=message.split(",", 1)[0])

    def connect(self, port):
        self.close()
        try:
            self._transport = SerialTransport(port)
            self._port = port
            self._next_port_check = time.monotonic() + 0.5
            self._begin(hello_command, parse_ready, 5, connecting=True)
        except Exception:
            self.close()
            raise

    def request(self, command, parser, timeout, *, retries=0):
        if not self._ready:
            raise ProtocolError("Studio firmware handshake required")
        if self.pending:
            raise ProtocolError("A request is already pending")
        try:
            self._begin(command, parser, timeout, retries=retries)
        except Exception:
            self.close()
            raise

    def extend_pending_deadline(self, deadline):
        pending = self._pending
        if (pending is not None
                and not pending.connecting
                and pending.command_name == "SYNC_STATUS"):
            self._pending = replace(
                pending,
                deadline=deadline,
                retries=0)

    def _retry_expired(self):
        pending = self._pending
        if pending is None or time.monotonic() < pending.deadline:
            return

        if not pending.retries or pending.connecting:
            raise TimeoutError(
                "Timed out waiting for a controller response")

        self._retired_requests.add(pending.request_id)
        self._pending = None
        self.log(f"Retrying read-only request {pending.request_id}")
        self._begin(
            pending.command, pending.parser, pending.timeout,
            retries=pending.retries - 1)

    def poll(self):
        """Bounded, non-blocking RX work; return Completion once per request.

        None means no completed request. A Completion may contain None (e.g.
        successful HELLO). Errors retain the previous session semantics.
        """
        if self._transport is None:
            return None
        try:
            now = time.monotonic()
            if now >= self._next_port_check:
                self._next_port_check = now + 0.5
                if self._port not in available_ports():
                    raise OSError("Serial device disconnected")

            for _ in range(16):
                line = self._transport.poll_line()
                if line is None:
                    break
                self.log(line)
                pending = self._pending
                self._check_line(line, pending is not None and pending.connecting)
                if pending and pending.connecting:
                    prefix = f"STUDIO_CAP,3,{pending.request_id},"
                    if line.startswith(prefix):
                        capability = line[len(prefix):]
                        if capability in {"MODE_OBSERVE1", "MODE_OBSERVE20", "MODE_OBSERVE_AUX1", "MODE3_PROFILE1", "AQ1",
                                          "MODE3_SPEED166", "MODE3_CONFIG_LIMIT1", "BUS_SCAN1", "SYNC_GROUP5", "SYNC_GAINS1"}:
                            self.capabilities.add(capability)
                if not line.startswith("STUDIO,"):
                    continue
                fields = line.split(",", 3)
                if len(fields) >= 3 and fields[2].isdigit():
                    response_id = int(fields[2])
                    if response_id in self._retired_requests:
                        self.log(f"Ignored retired response {response_id}")
                        continue

                if pending is None:
                    raise ProtocolError("Unsolicited response while idle")
                if pending.connecting and ready_request_id(line) != pending.request_id:
                    self.log("Ignored stale READY response")
                    continue
                try:
                    value = pending.parser(line, pending.request_id)
                except DeviceError:
                    self._pending = None
                    if pending.connecting:
                        self.close()
                    raise
                self._pending = None
                if pending.connecting:
                    self._ready = True
                return Completion(value)
            self._retry_expired()
            return None
        except DeviceError:
            raise
        except Exception:
            self.close()
            raise
