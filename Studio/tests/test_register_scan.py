from robot_studio.register_scan import ADDRESSES, MAX_SILENT, report, scan


def test_scan_reports_hidden_registers_and_survives_silence():
    asked = []

    def read(index):
        asked.append(index)
        if index == 0x2610:
            return {"index": index, "availability": "returned", "returned_size": 2, "value_unsigned": 40 + len(asked) % 3}
        if index == 0x2611:
            return {"index": index, "availability": "no_answer", "value_unsigned": None}
        return {"index": index, "availability": "object_absent", "value_unsigned": None}

    found, skipped = scan(read)
    assert not skipped and len(found) == len(ADDRESSES) == len(set(ADDRESSES))
    assert asked.count(0x2610) == 11 and asked.count(0x2611) == 1     # never retry a silent address
    text = report(found, skipped)
    assert "0x2610  NOT DOCUMENTED" in text and "0x2611" not in text and "1 without an answer" in text


def test_scan_stops_before_the_firmware_locks():
    asked = []

    def silent(index):
        asked.append(index)
        return {"index": index, "availability": "no_answer", "value_unsigned": None}

    found, skipped = scan(silent)
    assert len(asked) == len(found) == MAX_SILENT < 24
    assert len(found) + len(skipped) == len(ADDRESSES)


class FakeDrive:
    """Answers in the Tiva's wire format: 0x2610 exists, 0x2611 is silent, the rest are refused."""
    capability = "REG_SCAN1"

    def __init__(self, port):
        self.lines, self.sent = [], []
        FakeDrive.last = self

    def send_line(self, line):
        self.sent.append(line)
        verb, ident, *args = line.split(",")
        if verb == "HELLO":
            self.lines += [f"STUDIO_CAP,3,{ident},AQ1", f"STUDIO_CAP,3,{ident},{self.capability}", f"STUDIO,3,{ident},READY"]
        elif verb == "AQ_READ":
            index = int(args[0])
            low, high = index & 255, index >> 8
            timeout, abort = int(index == 0x2611), 0x06020000 if index not in (0x2610, 0x2611) else -1
            self.lines.append(f"AQ_SDO_TRACE,3,{ident},{index},0,1,2,0,{timeout},{abort},0,X")
            if index == 0x2611:
                self.lines.append(f"STUDIO,3,{ident},AQ_TIMEOUT,RECOVERED")
            elif index == 0x2610:
                self.lines.append(f"STUDIO,3,{ident},AQ_SDO,0,1000,1413,8,4b{low:02x}{high:02x}0041010000,2,EXPEDITED")
            else:
                self.lines.append(f"STUDIO,3,{ident},AQ_SDO,0,1000,1413,8,80{low:02x}{high:02x}0000000206,-1,ABORT")
        else:
            self.lines.append(f"STUDIO,3,{ident},AQ_OK")

    def poll_line(self):
        return self.lines.pop(0) if self.lines else None

    def close(self):
        pass


def test_scan_motor_only_reads(monkeypatch):
    from robot_studio.communication import connection
    from robot_studio.register_scan import scan_motor
    monkeypatch.setattr(connection, "SerialTransport", FakeDrive)
    monkeypatch.setattr(connection, "available_ports", lambda: ["COM4"])
    found, skipped = scan_motor("COM4", 5)
    assert found[0x2610]["values"] == [321] * 11
    assert found[0x2611]["availability"] == "no_answer" and found[0x2616]["availability"] == "object_absent"
    assert {line.split(",")[0] for line in FakeDrive.last.sent} == {"HELLO", "AQ_OPEN", "AQ_READ", "AQ_CLOSE"}


def test_scan_motor_refuses_older_firmware(monkeypatch):
    import pytest
    from robot_studio.communication import connection
    from robot_studio.communication.protocol import ProtocolError
    from robot_studio.register_scan import scan_motor
    monkeypatch.setattr(connection, "SerialTransport", FakeDrive)
    monkeypatch.setattr(connection, "available_ports", lambda: ["COM4"])
    monkeypatch.setattr(FakeDrive, "capability", "RUN_CAN1")
    with pytest.raises(ProtocolError, match="older"):
        scan_motor("COM4", 5)
