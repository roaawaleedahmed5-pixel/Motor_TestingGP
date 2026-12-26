import csv
import json

import pytest

from robot_studio.acquisition import (
    Frame, decode_status, export, frame_row, plan_capture, pdo_maps, pull_frames, quality_for,
    preparation_record, run, sdo_diagnostic, sdo_record, survey,
)
from robot_studio.communication.connection import Completion
from robot_studio.communication.protocol import DeviceError, ProtocolError


def upload(cs, index, data, timestamp=2**32 + 50, status="EXPEDITED", width=2, sub=0):
    payload = bytes((cs,)) + index.to_bytes(2, "little") + bytes((sub,)) + data
    return ["AQ_SDO", "0", str(timestamp), "1413", "8", payload.hex(), str(width), status]


def fixture_objects():
    def value(number, width):
        return {"value_unsigned": number, "returned_size": width}
    return {
        (0x1802, 1): value(0x385, 4),
        (0x1802, 5): value(100, 2),
        (0x1A02, 0): value(2, 1),
        (0x1A02, 1): value(0x60640020, 4),
        (0x1A02, 2): value(0x606C0020, 4),
    }


def test_sdo_width_result_and_independent_candidate_scale():
    index = 0x606C
    reply = sdo_record(upload(0x4B, index, b"\x9c\xff\xa5\x00"), 5, index, 0)
    assert reply["returned_size"] == 2 and reply["value_unsigned"] == 65436
    assert reply["candidate_bits"] == {"manual": 16, "eds": 32}
    assert reply["data_hex"].endswith("9cffa500")
    assert reply["timestamp_us"] > 2**32
    record = sdo_record(upload(0x80, index, b"\0\0\x02\x06", status="ABORT", width=-1), 5, index, 0)
    assert record["abort_code"] == 0x06020000 and record["value_unsigned"] is None
    assert record["availability"] == "object_absent"
    mismatch = upload(0x47, index, b"\0" * 4)
    with pytest.raises(ProtocolError):
        sdo_record(mismatch, 5, index, 0)
    segmented = sdo_record(upload(0x41, 0x100A, b"\x12\0\0\0", status="SEGMENTED", width=-1),
                           5, 0x100A, 0)
    assert segmented["returned_size"] is None and segmented["value_unsigned"] is None


def test_exact_mapping_shape_and_signed_width():
    records = fixture_objects()
    mapping = pdo_maps(records)[0x385]
    start = 2**32 - 2
    raw = b"\xff" * 4 + (-725).to_bytes(4, "little", signed=True)
    row = frame_row(Frame(0, start + 10, 0x385, raw), 5, start, mapping)
    assert row["position_raw"] == -1
    assert row["velocity_raw"] == -725 and row["velocity_candidate"] == -72.5
    assert row["velocity_time_us"] == start + 10 and row["velocity_age_us"] == 0
    invalid = frame_row(Frame(1, start + 50, 0x385, raw[:6]), 5, start, mapping)
    assert not invalid["mapping_valid"] and "velocity_raw" not in invalid
    assert 0x385 not in pdo_maps({**records, (0x1800, 1): records[0x1802, 1]})
    assert 0x385 not in pdo_maps({**records, (0x1802, 1): {"returned_size": 4, "value_unsigned": 0x20000385}})


def test_slot_gaps_are_not_samples_and_profiles_fit_budgets():
    start = 10_000
    entries = [(0x606C, 0, 2)]
    rows = [
        frame_row(Frame(0, start + 4, 0x385, b"\x00\x00"), 5, start, entries),
        frame_row(Frame(1, start + 90, 0x385, b"\x00\x00"), 5, start, entries),
        frame_row(Frame(2, start + 200_005, 0x385, b"\x64\x00"), 5, start, entries),
    ]
    quality = quality_for(rows, start, start + 400_000, 10)
    velocity = quality["signals"]["velocity"]
    assert velocity["achieved_hz"] == 7.5 and velocity["missing_requested_slots"] == 2
    assert velocity["interarrival_us"] == [86, 199_915]
    assert quality["signals"]["position"]["max_receiver_age_at_arrival_us"] is None
    assert plan_capture(10, 400, fixture_objects())["planned_can_frames_per_second"] == 50
    assert plan_capture(500, 100, fixture_objects())["planned_can_frames_per_second"] == 2010
    with pytest.raises(ValueError, match="capture budget"):
        plan_capture(500, 400, fixture_objects())
    with pytest.raises(ValueError, match="duration"):
        plan_capture(10, 100, fixture_objects())
    assert plan_capture(10, 200, fixture_objects(), (3, 20))["planned_can_frames_per_second"] == 90


def test_partial_pull_and_export(tmp_path):
    start = 2**32 + 10
    status = decode_status(["AQ_STATUS", str(start), str(start + 100_000), "2", "1", "BUFFER_FULL",
                            str(0x1802), "100", "50", "50", "VERIFIED"])
    frames, events = [], []

    def pull(verb, seq):
        assert verb == "AQ_FRAME"
        return ["AQ_FRAME", "0", str(start), "901", "8", "9cffffff38ffffff", "-1", "RX"]

    with pytest.raises(ProtocolError):
        pull_frames(pull, status, frames, events)
    assert len(frames) == 1
    export(tmp_path, 5, fixture_objects(), frames, [], events,
           {"before": {"ack": "235"}, "after": {"ack": "238", "tec": "12"}}, {**status, "rate_hz": 10})
    assert {f.name for f in tmp_path.iterdir()} == {
        "dataset.csv", "acquisition_quality.json", "motor_metadata.json",
        "commands.csv", "events.csv", "raw_traffic.jsonl"}
    with (tmp_path / "dataset.csv").open(newline="") as file:
        row, = csv.DictReader(file)
    assert row["mcu_timestamp_us"] == str(start) and row["transport_missing_expected_frames"] == "1"
    assert row["position_raw"] == "-100" and row["velocity_raw"] == "-200"
    assert row["current_valid"] == "0" and row["current_raw"] == ""
    assert row["terminal_rec"] == "" and row["controller_ack_delta"] == "3"
    quality = json.loads((tmp_path / "acquisition_quality.json").read_text())
    assert quality["timer_test"]["restoration"] == "VERIFIED"
    assert quality["mcu_capture_dropped_minimum"] == 1
    assert quality["capture_window_received_frames"] == 1
    assert quality["discovery_sdo_responses"] == 0
    assert quality["host_buffer_overflows"] is None


def test_survey_prioritizes_feedback_and_keeps_optional_outcomes(tmp_path):
    records = {}

    def read(index, sub, record):
        record["request_id"] = "91"
        if index == 0x1008:
            sdo_diagnostic(f"AQ_SDO_CAN,3,90,before,ack=999", record)
            assert record["can_before"] is None
            sdo_diagnostic(f"AQ_SDO_CAN,3,91,before,tec=5,ack=12", record)
            sdo_diagnostic(f"AQ_SDO_CAN,3,91,after,tec=5,ack=12", record)
            sdo_diagnostic(f"AQ_SDO_TRACE,3,91,{index},0,10,0,260010,1,-1,84148224,TIMED_OUT", record)
            return ["AQ_TIMEOUT", "RECOVERED"]
        if index == 0x1009:
            return upload(0x80, index, b"\0\0\x02\x06", status="ABORT", width=-1)
        if index == 0x100A:
            return upload(0x41, index, b"\x12\0\0\0", status="SEGMENTED", width=-1)
        return upload(0x4F, index, b"\0" * 4, width=1, sub=sub)

    survey(read, 5, records)
    assert list(records)[:5] == [(i, 0) for i in (0x6064, 0x606C, 0x6078, 0x6079, 0x1800)]
    assert list(records)[-3:] == [(i, 0) for i in (0x1008, 0x1009, 0x100A)]
    timed_out = records[0x1008, 0]
    assert timed_out["result"] == "timed_out" and timed_out["timed_out"]
    assert timed_out["mcu_request_us"] == 10 and timed_out["mcu_response_us"] is None
    assert timed_out["late_response_us"] == 260010 and timed_out["client_abort_code"] == 0x05040000
    assert timed_out["can_before"] == timed_out["can_after"] == {"tec": "5", "ack": "12"}
    assert records[0x1009, 0]["result"] == "unsupported"
    assert records[0x100A, 0]["result"] == "segmented_not_decoded"
    export(tmp_path, 5, records, [], [], [], {}, {})
    raw = [json.loads(line) for line in (tmp_path / "raw_traffic.jsonl").read_text().splitlines()]
    assert timed_out in raw


@pytest.mark.parametrize("lost_link", [False, True])
def test_cli_keeps_failed_mandatory_request_and_diagnostics(monkeypatch, tmp_path, lost_link):
    class Link:
        pending = False
        connected = True
        capabilities = {"AQ1"}

        def __init__(self, log):
            self.log = log

        def connect(self, port):
            self.response = Completion(None)

        def request(self, command, parser, timeout):
            message = command(17)
            self.log("> " + message)
            if message.startswith("BUS_SCAN,"):
                self.response = Completion(
                    parser("STUDIO,3,17,NODES,1,5,4", 17)
                )
                return
            if message.startswith("SELECT_NODE,"):
                self.response = Completion(
                    parser("STUDIO,3,17,SELECTED,5", 17)
                )
                return
            if message.startswith("AQ_OPEN"):
                self.response = Completion(parser("STUDIO,3,17,AQ_OK", 17))
                return
            _, _, idx, sub = message.split(",")
            self.log("AQ_SDO_CAN,3,17,before,tec=4,ack=10")
            if int(idx) == 0x6064:
                self.log(f"AQ_SDO_TRACE,3,17,{idx},{sub},20,30,0,0,-1,0,EXPEDITED")
                parts = upload(0x43, int(idx), b"\x64\0\0\0", timestamp=30, width=4)
                self.response = Completion(parser("STUDIO,3,17," + ",".join(parts), 17))
                return
            assert int(idx) == 0x606C
            if lost_link:
                self.response = OSError("Serial device disconnected")
            else:
                self.log("AQ_SDO_CAN,3,17,after,tec=6,ack=12")
                self.log(f"AQ_SDO_TRACE,3,17,{idx},{sub},512,0,0,1,-1,0,SDO_TIMEOUT")
                self.response = DeviceError("SDO_TIMEOUT")

        def poll(self):
            if isinstance(self.response, Exception):
                raise self.response
            return self.response

        def close(self):
            pass

    monkeypatch.setattr("robot_studio.acquisition.Connection", Link)
    output = tmp_path / "run"
    assert run("COM7", 5, output) == 1
    first, failed = json.loads((output / "motor_metadata.json").read_text())["objects"]
    assert first["result"] == "returned" and first["mcu_response_us"] == 30
    assert failed["index"] == 0x606C and failed["subindex"] == 0
    assert failed["host_request_monotonic_s"] > 0 and failed["mcu_response_us"] is None
    assert failed["can_before"] == {"tec": "4", "ack": "10"}
    if lost_link:
        assert failed["result"] == "failed" and failed["timed_out"] is None
        assert failed["can_after"] is None and failed["mcu_request_us"] is None
    else:
        assert failed["result"] == "timed_out" and failed["timed_out"]
        assert failed["can_after"] == {"tec": "6", "ack": "12"} and failed["mcu_request_us"] == 512
    with (output / "dataset.csv").open(newline="") as file:
        row, = csv.DictReader(file)
    assert row["position_raw"] == "100"


def test_survey_uses_sparse_record_bounds_and_array_counts():
    records = {}
    bounds = {
        0x1800: 5, 0x1801: 2, 0x1802: None, 0x1803: 8,
        0x1A00: 2, 0x1A01: 0, 0x1A02: 3, 0x1A03: None,
        0x1016: 2, 0x1018: 2, 0x60F9: 1, 0x60FB: 2,
    }

    def read(index, sub, record):
        if index == 0x1800 and sub == 3:
            record["firmware_result"] = "TIMED_OUT"
            return ["AQ_TIMEOUT", "RECOVERED"]
        if index == 0x1802 and sub == 0:
            return upload(0x4B, index, b"\x05\0\0\0")
        if sub == 0 and index in bounds and bounds[index] is None:
            return upload(0x80, index, b"\0\0\x02\x06", status="ABORT", width=-1)
        count = bounds.get(index, 0) or 0
        return upload(0x4F, index, bytes((count, 0, 0, 0)), width=1, sub=sub)

    survey(read, 5, records)
    assert {index: [sub for idx, sub in records if idx == index] for index in bounds} == {
        0x1800: [0, 1, 2, 3, 5], 0x1801: [0, 1, 2], 0x1802: [0], 0x1803: [0, 1, 2, 3, 5],
        0x1A00: [0, 1, 2], 0x1A01: [0], 0x1A02: [0, 1, 2, 3], 0x1A03: [0],
        0x1016: [0, 1, 2], 0x1018: [0, 1, 2], 0x60F9: [1, 2], 0x60FB: [1, 2],
    }
    assert records[0x1800, 1]["category"] == "acquisition_configuration"
    assert records[0x1800, 3]["category"] == records[0x1800, 5]["category"] == "optional_configuration"
    assert records[0x1800, 3]["result"] == "timed_out"


def test_j5_tpdo1_discovery_counts_nine_responses_before_next_object(tmp_path):
    records = {}
    replies = {
        (0x6064, 0): (4, 206693), (0x606C, 0): (2, 0), (0x6078, 0): (2, 8),
        (0x6079, 0): (2, 7986), (0x1800, 0): (1, 5), (0x1800, 1): (4, 389),
        (0x1800, 2): (1, 255), (0x1800, 3): (2, 0), (0x1800, 5): (2, 100),
    }

    def read(index, sub, _):
        if (index, sub) == (0x1801, 0):
            raise DeviceError("SDO_TIMEOUT")
        size, value = replies[index, sub]
        return upload(0x43 | ((4 - size) << 2), index, value.to_bytes(4, "little"), width=size, sub=sub)

    with pytest.raises(DeviceError, match="SDO_TIMEOUT"):
        survey(read, 5, records)
    assert list(records) == [*replies, (0x1801, 0)]
    export(tmp_path, 5, records, [], [], [], {}, {})
    quality = json.loads((tmp_path / "acquisition_quality.json").read_text())
    assert quality["capture_window_received_frames"] == 0
    assert quality["discovery_sdo_responses"] == 9


def test_preparation_statusword_and_timeout_record():
    disabled = preparation_record(
        "AQ_PREP,0,24641,0,1,DISABLED_STATUSWORD,2,65535,1044,1076,1076,"
        "900,120900,0,-1,0,2,1413,4b41600034040000,OK".split(","), 0)
    assert disabled["raw_statusword"] == 0x0434
    assert disabled["statusword_state"]["qualified_disabled_word"]
    assert disabled["comparison"]["values"] == [0x0414, 0x0434]
    assert disabled["mcu_response_us"] - disabled["mcu_request_us"] == 120000
    timeout = preparation_record(
        "AQ_PREP,1,24641,0,1,DISABLED_STATUSWORD,2,65535,1044,1076,-1,"
        "900,0,1,-1,0,-1,0,,SDO_TIMEOUT".split(","), 1)
    assert timeout["raw_statusword"] is None and timeout["timed_out"]
    assert timeout["mcu_response_us"] is None and timeout["result"] == "SDO_TIMEOUT"


@pytest.mark.parametrize("legacy", [False, True])
def test_failed_preparation_keeps_error_and_available_diagnostics(monkeypatch, tmp_path, legacy):
    class Link:
        pending = False
        connected = True
        capabilities = {"AQ1"}

        def __init__(self, log):
            self.log = log

        def connect(self, port):
            self.response = Completion(None)

        def request(self, command, parser, timeout):
            ident = 19
            message = command(ident)
            self.log("> " + message)
            verb = message.split(",")[0]
            if verb == "AQ_START":
                self.response = DeviceError("AQ_DISABLE_READBACK")
                return
            if verb == "AQ_STATUS":
                if not legacy:
                    self.log("AQ_PREP_INFO,3,19,1,0")
                reason = "PREPARING" if legacy else "AQ_DISABLE_READBACK"
                fields = f"AQ_STATUS,0,0,0,0,{reason},0,0,0,65535,UNKNOWN"
            elif verb == "AQ_PREP":
                assert not legacy and message.endswith(",0")
                self.log("AQ_PREP_CAN,3,99,before,tec=99")
                self.log("AQ_PREP_CAN,3,19,before,tec=0,tx_ok=161")
                self.log("AQ_PREP_CAN,3,19,after,tec=0,tx_ok=162")
                fields = ("AQ_PREP,0,24640,0,0,CONTROLWORD_ZERO,2,65535,0,0,2,"
                          "210,390,0,-1,0,2,1413,4b40600002000000,AQ_DISABLE_READBACK")
            else:
                fields = "AQ_OK"
            self.response = Completion(parser(f"STUDIO,3,{ident},{fields}", ident))

        def poll(self):
            if isinstance(self.response, Exception):
                raise self.response
            return self.response

        def close(self):
            pass

    monkeypatch.setattr("robot_studio.acquisition.Connection", Link)
    monkeypatch.setattr("robot_studio.acquisition.survey", lambda *args: None)
    output = tmp_path / "failed-capture"
    assert run("COM7", 5, output, capture=True) == 1
    quality = json.loads((output / "acquisition_quality.json").read_text())
    assert quality["terminal_reason"] == "AQ_DISABLE_READBACK"
    assert quality["capture_window_received_frames"] == 0 and quality["started_us"] is None
    if legacy:
        assert quality["reported_status_reason"] == "PREPARING"
        assert "preparation" not in quality
    else:
        record, = quality["preparation"]["transactions"]
        assert record["result"] == "AQ_DISABLE_READBACK" and record["check"] == "CONTROLWORD_ZERO"
        assert record["requested_controlword"] is None and record["expected_controlword"] == 0
        assert record["controlword_readback"] == 2 and record["comparison"]["mask"] == 0xFFFF
        assert record["can_before"] == {"tec": "0", "tx_ok": "161"}
        assert record["can_after"] == {"tec": "0", "tx_ok": "162"}


@pytest.mark.parametrize("authorized, failed", [(False, False), (True, False), (True, True)])
def test_guarded_disable_is_a_separate_request(monkeypatch, tmp_path, authorized, failed):
    sent = []

    class Link:
        pending = False
        connected = True
        capabilities = {"AQ1"}

        def __init__(self, log):
            self.log = log

        def connect(self, port):
            self.response = Completion(None)

        def request(self, command, parser, timeout):
            message = command(25)
            sent.append(message)
            self.log("> " + message)
            verb = message.split(",")[0]
            fields = "AQ_OK"
            if verb == "AQ_DISABLE":
                assert message == "AQ_DISABLE,25,1,1"
                assert timeout > 5
                self.log("AQ_PREP_CAN,3,25,before,tec=0,tx_ok=60")
                self.log("AQ_PREP_CAN,3,25,after,tec=0,tx_ok=61")
                result = "AQ_DISABLE_ABORT" if failed else "OK"
                self.log(
                    "AQ_DISABLE_STEP,3,25,AQ_PREP,0,24640,0,5,GUARDED_DISABLE_WRITE,2,0,0,0,"
                    f"-1,100,500,0,-1,0,-1,1413,6040600000000000,{result}")
                if failed:
                    self.response = DeviceError(result)
                    return
            elif verb == "AQ_STATUS":
                fields = "AQ_STATUS,10,410000,0,0,COMPLETE,0,0,0,65535,UNKNOWN"
            self.response = Completion(parser(f"STUDIO,3,25,{fields}", 25))

        def poll(self):
            if isinstance(self.response, Exception):
                raise self.response
            return self.response

        def close(self):
            pass

    monkeypatch.setattr("robot_studio.acquisition.Connection", Link)
    monkeypatch.setattr("robot_studio.acquisition.survey", lambda *args: None)
    monkeypatch.setattr("robot_studio.acquisition.time.sleep", lambda _: None)
    assert run("COM7", 5, tmp_path / "run", capture=True, prepare_disable=authorized,
               torque_inhibited=True) == int(failed)
    quality = json.loads((tmp_path / "run" / "acquisition_quality.json").read_text())
    verbs = [item.split(",")[0] for item in sent]
    assert ("AQ_DISABLE" in verbs) == authorized
    assert ("AQ_START" in verbs) != failed
    if authorized:
        record, = quality["guarded_disable"]["transactions"]
        assert record["requested_controlword"] == 0 and record["operation"] == "download"
        assert record["can_before"]["tx_ok"] == "60" and record["can_after"]["tx_ok"] == "61"
        assert quality["guarded_disable"]["result"] == ("AQ_DISABLE_ABORT" if failed else "VERIFIED")
    if failed:
        assert quality["terminal_reason"] == "AQ_DISABLE_ABORT"


def test_guarded_disable_requires_independent_inhibition(tmp_path):
    with pytest.raises(ValueError, match="independent torque inhibition"):
        run("COM7", 5, tmp_path / "run", capture=True, prepare_disable=True)
    assert not (tmp_path / "run").exists()
